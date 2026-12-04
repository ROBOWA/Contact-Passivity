"""Runnable isolated v5 integration of pinned ORIGINAL circular DS+estimators.

MuJoCo integrates at 1 ms and the controller updates at 2 ms. Human truth
is environment/evaluation only. Predictor receives the causal residual KF.
"""

from pathlib import Path
import argparse
import copy
import json
import math
import tempfile
import time
import tomllib
import traceback
import numpy as np
import mujoco
from kuka_table_sim.scene import TimingConfig, ArmIndex, load_model as collision_model
from kuka_table_sim.dual_tank_table import load_model
from kuka_table_sim.unified_contact_environment import SpatialPointTable
from kuka_table_sim.unified_contact_robot import Geometry, MeasurementAdapter, IndexedNoise
from kuka_table_sim.oracle_physics import restore_state
from kuka_table_sim.holding import full_mass_matrix
from kuka_table_sim.v5_nominal import CONTROL_DT, load_inputs, make_nominal
from kuka_table_sim.v5_prediction import Predictor, PredictionConfig
from kuka_table_sim.v5_observer import (
    HumanWorkObserver,
    confidence_rank,
    residual_measurement,
    interval_mean_force,
)
from kuka_table_sim.v5_qp import QPSettings, build_rows, solve_rows
from kuka_table_sim.demo2_native_step import eligible_discrete_credit
from kuka_table_sim.task_dissipation import signed_lower
from kuka_table_sim.unified_contact_demo import json_safe
from kuka_table_sim.demo2_known_script import KnownScript, envelope

ROOT = Path(__file__).resolve().parents[1]


def safe(x):
    return json_safe(x)


def save(path, x):
    path.write_text(json.dumps(safe(x), separators=(",",":"), allow_nan=False) + "\n")


def smooth(x):
    x = np.clip(x, 0.0, 1.0)
    return x * x * x * (10 + x * (-15 + 6 * x))


def control_periods(duration_s):
    """Convert a finite positive integral command duration to a tick count."""
    duration_s = float(duration_s)
    if not math.isfinite(duration_s) or duration_s <= 0:
        raise ValueError("duration must be finite and positive")
    ticks = duration_s / CONTROL_DT
    if not math.isfinite(ticks):
        raise ValueError("duration is outside the scheduler range")
    count = round(ticks)
    if count < 1 or abs(ticks - count) > 4 * math.ulp(ticks):
        raise ValueError("duration must be a whole number of 2 ms control periods")
    return count


def validate_settings(settings):
    account, observer, brake = (
        settings["account"],
        settings["observer"],
        settings["brake"],
    )
    for group, names in [
        (
            account,
            (
                "C_initial_J",
                "H_initial_mJ",
                "H_cap_mJ",
                "eta_C_J",
                "eta_H_J",
                "epsilon_C_J",
                "epsilon_H_J",
                "eta_C_plus_J",
                "eta_H_plus_J",
                "history_allowance_per_active_native_J",
            ),
        ),
        (
            observer,
            ("joint_torque_sigma_Nm", "wrist_force_sigma_N", "wrist_moment_sigma_Nm"),
        ),
    ]:
        for name in names:
            value = group[name]
            if (
                isinstance(value, bool)
                or not isinstance(value, (int, float))
                or not math.isfinite(value)
                or value < 0
            ):
                raise ValueError(f"{name} must be a finite nonnegative number")
    if account["H_initial_mJ"] > account["H_cap_mJ"]:
        raise ValueError("H_initial_mJ exceeds H_cap_mJ")
    h_mode = account.get("H_balance_mode", "posterior")
    if h_mode not in ("fixed_error", "fixed", "posterior"):
        raise ValueError("H_balance_mode must be fixed_error, fixed or posterior")
    if h_mode in ("fixed_error", "fixed"):
        key = "H_error_mJ" if h_mode == "fixed_error" else "H_fixed_mJ"
        value = account.get(key)
        if (
            isinstance(value, bool)
            or not isinstance(value, (int, float))
            or not math.isfinite(value)
            or value < 0
        ):
            raise ValueError(f"{h_mode} mode requires a finite nonnegative {key}")
    else:
        confidence_rank(observer["MC_histories"], delta_mc=observer["MC_delta"])
    for name in ("T_B_s", "T_r_s", "damping_scale"):
        if not math.isfinite(brake[name]) or brake[name] <= 0:
            raise ValueError(f"{name} must be finite and positive")
    if (
        not math.isfinite(brake["damping_ramp_factor"])
        or brake["damping_ramp_factor"] < 1
    ):
        raise ValueError("damping_ramp_factor must be finite and at least one")


class Run:
    def __init__(self, settings, preset, scenario="normal"):
        validate_settings(settings)
        self.settings = settings
        self.preset = preset
        self.credit_policy = settings["account"].get("realized_credit_policy", "zero")
        if self.credit_policy not in {"zero", "validated_signed_discrete"}:
            raise ValueError("unknown realized_credit_policy")
        self.inputs = load_inputs()
        self.base = self.inputs["config"]
        self.initial = self.inputs["initial"]
        self.model = load_model(TimingConfig(0.001, 0.002))
        self.data = mujoco.MjData(self.model)
        restore_state(self.model, self.data, np.array(self.initial["native"]))
        self.core, self.mapping = make_nominal(self.model, self.inputs)
        self.tick = int(self.core.snapshot()["state"]["available_tick"])
        self.epoch = float(self.data.time)
        self.start_tick = self.tick
        self.arm = ArmIndex.from_model(self.model)
        self.table = SpatialPointTable(self.model, self.base)
        self.geom = Geometry(self.model)
        self.col = collision_model(TimingConfig(0.001, 0.002))
        self.cd = mujoco.MjData(self.col)
        noise_config = copy.deepcopy(self.inputs["legacy_config"])
        noise_config["episodes"]["B_three_interactions_duration_s"] = self.initial[
            "resolved"
        ]["experiment"]["indexed_noise_duration_s"]
        noise = IndexedNoise(noise_config)
        if noise.sha256 != self.initial["noise_sha256"]:
            raise ValueError("original indexed-noise binding mismatch")

        class Decimate:
            sha256 = noise.sha256

            def sample(self, k):
                return noise.sample(4 * k)

        self.adapter = MeasurementAdapter(self.model, self.base, Decimate())
        self.adapter.next_tick = self.tick
        self.previous = np.array(self.initial["previous_actual"])
        self.model.opt.timestep = 0.001
        self.body = self.model.body(preset["human_contact"]["body"]).id
        self.local = np.array(preset["human_contact"]["local_m"])
        self.C = settings["account"]["C_initial_J"]
        self.H = settings["account"]["H_initial_mJ"] / 1000.0
        self.Hcap = settings["account"]["H_cap_mJ"] / 1000.0
        self.H0 = self.H
        self.D0 = settings["brake"]["damping_scale"] * np.array(
            [20.0, 20.0, 16.0, 12.0, 6.0, 4.0, 2.0]
        )
        self.TB = settings["brake"]["T_B_s"]
        self.Tr = settings["brake"]["T_r_s"]
        self.D1 = self.D0 * settings["brake"]["damping_ramp_factor"]
        self.eta = np.array(
            [settings["account"]["eta_C_J"], settings["account"]["eta_H_J"]]
        )
        self.pc = PredictionConfig(
            Ts=0.002,
            TB=self.TB,
            D0=tuple(self.D0),
            epsilon=(
                settings["account"]["epsilon_C_J"],
                settings["account"]["epsilon_H_J"],
            ),
            eta_plus=(
                settings["account"]["eta_C_plus_J"],
                settings["account"]["eta_H_plus_J"],
            ),
            caps=(None, self.Hcap),
            normal_force_max_N=self.base["estimators"]["model_Fmax_N"],
        )
        # Use the original normal-force estimator coefficients with its current bias held.
        proxy = copy.copy(self.table)
        proxy.k = self.base["estimators"]["km_N_m"]
        proxy.c = self.base["estimators"]["cm_Ns_m"]
        self.predictor = Predictor(self.model, proxy, self.body, self.local, self.pc)
        self.qs = QPSettings(
            alpha=settings["qp"]["alpha"],
            alpha_H=settings["qp"].get("alpha_H"),
            human_cbf_r2=settings["qp"].get("human_cbf_r2", 0.0),
            weights=(settings["qp"]["lambda_C"], settings["qp"]["lambda_H"]),
            sigma_ref_J=(
                settings["qp"]["sigma_C_ref_J"],
                settings["qp"]["sigma_H_ref_J"],
            ),
        )
        self.mode = "Track"
        self.brake = None
        self.observer = HumanWorkObserver()
        self.prev_control_force = None
        self.prev_control_segment = None
        self.last_motion_bound = 0.0
        self.history_allowances = []
        self.force_envelope_N = float(settings["observer"]["force_envelope_N"])
        stimulus_peaks = [
            float(preset["push1"]["peak_N"]),
            float(preset["push2"]["peak_N"]),
            float(preset["push3"]["target_N"]),
        ]
        if not np.isfinite(self.force_envelope_N) or self.force_envelope_N < max(
            stimulus_peaks
        ):
            raise ValueError(
                "observer force envelope must cover the configured physical stimulus bounds"
            )
        self.rng = np.random.default_rng(settings["observer"]["seed"])
        self.senscov = np.diag(
            [settings["observer"]["joint_torque_sigma_Nm"] ** 2] * 7
            + [settings["observer"]["wrist_force_sigma_N"] ** 2] * 3
            + [settings["observer"]["wrist_moment_sigma_Nm"] ** 2] * 3
        )
        self.contact_age_s = float(self.initial["plant_contact_age_s"])
        self.records = []
        self.controls = []
        self.events = []
        self.credit = 0.0
        self.Cwork = 0.0
        self.Hwork = 0.0
        self.Hspill = 0.0
        self.paid = 0.0
        self.pending_control = None
        self.pending_native = None
        self.field = None
        self.proposal = None
        protocol = []
        for stage in [1, 2]:
            protocol.append(
                dict(
                    stage=stage,
                    kind="outward" if stage == 1 else "opposed_circle_tangent",
                    **preset[f"push{stage}"],
                )
            )
        self.script = KnownScript.from_config(
            dict(
                schema="demo2-known-first-two-v1",
                epoch_s=self.epoch,
                centre_xy_m=self.base["field"]["centre_world_xy_m"],
                body=preset["human_contact"]["body"],
                local_m=self.local.tolist(),
                protocol=protocol,
            )
        )
        self.scenario = scenario
        self.h_balance_mode = settings["account"].get("H_balance_mode", "posterior")
        self.h_error_J = (
            settings["account"]["H_error_mJ"] / 1000.0
            if self.h_balance_mode == "fixed_error" else None
        )
        if scenario == "brake-admission":
            mujoco.mj_step1(self.model, self.data)
            K = (
                0.5
                * self.data.qvel
                @ full_mass_matrix(self.model, self.data)
                @ self.data.qvel
            )
            # This separate fixture puts the decision margin halfway to the
            # switch threshold. Restore the allowance in the initial estimate.
            self.H = self.H0 = min(
                self.Hcap, 0.30 * K + 0.5 * self.eta[1] + (self.h_error_J or 0.0)
            )
        self.book_initial = (self.C, self.H)
        self.H_est = self.H0
        self.fixed_h_input_J = None
        if self.h_balance_mode == "fixed":
            # Resolve the proxy once, after the scenario selects its initial budget.
            self.fixed_h_input_J = min(
                settings["account"]["H_fixed_mJ"] / 1000.0, self.H0, self.Hcap
            )

    def human_point(self, d):
        p = d.xpos[self.body] + d.xmat[self.body].reshape(3, 3) @ self.local
        J = np.zeros((3, 7))
        mujoco.mj_jac(self.model, d, J, None, p, self.body)
        return p, J, J @ d.qvel

    def stimulus(self, d, command):
        t = float(d.time)
        p, J, v = self.human_point(d)
        if t - self.epoch < self.preset["push3"]["onset_s"]:
            return self.script.sample(self.model, d, t, p, v)
        # The third push keeps the recorded target, timing, and registered point.
        # Its causal effective-mass impulse cap uses the 1 ms physics step.
        s = self.preset["push3"]
        a = envelope(
            t - self.epoch, s["onset_s"], s["rise_s"], s["hold_s"], s["release_s"]
        )
        w = v.copy()
        w[2] = 0.0
        speed = np.linalg.norm(w)
        if speed == 0 or a == 0:
            return np.zeros(3)
        direction = w / speed
        M = full_mass_matrix(self.model, d)
        inv_eff = float(direction @ J @ np.linalg.solve(M, J.T) @ direction)
        cap = 0.5 * speed / (0.001 * max(inv_eff, 1e-30))
        request = a * s["target_N"] * speed / np.sqrt(speed * speed + 0.0005**2)
        return -direction * min(request, cap)

    def physics(self, d, tau, force):
        m = self.model
        mujoco.mj_step1(m, d)
        q0 = d.qpos.copy()
        v0 = d.qvel.copy()
        ug0 = -float(np.sum(m.body_mass[:, None] * d.xipos * m.opt.gravity))
        tab = self.table.sample(d)
        ph, JH, vh = self.human_point(d)
        tablelocal = d.xmat[self.table.body].reshape(3, 3).T @ (
            tab["point"] - d.xpos[self.table.body]
        )
        d.qfrc_applied[:] = 0
        d.xfrc_applied[:] = 0
        self.table.apply(d)
        mujoco.mj_applyFT(m, d, force, np.zeros(3), ph, self.body, d.qfrc_applied)
        d.ctrl[:] = tau
        M0 = full_mass_matrix(m, d)
        jw = np.zeros((3, 7))
        jr = np.zeros((3, 7))
        site = m.site("ft_site").id
        mujoco.mj_jacSite(m, d, jw, jr, site)
        Jw = np.vstack([jw, jr])
        ftpos = d.site_xpos[site].copy()
        ftrot = d.site_xmat[site].reshape(3, 3).copy()
        mujoco.mj_step2(m, d)
        actual = d.qfrc_actuator.copy()
        # Sensor proxy: proprioceptive inverse dynamics + ORIGINAL wrist FT/inertia chain.
        tau_ext = M0 @ d.qacc + d.qfrc_bias - d.qfrc_actuator - d.qfrc_passive
        sensor = self.adapter.sensor
        netF = np.zeros(3)
        netM = np.zeros(3)
        res = np.zeros(6)
        vel6 = np.zeros(6)
        for b in sensor.bodies:
            mass = m.body_mass[b]
            mujoco.mj_objectAcceleration(m, d, mujoco.mjtObj.mjOBJ_BODY, b, res, 0)
            mujoco.mj_objectVelocity(m, d, mujoco.mjtObj.mjOBJ_BODY, b, vel6, 0)
            proper = res[3:]
            rot = d.ximat[b].reshape(3, 3)
            Iw = (rot * m.body_inertia[b]) @ rot.T
            netF += mass * proper
            netM += (
                Iw @ res[:3]
                + np.cross(vel6[:3], Iw @ vel6[:3])
                + np.cross(d.xipos[b] - ftpos, mass * proper)
            )
        adrF = m.sensor_adr[m.sensor("ft_force").id]
        adrM = m.sensor_adr[m.sensor("ft_torque").id]
        wrench = np.r_[
            netF - ftrot @ d.sensordata[adrF : adrF + 3],
            netM - ftrot @ d.sensordata[adrM : adrM + 3],
        ]
        end = mujoco.MjData(m)
        mujoco.mj_copyData(end, m, d)
        mujoco.mj_step1(m, end)
        ug1 = -float(np.sum(m.body_mass[:, None] * end.xipos * m.opt.gravity))
        ph1, _, _ = self.human_point(end)
        pt1 = (
            end.xpos[self.table.body]
            + end.xmat[self.table.body].reshape(3, 3) @ tablelocal
        )
        drive = float(actual @ (end.qpos - q0) - (ug1 - ug0))
        hout = -float(force @ (ph1 - ph))
        tw = float(tab["Ft"] @ (pt1 - tab["point"]))
        row = dict(
            time_s=float(d.time) - 0.001,
            elapsed_s=float(d.time) - self.epoch,
            actual_tau=actual.copy(),
            force=force.copy(),
            human_point=ph,
            human_point_end=ph1,
            human_velocity=vh,
            drive_J=drive,
            human_out_J=hout,
            table_tangent_work_J=tw,
            Fn_N=tab["Fn"],
            Fn_end_N=math.nan,
            q=q0,
            v=v0,
            q_end=end.qpos.copy(),
            v_end=end.qvel.copy(),
            tcp=end.site_xpos[self.geom.tcp].copy(),
            U_g_delta_J=ug1 - ug0,
            sensor_tau_external=tau_ext,
            sensor_wrist_wrench=wrench,
            J_wrist=Jw,
            J_human=JH,
            power_conjugacy_error=float(force @ vh - (JH.T @ force) @ v0),
            actual_delivery_error=float(np.max(abs(actual - tau))),
        )
        lower, roundoff, valid = signed_lower(tab["Ft"], pt1 - tab["point"])
        row.update(
            tangent_lower_J=lower,
            tangent_valid=valid,
            tangent_roundoff_J=roundoff,
            table_normal_work_J=float(tab["Fn"] * tab["normal"] @ (pt1 - tab["point"])),
        )
        return row, end

    def check(self, end, row, previous, dt):
        c = self.base["physical_limits_unchanged"]
        q = end.qpos
        v = end.qvel
        limits = np.array(c["guarded_joint_range_rad"])
        g = self.geom.read(end, self.tick + 1)
        reasons = []
        if np.any(q < limits[:, 0]) or np.any(q > limits[:, 1]):
            reasons.append("JOINT_POSITION")
        if np.any(abs(v) > c["joint_speed_rad_s"]):
            reasons.append("JOINT_SPEED")
        if np.any(abs(row["actual_tau"]) > self.arm.torque_limit + 1e-7):
            reasons.append("TORQUE")
        slew = float(
            np.max(abs(row["actual_tau"] - previous) / (np.array(c["slew_Nm_s"]) * dt))
        )
        row["slew_ratio"] = slew
        if slew > 1 + 1e-10:
            reasons.append("SLEW")
        if row["actual_delivery_error"] > 1e-12:
            reasons.append("ACTUATOR_DELIVERY")
        if max(row["Fn_N"], row["Fn_end_N"]) > 15 + 1e-7:
            reasons.append("FORCE_UPPER")
        if np.any(g["x"] < c["tcp_low_m"]) or np.any(g["x"] > c["tcp_high_m"]):
            reasons.append("WORKSPACE")
        # Actual C sphere domain replaces the inapplicable planar footprint.
        if g['normal'][2]<=0 or g['r_contact']<self.base['field']['r_domain_min_m']:
            reasons.append('SPHERE_DOMAIN')
        self.cd.qpos[:] = q
        self.cd.qvel[:] = v
        mujoco.mj_fwdPosition(self.col, self.cd)
        for con in self.cd.contact[: self.cd.ncon]:
            pair = {self.col.geom(con.geom1).name, self.col.geom(con.geom2).name}
            if pair != {"tool_tip", "tabletop"}:
                reasons.append("UNEXPECTED_COLLISION")
                break
        if self.C < 0:
            reasons.append("MEASURED_ACTUATION_ACCOUNT_FLOOR")
        return reasons

    def lower_H(self):
        if self.h_balance_mode == "fixed_error":
            return self.H_est - self.h_error_J
        if self.fixed_h_input_J is not None:
            return self.fixed_h_input_J
        if not self.observer.records:
            return self.H0
        allow = self.history_allowances
        a = self.observer.cap_balance_lower(
            self.H0,
            self.Hcap,
            N=self.settings["observer"]["MC_histories"],
            delta_mc=self.settings["observer"]["MC_delta"],
            seed=self.settings["observer"]["seed"],
            allowance_per_interval_J=np.array(allow),
            settlement_stride=2,
        )
        self.latest_bound = a
        # The newest force residual is stamped at the start of the last completed
        # native interval. Complete the open command using the lag allowance,
        # then apply its single end-of-command cap.
        return float(min(self.Hcap, a["lower_J"] - self.last_motion_bound))

    def forecast_brake_step(self, trial, command, force, beta, mu):
        """Predict one held command directly at its 2 ms endpoint."""
        model = self.brake_preview_model
        mujoco.mj_step1(model, trial)
        e0 = self.predictor.robot.evaluate_endpoint(trial.qpos, trial.qvel)
        normal0 = self.predictor._contact(e0, beta, mu)
        human = e0.point(self.body, self.local)
        trial.xfrc_applied[:] = 0
        trial.qfrc_applied[:] = normal0["Js"].T @ normal0["force"] + human.jacobian.T @ force
        trial.ctrl[:] = command
        mujoco.mj_step2(model, trial)
        actual = trial.qfrc_actuator.copy()
        mujoco.mj_step1(model, trial)
        e1 = self.predictor.robot.evaluate_endpoint(trial.qpos, trial.qvel)
        normal1 = self.predictor._contact(e1, beta, mu)
        p1 = e1.point(self.body, self.local).position
        return dict(
            actual_tau=actual,
            actual_delivery_error=float(np.max(abs(actual - command))),
            Fn_N=normal0["N"],
            Fn_end_N=normal1["N"],
            drive_J=float(actual @ (e1.q - e0.q) - (e1.Ug - e0.Ug)),
            human_out_J=float(-force @ (p1 - human.position)),
        )

    def admit_brake_interval(self, command, Hlo, budget_J):
        # Identical model layout permits mj_copyData; only the private timestep
        # differs. The live plant keeps taking 1 ms steps.
        if not hasattr(self, "brake_preview_model"):
            self.brake_preview_model = copy.copy(self.model)
            self.brake_preview_model.opt.timestep = CONTROL_DT
            self.brake_preview_data = mujoco.MjData(self.brake_preview_model)
        trial = self.brake_preview_data
        mujoco.mj_copyData(trial, self.brake_preview_model, self.data)
        state = self.core.snapshot()["state"]
        row = self.forecast_brake_step(
            trial, command, self.force_mean, state["beta"], state["mu"]
        )
        estimated_balance = min(self.Hcap, Hlo - row["human_out_J"] - self.pc.epsilon[1])
        reasons = self.check(trial, row, self.previous, CONTROL_DT)
        if not (math.isfinite(Hlo) and math.isfinite(row["human_out_J"])
                and estimated_balance >= 0.0):
            reasons.append("PREDICTED_H_FLOOR")
        upper = row["drive_J"] + self.pc.epsilon[0]
        preview = dict(
            brake_budget_before_J=budget_J,
            predicted_brake_drive_J=row["drive_J"],
            predicted_brake_drive_upper_J=upper,
            work_allowance_J=self.pc.epsilon[0],
        )
        if not (
            math.isfinite(budget_J) and budget_J >= 0
            and math.isfinite(upper) and upper <= budget_J
        ):
            reasons.append("BRAKE_BUDGET_INSUFFICIENT")
        if reasons:
            return False, dict(
                preview, reason="BRAKE_INTERVAL_REJECTED", violations=reasons
            )
        return True, preview

    def limited_brake_torque(self, desired):
        c = self.base["physical_limits_unchanged"]
        amplitude = self.arm.torque_limit
        max_change = 2 * self.model.opt.timestep * np.asarray(c["slew_Nm_s"])
        lower = np.maximum(-amplitude, self.previous - max_change)
        upper = np.minimum(amplitude, self.previous + max_change)
        if np.any(lower > upper) or not np.isfinite(desired).all():
            return None
        return np.clip(desired, lower, upper)

    def enter_brake(self, cause, current):
        d = self.data
        m = self.model
        gdata = mujoco.MjData(m)
        gdata.qpos[:] = d.qpos
        mujoco.mj_forward(m, gdata)
        g = gdata.qfrc_bias.copy()
        v = d.qvel.copy()
        b = self.previous - g + self.D0 * v
        reserve = float(self.TB / 8 * np.sum(b * b / self.D0))
        K = 0.5 * v @ full_mass_matrix(m, d) @ v
        Hlo = float(current[1] + 0.30 * K)
        if (
            not np.isfinite([self.C, Hlo, reserve, K]).all()
            or self.C < reserve
            or current[1] < 0
        ):
            return False, dict(reason="UNFUNDED_CURRENT_BRAKE")
        command = self.limited_brake_torque(self.previous)
        if command is None or not np.array_equal(command, self.previous):
            return False, dict(reason="BRAKE_ENTRY_TORQUE_OUTSIDE_LIMITS")
        admitted, preview = self.admit_brake_interval(command, Hlo, reserve)
        if not admitted:
            return False, dict(preview, reason="FIRST_BRAKE_INTERVAL_REJECTED")
        self.C -= reserve
        self.paid += reserve
        self.brake = dict(
            start=float(d.time), b=b, E0=reserve, remaining_J=reserve, drive_work_J=0.0
        )
        self.mode = "Brake"
        event = dict(
            type="Track_to_Brake",
            elapsed_s=float(d.time) - self.epoch,
            cause=cause,
            current_margins_J=current,
            paid_C_J=reserve,
            first_interval_prediction_dt_s=CONTROL_DT,
            first_interval_preview=preview,
            first_torque_continuity_error=float(
                np.max(abs((g - self.D0 * v + b) - self.previous))
            ),
        )
        self.events.append(event)
        return True, event

    def settle_command(self, control, rows, stable_at_start):
        """Book both measured native intervals as one executed 2 ms command."""
        if len(rows) != 2 or control["ledger_settled"]:
            raise RuntimeError("settlement requires one complete unsettled command")
        drive = control["executed_drive_J"]
        if self.mode == "Track":
            credit, reason = 0.0, "no validated dissipation bound at this sampling rate"
            if self.credit_policy == "validated_signed_discrete":
                credit, reason = eligible_discrete_credit(
                    rows,
                    stable=stable_at_start,
                    supported=type(self.table) is SpatialPointTable,
                )
            self.C += credit - drive
            self.Cwork += drive
            self.credit += credit
            control.update(actual_credit_J=credit, credit_reason=reason)
        else:
            # C already transferred E0 on entry. Settle the signed *measured*
            # work only against the separate Brake budget once per command.
            self.brake["remaining_J"] -= drive
            self.brake["drive_work_J"] += drive
            control.update(
                brake_drive_J=drive, brake_budget_after_J=self.brake["remaining_J"]
            )
        work = control["executed_human_out_J"]
        raw = self.H - work
        spill = max(0.0, raw - self.Hcap)
        self.H = min(self.Hcap, raw)
        self.Hspill += spill
        self.Hwork += work
        control.update(ledger_settled=True, H_spill_J=spill, H_J=self.H, C_J=self.C)

    def step(self):
        if self.pending_control is not None:
            raise RuntimeError("Cannot proceed after an interrupted command")
        m = self.model
        d = self.data
        mujoco.mj_step1(m, d)
        geom = self.geom.read(d, self.tick)
        # Hold the original nominal controller and torque map output for this decision.
        field = self.core.nominal(geom)
        proposal = self.mapping.propose(
            d, geom, field["F_nom"], confirmed=self.core.snapshot()["state"]["contact"]
        )
        self.field = field
        self.proposal = proposal
        Hlo = self.lower_H()
        M = full_mass_matrix(m, d)
        K = 0.5 * d.qvel @ M @ d.qvel
        gd = mujoco.MjData(m)
        gd.qpos[:] = d.qpos
        mujoco.mj_forward(m, gd)
        b = self.previous - gd.qfrc_bias + self.D0 * d.qvel
        RC = self.TB / 8 * np.sum(b * b / self.D0)
        current = np.array([self.C - RC, Hlo - 0.30 * K])
        currentforce = self.observer.force.copy()
        if self.observer.last_time is not None:
            currentforce += (
                float(d.time) - self.observer.last_time
            ) * self.observer.mean[3:6]
        # An ideal registered-contact switch is sampled on executed native ticks.
        # A new segment holds its first estimate; two endpoints of the same segment
        # allow a causal first-order hold. Current-time force is extrapolated above.
        segment = len(self.observer.transitions)
        active = self.observer.last_active
        self.force_mean = (
            interval_mean_force(
                currentforce,
                self.prev_control_force,
                continuing=active and segment == self.prev_control_segment,
            )
            if active
            else np.zeros(3)
        )
        self.prev_control_force = currentforce.copy()
        self.prev_control_segment = segment if active else None
        qp = dict(accepted=False, cause="CONTINUING_BRAKE", solver_called=False)
        prediction = None
        nominal_guard = {}
        human_shaping = None
        control_tick = (self.tick - self.start_tick) // 2
        build_s = 0.0
        if self.mode == "Track":
            trigger = (
                "C_CURRENT_GUARD"
                if current[0] <= self.eta[0]
                else ("H_CURRENT_GUARD" if current[1] <= self.eta[1] else None)
            )
            if trigger is None:
                t = time.perf_counter()
                state = self.core.snapshot()["state"]
                prediction = self.predictor.build(
                    d.qpos,
                    d.qvel,
                    proposal["raw"],
                    self.force_mean,
                    self.C,
                    Hlo,
                    self.previous,
                    beta=state["beta"],
                    mu=state["mu"],
                )
                # At delta_tau=0 the robust row intercepts already include both
                # allowances and the successor reserve, with zero forecast credit.
                nominal_C = float(np.min(prediction.robust_branch_margins[0]))
                if not math.isfinite(nominal_C):
                    raise ValueError("Nonfinite predicted nominal actuator margin")
                nominal_guard = dict(
                    nominal_C_margin_J=nominal_C,
                    nominal_C_threshold_J=self.eta[0],
                )
                if nominal_C <= self.eta[0]:
                    trigger = "C_NOMINAL_PREDICTED_GUARD"
                    build_s = time.perf_counter() - t
                else:
                    previous_H = None
                    if self.qs.human_cbf_r2 > 0 and self.controls:
                        last = self.controls[-1]
                        if (
                            last["mode"] == "Track"
                            and last["ledger_settled"]
                            and last.get("control_tick") == control_tick - 1
                        ):
                            previous_H = last["current_margins_J"][1]
                    rows = build_rows(
                        prediction, m, self.base, proposal["raw"], self.previous, self.qs,
                        previous_H,
                    )
                    human_shaping = rows["human_shaping"]
                    build_s = time.perf_counter() - t
                    qp = solve_rows(rows, proposal["raw"], self.qs)
                    if not qp["accepted"]:
                        trigger = qp["cause"]
            if trigger:
                qp["cause"] = trigger
                accepted, event = self.enter_brake(trigger, current)
                if not accepted:
                    self.events.append(
                        dict(
                            type="NO_ADMISSIBLE_BRAKE",
                            elapsed_s=float(d.time) - self.epoch,
                            cause=trigger,
                            details=event,
                            **nominal_guard,
                        )
                    )
                    raise RuntimeError("NO_ADMISSIBLE_BRAKE:" + str(event))
                event.update(nominal_guard)
        brake_report = {}
        if self.mode == "Track":
            tau = qp["torque"]
        else:
            elapsed = float(d.time) - self.brake["start"]
            if elapsed == 0.0:
                # enter_brake just checked the exact held command before debiting the reserve.
                tau = self.previous.copy()
                brake_report = dict(
                    brake_nominal_torque=tau.copy(),
                    brake_actuator_limited=False,
                    **self.events[-1]["first_interval_preview"],
                )
            else:
                D = self.D0 + (self.D1 - self.D0) * smooth(elapsed / self.Tr)
                desired = (
                    gd.qfrc_bias
                    - D * d.qvel
                    + self.brake["b"] * np.exp(-elapsed / self.TB)
                )
                tau = self.limited_brake_torque(desired)
                if tau is None:
                    admitted = False
                    preview = dict(
                        reason="BRAKE_ACTUATOR_BOX_EMPTY",
                        brake_budget_before_J=self.brake["remaining_J"],
                    )
                else:
                    admitted, preview = self.admit_brake_interval(
                        tau, Hlo, self.brake["remaining_J"]
                    )
                if not admitted:
                    event = dict(
                        type="NO_ADMISSIBLE_CONTINUING_BRAKE",
                        elapsed_s=float(d.time) - self.epoch,
                        brake_elapsed_s=elapsed,
                        detail=preview,
                        desired_torque=desired,
                        limited_torque=tau,
                    )
                    self.events.append(event)
                    raise RuntimeError("NO_ADMISSIBLE_CONTINUING_BRAKE:" + str(preview))
                brake_report = dict(
                    brake_nominal_torque=desired,
                    brake_actuator_limited=bool(np.any(desired != tau)),
                    **preview,
                )
        control = dict(
            elapsed_s=float(d.time) - self.epoch,
            control_tick=control_tick,
            human_shaping=human_shaping,
            mode=self.mode,
            qp=qp,
            build_s=build_s,
            nominal=proposal["raw"],
            torque=tau,
            current_margins_J=current,
            H_lower_J=Hlo,
            H_balance_mode=self.h_balance_mode,
            H_est_before_J=self.H_est,
            H_est_J=self.H_est,
            H_error_J=self.h_error_J,
            estimated_human_out_J=0.0,
            H_est_settled=False,
            force_predicted_mean=self.force_mean.copy(),
            force_measurement_time_s=self.observer.last_time,
            force_estimate_time_s=float(d.time),
            registered_human_contact=active,
            H_lag_allowance_J=self.last_motion_bound,
            predictor_margins_J=None if prediction is None else prediction.margins,
            normal_Cn=None if prediction is None else prediction.Cn,
            executed_drive_J=0.0,
            executed_human_out_J=0.0,
            ledger_settled=False,
        )
        control.update(nominal_guard)
        control.update(brake_report)
        self.pending_control = control
        stable_at_start = self.contact_age_s >= 0.020
        command_rows = []
        intervened = self.mode != "Track" or np.max(abs(tau - proposal["raw"])) > 1e-10
        for j in range(2):
            mujoco.mj_step1(m, d)
            cache = self.adapter.cache(d, self.tick)
            force = self.stimulus(d, tau)
            previous = self.previous.copy()
            row, end = self.physics(d, tau, force)
            self.pending_native = row
            command_rows.append(row)
            control["executed_drive_J"] += row["drive_J"]
            control["executed_human_out_J"] += row["human_out_J"]
            try:
                row["Fn_end_N"] = self.table.sample(end)["Fn"]
            finally:
                # The plant has advanced even when the endpoint is outside the
                # material map. Keep the measured work. A missing endpoint
                # normal force makes this interval ineligible for task credit.
                if j == 1:
                    self.settle_command(control, command_rows, stable_at_start)
                row.update(
                    H_J=self.H,
                    C_J=self.C,
                    H_spill_J=control.get("H_spill_J", 0.0),
                    command_settled=control["ledger_settled"],
                    mode=self.mode,
                    control_tick=(self.tick - self.start_tick) // 2,
                    native_tick=self.tick - self.start_tick,
                )
                if self.mode == "Brake":
                    row["brake_budget_J"] = self.brake["remaining_J"]
            # Independent simulated contact indication delivered after this native step.
            row["registered_human_contact"] = bool(np.any(force != 0.0))
            # Capture the original FT packet before forwarding the live endpoint state.
            packet, audit = self.adapter.completed_packet(
                d, cache, Fref_applied=field["Fref"], intervened=intervened
            )
            errors = self.check(end, row, previous, 0.002 if j == 0 else 0.001)
            noise = self.rng.multivariate_normal(np.zeros(13), self.senscov)
            y, R, _ = residual_measurement(
                row["sensor_tau_external"] + noise[:7],
                row["J_wrist"],
                row["sensor_wrist_wrench"] + noise[7:],
                self.senscov,
            )
            obs = self.observer.update(
                row["time_s"],
                y,
                row["J_human"],
                R,
                row["human_velocity"],
                active=row["registered_human_contact"],
                measurement_id=self.tick,
            )
            # The force residual is sampled at the native interval's start
            # and delivered after execution. Pair its estimate with the measured
            # displacement over that same held-force interval, including the
            # final interval before the next command.
            estimated_work = -float(
                obs["force_N"] @ (row["human_point_end"] - row["human_point"])
            )
            control["estimated_human_out_J"] += estimated_work
            if j == 1:
                self.H_est = min(self.Hcap, self.H_est - control["estimated_human_out_J"])
                control.update(H_est_J=self.H_est, H_est_settled=True)
            row.update(estimated_human_out_J=estimated_work, H_est_J=self.H_est)
            if len(self.observer.records) > 1:
                prior = self.observer.records[-2]
                self.history_allowances.append(
                    self.settings["account"]["history_allowance_per_active_native_J"]
                    if prior["active"] or obs["active"]
                    else 0.0
                )
            # Cover one interval even when its start sample registered no contact:
            # an endpoint/onset has not yet been sampled at the next decision.
            self.last_motion_bound = self.force_envelope_N * np.linalg.norm(
                row["human_point_end"] - row["human_point"]
            )
            self.core.commit(packet)
            self.adapter.accept(self.tick)
            if j == 0:
                self.mapping.accept(proposal, intervened)
            self.previous = row["actual_tau"].copy()
            self.tick += 1
            row.update(
                force_estimate=obs["force_N"],
                work_estimate_J=obs["work_mean_J"],
                work_sigma_J=obs["work_sigma_J"],
                sensor_residual=y,
                nominal_Fref_N=field["Fref"],
                normal_estimate_N=field["Fhat"],
                actual_vs_sensor_residual_error=float(
                    np.max(
                        abs(
                            (
                                row["sensor_tau_external"]
                                - row["J_wrist"].T @ row["sensor_wrist_wrench"]
                            )
                            - row["J_human"].T @ force
                        )
                    )
                ),
            )
            self.records.append(safe(row))
            self.pending_native = None
            if (
                self.mode == "Track"
                and 5.0 <= min(row["Fn_N"], row["Fn_end_N"])
                and max(row["Fn_N"], row["Fn_end_N"]) <= 15.0
            ):
                self.contact_age_s += float(m.opt.timestep)
            else:
                self.contact_age_s = 0.0
            if j == 1 and self.mode == "Brake":
                remaining = self.brake["remaining_J"]
                if not math.isfinite(remaining) or remaining < 0:
                    self.controls.append(safe(control))
                    self.events.append(
                        dict(
                            type="EXECUTED_BRAKE_BUDGET_FAILURE",
                            elapsed_s=float(d.time) - self.epoch,
                            brake_elapsed_s=float(d.time) - self.brake["start"],
                            brake_budget_before_J=control["brake_budget_before_J"],
                            brake_drive_J=control["brake_drive_J"],
                            brake_budget_after_J=remaining,
                        )
                    )
                    raise RuntimeError("Settled Brake budget is negative or nonfinite")
            if errors:
                raise RuntimeError("ACTUAL_INVALID_STATE:" + str(errors))
        self.controls.append(safe(control))
        self.pending_control = None
        return control


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--settings", type=Path, default=ROOT / "v5_settings.toml")
    ap.add_argument("--duration", type=float)
    ap.add_argument("--alpha-h", type=float, help="override the human margin decrease fraction per control step")
    ap.add_argument("--human-cbf-r2", type=float, help="human second-order retention in [0, 1); zero selects first-order shaping")
    ap.add_argument("--out", type=Path)
    ap.add_argument("--viewer", action="store_true")
    ap.add_argument(
        "--scenario", choices=["normal", "brake-admission"], default="normal"
    )
    a = ap.parse_args()
    configuration_error = None
    try:
        settings = tomllib.loads(a.settings.read_text())
        if a.alpha_h is not None:
            settings["qp"]["alpha_H"] = a.alpha_h
        if a.human_cbf_r2 is not None:
            settings["qp"]["human_cbf_r2"] = a.human_cbf_r2
        output_root = ROOT / settings["run"]["output_root"]
    except (OSError, KeyError, TypeError, ValueError) as exc:
        configuration_error = exc
        output_root = ROOT / "results/v5_dual_account_20261203"
    try:
        if a.out is None:
            output_root.mkdir(parents=True, exist_ok=True)
            out = Path(
                tempfile.mkdtemp(
                    prefix=time.strftime("%Y%m%d_%H%M%S_"), dir=output_root
                )
            )
        else:
            out = a.out
            out.mkdir(parents=True, exist_ok=False)
    except OSError as exc:
        ap.error(f"cannot create new output directory: {exc}")
    duration = a.duration
    presetpath = (
        ROOT
        / "results/threepush_proximal_20261202/link4_H18p95_target20_rise10ms_threepush.toml"
    )
    # The portable bundle includes a copy of the archived preset.
    if not presetpath.exists():
        presetpath = ROOT / "docs/v5_inputs/H18p95.toml"
    runner = None
    failure = None
    started = time.perf_counter()
    view = None
    try:
        if configuration_error is not None:
            raise configuration_error
        preset = tomllib.loads(presetpath.read_text())
        if duration is None:
            duration = settings["run"]["duration_s"]
        count = control_periods(duration)
        runner = Run(settings, preset, a.scenario)
        save(
            out / "BOOT.json",
            dict(
                settings=settings,
                preset=preset,
                scenario=a.scenario,
                sim_dt_s=0.001,
                control_Ts_s=0.002,
                hold_native_steps=2,
                qp_shaping_alpha=dict(zip(("C", "H"), runner.qs.account_alphas)),
                human_cbf_r2=runner.qs.human_cbf_r2,
                initial_C_J=runner.C,
                initial_H_J=runner.H,
                H_balance_mode=runner.h_balance_mode,
                effective_H_fixed_J=runner.fixed_h_input_J,
                H_error_J=runner.h_error_J,
                source_inputs=runner.inputs["manifest"],
            ),
        )
        print(
            json.dumps(
                dict(
                    out=str(out),
                    scenario=a.scenario,
                    physics_dt=0.001,
                    control_Ts=0.002,
                    C_J=runner.C,
                    H_J=runner.H,
                )
            ),
            flush=True,
        )
        if a.viewer or settings["run"]["viewer"]:
            import mujoco.viewer

            view = mujoco.viewer.launch_passive(runner.model, runner.data)
        for k in range(count):
            runner.step()
            if view is not None and k % 10 == 0:
                view.sync()
            if k % 50 == 49:
                save(
                    out / "PROGRESS.json",
                    dict(
                        elapsed_s=float(runner.data.time) - runner.epoch,
                        mode=runner.mode,
                        C_J=runner.C,
                        H_J=runner.H,
                        wall_s=time.perf_counter() - started,
                    ),
                )
                print(
                    json.dumps(
                        dict(
                            elapsed_s=round(float(runner.data.time) - runner.epoch, 3),
                            mode=runner.mode,
                            C_J=runner.C,
                            H_J=runner.H,
                            wall_s=time.perf_counter() - started,
                        )
                    ),
                    flush=True,
                )
    except Exception as exc:
        failure = dict(
            type=type(exc).__name__, message=str(exc), traceback=traceback.format_exc()
        )
        print(failure["traceback"], flush=True)
    finally:
        if view is not None:
            view.close()
        if runner is None:
            res = dict(
                status="INITIALIZATION_FAILED",
                requested_duration=repr(duration),
                scenario=a.scenario,
                settings=str(a.settings),
                native_steps=0,
                controls_completed=0,
                actual_sim_s=0.0,
                failure=failure,
                wall_s=time.perf_counter() - started,
            )
            save(out / "RESULT.json", res)
            print(f"Initialization failed. See {out / 'RESULT.json'}", flush=True)
        else:
            save(out / "NATIVE.json", runner.records)
            save(out / "CONTROLS.json", runner.controls)
            save(out / "EVENTS.json", runner.events)
            pending = runner.pending_control
            open_ledger = pending is not None and not pending["ledger_settled"]
            open_human_work = pending["executed_human_out_J"] if open_ledger else 0.0
            open_drive_work = pending["executed_drive_J"] if open_ledger else 0.0
            res = dict(
                status="COMPLETE" if failure is None else "STOPPED_RETAINED",
                failure=failure,
                requested_sim_s=duration,
                actual_sim_s=float(runner.data.time) - runner.epoch,
                wall_s=time.perf_counter() - started,
                native_steps=round(
                    (float(runner.data.time) - runner.epoch) / runner.model.opt.timestep
                ),
                native_records_completed=len(runner.records),
                controls_completed=len(runner.controls),
                final_mode=runner.mode,
                C_J=runner.C,
                H_J=runner.H,
                C_closure_J=runner.C
                - (runner.book_initial[0] - runner.Cwork + runner.credit - runner.paid),
                H_closure_J=runner.H
                - (runner.book_initial[1] - runner.Hwork - runner.Hspill),
                actual_credit_J=runner.credit,
                C_Brake_payment_J=runner.paid,
                brake_budget_remaining_J=runner.brake["remaining_J"] if runner.brake else None,
                brake_drive_work_J=runner.brake["drive_work_J"] if runner.brake else 0.0,
                brake_budget_closure_J=(
                    runner.brake["remaining_J"] - (runner.brake["E0"] - runner.brake["drive_work_J"])
                    if runner.brake else None
                ),
                H_spill_J=runner.Hspill,
                min_C_J=min([runner.C] + [r["C_J"] for r in runner.records]),
                min_H_J=min([runner.H] + [r["H_J"] for r in runner.records]),
                max_Fn_N=max(
                    [0] + [max(r["Fn_N"], r["Fn_end_N"]) for r in runner.records]
                ),
                max_actual_force_N=max(
                    [0] + [np.linalg.norm(r["force"]) for r in runner.records]
                ),
                actual_human_output_J=runner.Hwork + open_human_work,
                settled_human_output_J=runner.Hwork,
                unsettled_human_output_J=open_human_work,
                unsettled_drive_J=open_drive_work,
                observer_work_mean_J=runner.observer.work_mean_J,
                observer_work_sigma_J=runner.observer.work_sigma_J,
                max_sensor_identity_error_Nm=max(
                    [0] + [r["actual_vs_sensor_residual_error"] for r in runner.records]
                ),
                events=runner.events,
                H_lower_at_final_predecision_J=(
                    runner.lower_H()
                    if failure is None
                    else (
                        runner.pending_control["H_lower_J"]
                        if runner.pending_control is not None
                        else runner.controls[-1]["H_lower_J"]
                        if runner.controls
                        else None
                    )
                ),
                H_simulated_reference_J=runner.H,
                H_est_J=runner.H_est,
                H_error_J=runner.h_error_J,
                H_est_minus_error_J=(
                    runner.H_est - runner.h_error_J if runner.h_error_J is not None else None
                ),
                H_balance_mode=runner.h_balance_mode,
                effective_H_fixed_J=runner.fixed_h_input_J,
                scopes=dict(
                    registered_human_contact="ideal simulated contact switch; fixed body/material point; released after each physical interval",
                    H_J="physical reference ledger for evaluation",
                    H_lower_J={
                        "fixed_error": "causal capped estimated balance minus a fixed error allowance; uncalibrated",
                        "fixed": "legacy constant decision balance for timing; no statistical coverage",
                        "posterior": "estimated posterior lower bound used for admission",
                    }[runner.h_balance_mode],
                    H_est_J="estimated held human force at each 1 ms sample times its measured displacement, with outgoing sign; upper cap once per 2 ms command",
                    account_settlement="one 2 ms command; both actual native work samples are summed before the cap",
                    no_production_FD=True,
                    no_Track_postselection_rollout=True,
                    first_Brake_gate=True,
                    brake_budget="from one actuator transfer at switch; signed measured drive work settled per command",
                    rate_is_simulated_not_realtime=True,
                    work_and_prediction_allowances="configured uncalibrated; no probability/continuous guarantee",
                    human_sensor="native inverse-dynamics joint-torque + compensated original wrist sensor, Gaussian sensor surrogate; simulated noise is uncalibrated",
                    third_input="original 20 N target ceiling with a causal impulse cap retimed to 1 ms",
                ),
            )
            if failure is not None:
                partial = res["native_steps"] - 2 * res["controls_completed"]
                res["partial_control_native_steps"] = partial
                if partial or runner.pending_native is not None:
                    save(
                        out / "PARTIAL_CONTROL.json",
                        dict(
                            completed_native_steps=partial,
                            command=runner.pending_control,
                            unsettled_native_record=runner.pending_native,
                        ),
                    )
            save(out / "RESULT.json", res)
            print(json.dumps(safe(res), indent=2), flush=True)
    return 0 if failure is None else 2


if __name__ == "__main__":
    raise SystemExit(main())
