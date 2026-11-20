"""Independent readback of C advisor actual native records; no dynamics/replay.

Only mj_kinematics, mj_comPos and Jacobian queries evaluate a native model.
Outputs go to a new directory. See NATIVE_AUDIT_USAGE.md for acceptance policy.
"""
from __future__ import annotations

import argparse
import ast
import copy
import csv
import hashlib
import importlib
import io
import json
import math
from pathlib import Path
import subprocess
import sys
from dataclasses import asdict

import mujoco
import numpy as np

ROOT = Path(__file__).resolve().parents[1]
STUDY = ROOT / "results/track-compliance/outputs/force_field_v1/advisor_three_pushes"
TIME_TOL = 2e-8
ENERGY_TOL = 1e-8
POSITION_TOL = 1e-9
TORQUE_TOL = 1e-7
POWER_TOL = 1e-10
HAND_FORCE_TOL = 1e-10
MIN_POST_TRACK_S = 1.
REQUIRED_HASHES = ("run/physical_log.npz", "run/ticks.json", "run/inputs.json",
                   "run/config.json", "native_model.mjb")


def plain(x):
    if isinstance(x, np.ndarray):
        return plain(x.tolist())
    if isinstance(x, np.generic):
        return plain(x.item())
    if isinstance(x, float) and not math.isfinite(x):
        return None
    if isinstance(x, dict):
        return {str(k): plain(v) for k, v in x.items()}
    if isinstance(x, (tuple, list)):
        return [plain(v) for v in x]
    return x


def sha(value):
    return hashlib.sha256(value).hexdigest()


def write_json(path, value):
    path.write_text(json.dumps(plain(value), indent=2, allow_nan=False) + "\n")


def write_csv(path, rows):
    keys = list(dict.fromkeys(k for row in rows for k in row)) or ["no_records"]
    with path.open("x", newline="") as stream:
        writer = csv.DictWriter(stream, fieldnames=keys)
        writer.writeheader()
        for row in rows:
            writer.writerow({k: json.dumps(plain(v), separators=(",", ":"))
                             if isinstance(v, (dict, list, tuple, np.ndarray)) else plain(v)
                             for k, v in row.items()})


def maximum(x, default=0.):
    a = np.asarray(x)
    return float(np.max(a)) if a.size else default


def error(x, y):
    return maximum(np.abs(np.asarray(x) - np.asarray(y)))


def longest(mask, dt):
    a = np.r_[False, np.asarray(mask, bool), False].astype(np.int8)
    edges = np.flatnonzero(np.diff(a))
    return float(np.max(edges[1::2] - edges[::2]) * dt) if len(edges) else 0.


def confined(path):
    p = Path(path).expanduser().resolve()
    if not p.is_relative_to(ROOT):
        raise ValueError(f"Path outside authorized C workspace: {p}")
    return p


class Audit:
    def __init__(self, root, source, expected_weight=10., post_track_s=1., expected_gain_m_s_N=.01):
        self.root = confined(root)
        self.source = confined(source)
        self.expected_weight = expected_weight
        self.expected_gain_m_s_N = expected_gain_m_s_N
        self.post_track_s = float(post_track_s)
        if not math.isfinite(self.post_track_s) or self.post_track_s < MIN_POST_TRACK_S:
            raise ValueError("At least 1s of actual post-recovery Track is required")
        self.matched_off_maximum_s = None
        self.hashes, self.files, self.checks, self.details = {}, {}, {}, {}
        self.metrics, self.tables, self.limitations = {}, {}, []
        self.explicit_failure = False

    def check(self, name, value, **detail):
        self.checks[name] = None if value is None else bool(value)
        self.details[name] = plain(detail)
        return self.checks[name]

    def read(self, key, required=True, kind="json"):
        p = self.root / key
        if not p.resolve().is_relative_to(ROOT):
            raise ValueError(f"Input symlink/path leaves authorized C workspace: {p}")
        if not p.exists():
            if required:
                raise ValueError(f"Missing {key}")
            return None
        b = p.read_bytes()
        self.files[key] = p
        self.hashes[key] = sha(b)
        if kind == "bytes":
            return b
        if kind == "npz":
            with np.load(io.BytesIO(b), allow_pickle=False) as z:
                return {k: z[k] for k in z.files}
        return json.loads(b)

    def load(self):
        self.a = self.read("run/physical_log.npz", kind="npz")
        self.ticks = self.read("run/ticks.json")
        self.inputs = self.read("run/inputs.json")
        self.config_record = self.read("run/config.json")
        self.cfg = self.config_record["config"]
        self.initial = self.read("run/initial.npz", kind="npz")
        self.rounds = self.read("run/rounds.json")
        self.transfers = self.read("run/transfers.json")
        self.credit = self.read("run/task_credit_events.json")
        self.events = self.read("run/events.json")
        self.blocks = self.read("run/blocks.json")
        self.summary = self.read("run/summary.json", False) or {}
        self.checkpoint = self.read("run/checkpoint.json", False) or {}
        self.attempts = self.read("run/attempts.json", False) or []
        self.invocation = self.read("INVOCATION.json", False) or {}
        self.recipe = self.read("RECIPE.json", False) or {}
        self.entry = self.read("run/controlled_entry.json", False) or {}
        self.read("engine_result.json", False)
        self.read("OBSERVATIONAL_STOP.json", False)
        self.read("RESUMED_SOURCE.json", False)
        self.read("run/runner_exception.json", False)
        self.read("run/source_hashes.json", False)
        self.generated = self.read("generated_host_engine.py", False, "bytes")
        self.model_key = "native_model.mjb" if (self.root / "native_model.mjb").exists() else "run/native_model.mjb"
        self.read(self.model_key, kind="bytes")
        self.model = mujoco.MjModel.from_binary_path(str(self.root / self.model_key))
        self.dt = float(self.model.opt.timestep)
        self.tf = .001
        self.nsub = round(self.tf / self.dt)
        self.n, self.k = len(self.a["t"]), len(self.ticks)
        if not self.n or self.n != self.nsub * self.k:
            raise ValueError(f"Native/tick checkpoint mismatch: {self.n}/{self.k}; retry after a durable write")
        required = ["t_end", "q", "q_end", "qvel", "tau_a", "ctrl", "P_a", "p_H",
                    "human_force", "human_point", "human_velocity", "task_force", "E_c", "b_E",
                    "B_H", "E_c_start", "B_H_start", "spill_E_J", "spill_H_J", "c_T", "c_R",
                    "delta_U_g_J", "native_Fn_end_N", "reference_phase_rad", "reference_rate_rad_s",
                    "phase", "n_unexpected", "task_verified_execution", "task_credit_release_J"]
        missing = [k for k in required if k not in self.a]
        if missing:
            raise ValueError(f"Missing native channels: {missing}")
        if any(len(v) != self.n for v in self.a.values()):
            raise ValueError("Native channel lengths differ")
        self.t = self.a["t"]
        self.end = float(self.a["t_end"][-1])
        self.start = float(self.t[0])
        self.modes_fast = np.array([x["mode"] for x in self.ticks])
        self.modes = np.repeat(self.modes_fast, self.nsub)
        self.fn = self.a["task_force"][:, 2]
        self.fnorm = np.linalg.norm(self.a["human_force"], axis=1)
        self.unit = np.divide(self.a["human_force"], self.fnorm[:, None],
                              out=np.zeros((self.n, 3)), where=self.fnorm[:, None] > 0)
        self.parallel = np.einsum("ij,ij->i", self.unit, self.a["human_velocity"])
        self.closed = bool(self.summary) and not str(self.checkpoint.get("status", "")).startswith("running")
        self.explicit_failure = bool(self.summary.get("first_failure") or "OBSERVATIONAL_STOP.json" in self.files
                                     or (self.root / "run/runner_exception.json").exists()
                                     or any(x.get("failure") for x in self.ticks))
        # Import frozen definitions/helpers only; never instantiate a simulator or replay object.
        sys.path.insert(0, str(self.source))
        ff = importlib.import_module("kuka_table_sim.force_field")
        ds = importlib.import_module("kuka_table_sim.dual_fast_step")
        scene = importlib.import_module("kuka_table_sim.scene")
        if Path(ff.__file__).resolve() != self.source / "kuka_table_sim/force_field.py":
            raise ValueError("Wrong force-field module imported")
        self.ff, self.ds = ff, ds
        self.limits, self.arm = ds.FastLimits(), scene.ArmIndex.from_model(self.model)
        self.field = ff.ForceFieldConfig(**self.cfg["force_field"])
        u = np.clip((self.fnorm - self.field.deadband_N) /
                    (self.field.full_activation_N - self.field.deadband_N), 0, 1)
        activation = u**3 * (10 - 15*u + 6*u*u)
        target_speed = activation * self.field.target_speed_m_s * np.tanh(
            self.field.gain_m_s_N * self.fnorm / self.field.target_speed_m_s)
        self.target = target_speed[:, None] * self.unit  # Also meaningful as an OFF diagnostic.
        return self

    def index(self, t, endpoint=False):
        i = round((float(t) - self.start) / self.dt)
        last = self.n if endpoint else self.n - 1
        if i < 0 or i > last or abs(self.start + i*self.dt - t) > TIME_TOL:
            raise ValueError(f"Time {t} not an actual saved native boundary")
        return i

    def available(self, condition):
        return bool(condition) if self.closed else (True if condition else None)

    def provenance(self):
        manifest = self.invocation.get("source", {})
        if not manifest:
            manifest = json.loads((self.source.parent / "SOURCE.json").read_text())
        source_bad = []
        for key, expected in manifest.get("source_sha256", {}).items():
            p = self.source / key
            if not p.is_file() or sha(p.read_bytes()) != expected:
                source_bad.append(key)
        self.metrics["provenance"] = dict(source_manifest=manifest,
            source_files_verified=len(manifest.get("source_sha256", {})), source_mismatches=source_bad,
            invocation=self.invocation, field_config=asdict(self.field))
        self.check("frozen_source_provenance", bool(manifest.get("source_sha256")) and not source_bad,
                   mismatches=source_bad)
        expected_model = manifest.get("inputs_sha256", {}).get("native_model.mjb")
        self.check("native_model_matches_frozen_admission", bool(expected_model)
                   and self.hashes[self.model_key] == expected_model,
                   model_sha256=self.hashes[self.model_key], frozen_model_sha256=expected_model)
        initial_path = self.cfg.get("component_anchor_path")
        initial_hash = self.entry.get("metadata", {}).get("source_sha256")
        entry_ok = False
        if initial_path and Path(initial_path).resolve().is_relative_to(ROOT) and Path(initial_path).exists():
            entry_ok = sha(Path(initial_path).read_bytes()) == initial_hash
            z = np.load(initial_path, allow_pickle=False)
            entry_ok &= all(np.array_equal(self.initial[k], z[k])
                            for k in ["plant", "previous", "energy", "B_H", "n_steps", "n_updates"])
            z.close()
        self.check("original_admission_preserved", entry_ok, source=initial_path, sha256=initial_hash)
        self.check("fresh_original_run", "RESUMED_SOURCE.json" not in self.files and bool(self.invocation),
                   resumed_source="RESUMED_SOURCE.json" in self.files)
        archived_host = self.read("advisor_c_host.py", False, "bytes")
        archived_runner = None
        archived_runner_name = None
        for candidate in ["run_c_advisor_v3.py", "run_c_advisor_v2.py", "run_c_advisor.py"]:
            if (self.root/candidate).exists():
                archived_runner = self.read(candidate, kind="bytes")
                archived_runner_name = candidate
                break
        provenance_ok = (archived_host is not None and archived_runner is not None
                         and sha(archived_host) == self.invocation.get("host_sha256")
                         and sha(archived_runner) == self.invocation.get("runner_sha256"))
        self.check("archived_host_runner_hashes", provenance_ok,
                   archived_runner=archived_runner_name,
                   note="Archive hashes must match invocation; runtime loops are checked independently below")
        ast_ok = False
        if self.generated:
            original = ast.parse((self.source/"kuka_table_sim/stage9_study.py").read_text())
            original_fn = next(x for x in original.body if isinstance(x, ast.FunctionDef) and x.name == "run")
            generated_fn = ast.parse(self.generated).body[0]
            index = next(i for i,x in enumerate(original_fn.body) if isinstance(x, ast.Try))
            generated_tail = copy.deepcopy(generated_fn.body[2:])
            generated_loop = generated_tail[0].body[0]
            leading = generated_loop.body.pop(0)
            normalized = lambda body: ast.dump(ast.Module(body=body, type_ignores=[]), include_attributes=False)
            ast_ok = (isinstance(leading, ast.Expr) and isinstance(leading.value, ast.Yield)
                      and normalized(generated_tail) == normalized(original_fn.body[index:])
                      and normalized(generated_fn.body[1].body) == normalized(original_fn.body[1:index])
                      and normalized([generated_fn.body[0]]) == normalized([original_fn.body[0]]))
        self.check("generated_engine_native_body_unchanged", ast_ok,
                   note="Read-only AST comparison of fresh initialization and complete original loop/finalization, removing only leading host yield")
        actual = self.field
        unchanged = (actual.gain_m_s_N == self.expected_gain_m_s_N and actual.deadband_N == .1
                     and actual.full_activation_N == 1. and actual.target_speed_m_s == .04)
        self.check("declared_field_configuration", unchanged and actual.weight == self.expected_weight
                   and self.recipe.get("field", {}).get("weight", 1000.) == actual.weight
                   and self.recipe.get("field", {}).get("gain_m_s_N", .01) == actual.gain_m_s_N,
                   expected_weight=self.expected_weight, expected_gain_m_s_N=self.expected_gain_m_s_N,
                   actual=asdict(actual), record_binding="Every active record is centrally validated against this exact config")
        targets = [r.get("force_target_N") for r in self.ticks
                   if r["mode"] == "Track" and r.get("force_target_N") is not None]
        circle = self.config_record.get("circle", {})
        self.check("original_wiping_task", bool(targets) and error(targets, 10.) < 1e-10
                   and circle.get("radius_m") == .1 and circle.get("period_s") == 30.
                   and circle.get("force_amplitude_N") == 0., circle=circle,
                   recorded_Track_force_targets_N=sorted(set(targets)))
        self.check("original_guard_and_limit_configuration",
                   self.cfg.get("eta_H_J") == .00115 and self.cfg.get("eta_E_J") == .015
                   and self.cfg.get("tool_speed_m_s") == .2
                   and self.cfg.get("Track_force_low_N") is None
                   and self.cfg.get("controller_accounting") == "gravity_settled"
                   and self.cfg.get("native_force_upper_advisory") is True
                   and self.cfg.get("lambda_H") == [4., 4.] and self.cfg.get("lambda_E") == 200.
                   and self.limits.joint_margin_rad == .01 and self.limits.joint_speed_rad_s == 2.
                   and self.limits.tool_low_m == (.35,-.35,.145) and self.limits.tool_high_m == (.95,.35,.35)
                   and self.limits.slew_Nm_s == (300.,300.,250.,250.,200.,150.,150.)
                   and self.limits.force_high_N == 15. and self.limits.energy_tolerance_J == 1e-10
                   and self.limits.geometry_tolerance == 1e-7,
                   original_FastLimits=asdict(self.limits))

    def timing(self):
        a = self.a
        tick_time = np.array([x["t_s"] for x in self.ticks])
        self.check("native_tick_alignment", error(tick_time, self.t[::self.nsub]) < TIME_TOL
                   and error(np.diff(self.t), self.dt) < TIME_TOL
                   and error(a["t_end"] - self.t, self.dt) < TIME_TOL
                   and self.nsub == 4 and abs(self.dt - .00025) < 1e-15,
                   native_rows=self.n, fast_ticks=self.k, native_dt_s=self.dt, fast_dt_s=self.tf)
        channels = ["t", "q", "q_end", "qvel", "tau_a", "ctrl", "P_a", "p_H", "human_force",
                    "human_point", "human_velocity", "task_force", "native_Fn_end_N", "E_c", "B_H",
                    "E_c_start", "B_H_start", "b_E", "c_T", "c_R", "delta_U_g_J", "spill_E_J", "spill_H_J"]
        bad = [k for k in channels if not np.isfinite(a[k]).all()]
        self.check("physical_channels_finite", not bad, nonfinite=bad,
                   diagnostic_NaN_channels_allowed=["S_T_unknown", "D_T_unknown", "task_force_predicted", "P_task_predicted"])
        nq, nv = self.model.nq, self.model.nv
        plant = self.initial["plant"]
        self.check("initial_native_state", abs(float(plant[0]) - self.start) < TIME_TOL
                   and error(plant[1:1+nq], a["q"][0]) < POSITION_TOL
                   and error(plant[1+nq:1+nq+nv], a["qvel"][0]) < POSITION_TOL,
                   note="Decode leading time/qpos/qvel coordinates of archived native state; no state restoration")
        continuity = error(a["q_end"][:-1], a["q"][1:])
        max_step = maximum(np.abs(a["q_end"] - a["q"]))
        self.check("q_continuity", continuity < POSITION_TOL
                   and max_step <= self.limits.joint_speed_rad_s*self.dt + self.limits.geometry_tolerance,
                   endpoint_to_next_start_error_rad=continuity, max_native_q_step_rad=max_step)
        phase = a["reference_phase_rad"][::self.nsub]
        rate = a["reference_rate_rad_s"][::self.nsub]
        phase_bound = np.maximum(abs(rate[:-1]), abs(rate[1:]))*self.tf + 1e-4
        phase_error = maximum(abs(np.diff(phase)) - phase_bound)
        refs = np.array([[(np.nan if v is None else float(v)) for v in (x.get("reference_x") or [None]*3)]
                         for x in self.ticks])
        valid = np.isfinite(refs[:, :2]).all(axis=1)
        pairs = valid[:-1] & valid[1:] & (self.modes_fast[:-1] == "Track") & (self.modes_fast[1:] == "Track")
        ref_step = maximum(np.linalg.norm(np.diff(refs[:, :2], axis=0)[pairs], axis=1))
        self.check("reference_continuity", phase_error <= 1e-8 and ref_step <= .2*self.tf + 1e-6,
                   max_phase_step_rad=maximum(abs(np.diff(phase))), phase_bound_excess_rad=phase_error,
                   saved_Track_reference_pairs=int(pairs.sum()), max_saved_XY_reference_step_m=ref_step,
                   reference_XY_missing_ticks=int((~valid).sum()),
                   policy="Phase step bounded by adjacent recorded rates*1ms+1e-4rad; saved Track XY step <=.201mm")
        self.refs = refs
        self.check("no_recorded_execution_failure", not self.explicit_failure,
                   first_failure=self.summary.get("first_failure"), observational_stop="OBSERVATIONAL_STOP.json" in self.files)
        self.check("closed_run_records_available", True if self.closed else None,
                   checkpoint=self.checkpoint.get("status"),
                   note="Legacy summary.passed/terminal-E demonstration predicates are not adopted as acceptance")

    def declared_hand_program(self):
        """Rebuild immutable exogenous episodes; never call a runner/factory."""
        hands = importlib.import_module("kuka_table_sim.demo_hands")
        if Path(hands.__file__).resolve() != self.source/"kuka_table_sim/demo_hands.py":
            raise ValueError("Wrong frozen hand module imported")
        episodes, errors, declarations = [], [], []
        specs = {p["name"]: p for p in self.recipe.get("pushes", [])}
        for ep in self.inputs:
            name, start = ep["name"], float(ep["time_s"])
            ramp, hold = float(ep["ramp_s"]), float(ep["hold_s"])
            transition = float(ep.get("anchor_transition_start_s", start))
            duration = float(ep["anchor_duration_s"])
            initial, final = np.asarray(ep["anchor"], float), np.asarray(ep["anchor_final"], float)
            K, D = np.asarray(ep["K"], float), np.asarray(ep["D"], float)
            kind = ep["anchor_kind"]
            if ep["body"] != self.cfg["human_body"] or not np.array_equal(ep["local"], self.cfg["human_local"]):
                errors.append(f"{name}: body/local point differs from run contract")
            if K.shape != (3,3) or D.shape != (3,3):
                raise ValueError(f"{name}: exact declared 3x3 K/D matrices required")
            if ep["end_s"] != start+2*ramp+hold or ep.get("release_s", ramp) != ramp:
                errors.append(f"{name}: end/release differs from original symmetric hand window")
            spec = ep.get("input_spec")
            if spec is not None:
                if name in specs and spec != specs[name]:
                    errors.append(f"{name}: actual input specification differs from declared recipe")
                expected_kind = "linear" if spec.get("anchor_kind") == "linear" else "quintic"
                expected_start = start+(float(spec.get("anchor_start_offset_s", 0.)) if kind == "quintic" else 0.)
                expected_duration = float(spec.get("anchor_duration_s", 2*ramp+hold)) if kind == "quintic" else 2*ramp+hold
                if kind != expected_kind or transition != expected_start or duration != expected_duration:
                    errors.append(f"{name}: anchor kind/start/duration differs from input specification")
                if ramp != spec.get("ramp_s", .3) or hold != spec.get("hold_s", .5):
                    errors.append(f"{name}: activity window differs from input specification")
                rank = spec.get("rank", "plane")
                direction = np.asarray(ep["anchor_offset_direction_world"], float)
                projection = (np.asarray(ep["planar_projection_world"], float) if rank == "plane"
                              else np.outer(direction, direction) if rank == "direction" else np.eye(3))
                if not np.array_equal(K, float(spec.get("K", 0.))*projection) or not np.array_equal(D, float(spec.get("D", 0.))*projection):
                    errors.append(f"{name}: K/D coefficients differ from input specification")
                if not np.array_equal(initial, np.asarray(ep["point"])+float(spec.get("offset_m", 0.))*direction):
                    errors.append(f"{name}: anchor initial point differs from installed geometry/offset")
                if kind == "quintic" and not np.array_equal(final, initial+np.asarray(spec.get("anchor_displacement_world", [0.,0.,0.]), float)):
                    errors.append(f"{name}: anchor displacement differs from input specification")
            if kind == "linear":
                if spec is not None:
                    velocity = (np.asarray(ep["planar_projection_world"])@np.asarray(ep["velocity"])
                                if spec.get("anchor_follow_nominal") else np.asarray(spec.get("anchor_velocity_world", [0.,0.,0.]), float))
                    if not np.array_equal(final, initial+duration*velocity):
                        errors.append(f"{name}: linear endpoint differs from prescribed velocity")
                else:
                    velocity = (final-initial)/duration
                endpoint = velocity
            elif kind == "quintic":
                endpoint = final
            else:
                raise ValueError(f"{name}: unsupported anchor kind {kind}")
            anchor = hands.FrozenAnchor(kind, initial, endpoint, transition, duration)
            episodes.append(hands.FrozenEpisode(anchor, K, D, start, ramp, hold, ep["body"], ep["local"]))
            declarations.append(dict(name=name, anchor_kind=kind, anchor_transition_start_s=transition,
                anchor_duration_s=duration, hand_start_s=start, hand_end_s=ep["end_s"], ramp_s=ramp, hold_s=hold))
        return hands.CompositeHand(tuple(episodes), self.cfg["human_body"], self.cfg["human_local"]), errors, declarations

    def declared_hand_force(self):
        """Evaluate the frozen central force program on every actual saved source row."""
        self.tables["HAND_FORCE_ERRORS.csv"] = []
        try:
            program, errors, declarations = self.declared_hand_program()
            predicted = np.array([program(float(t), point, velocity) for t,point,velocity in
                zip(self.t, self.a["human_point"], self.a["human_velocity"])])
            residual = np.abs(predicted-self.a["human_force"])
            bad = np.flatnonzero(np.any(residual > HAND_FORCE_TOL, axis=1) | ~np.isfinite(predicted).all(axis=1))
            detail = dict(native_rows_evaluated=self.n, tolerance_N=HAND_FORCE_TOL,
                max_component_error_N=maximum(residual), failing_native_rows=len(bad),
                bit_equal_native_rows=int(np.all(predicted == self.a["human_force"], axis=1).sum()),
                declaration_errors=errors, declarations=declarations,
                central_program="kuka_table_sim.demo_hands.CompositeHand", program_sha256=program.fingerprint(),
                program=program.to_dict(), point_source="Every actual logged human_point/human_velocity at exact raw t; full FK binding checked separately")
            self.check("declared_hand_force_reconstruction", not errors and not len(bad), **detail)
            self.metrics["declared_hand_force"] = plain(detail)
            self.tables["HAND_FORCE_ERRORS.csv"] = [dict(native_index=int(i),time_s=self.t[i],
                declared_force_N=predicted[i],actual_force_N=self.a["human_force"][i],
                max_component_error_N=maximum(residual[i])) for i in bad[:1000]]
        except (ValueError, TypeError, KeyError) as exc:
            self.check("declared_hand_force_reconstruction", False, error=str(exc),
                       note="Unsupported or inconsistent declared hand program; never silently bypassed")

    def ledger(self):
        a, cfg, n, dt = self.a, self.cfg, self.n, self.dt
        paid = np.zeros(n + 1)
        receipts, receipt_ok = [], True
        for rec in self.transfers:
            amount = float(rec.get("delta_J", rec.get("amount_J", 0.)))
            i = self.index(rec["time_s"], endpoint=True)
            before, after = np.array(rec["before_J"]), np.array(rec["after_J"])
            active = any(e["time_s"] - TIME_TOL <= rec["time_s"] < e["end_s"] - TIME_TOL for e in self.inputs)
            last_end = max([e["end_s"] for e in self.inputs if e["end_s"] <= rec["time_s"] + TIME_TOL]
                           + [self.start])
            ok = (math.isfinite(amount) and amount >= 0 and not active
                  and rec["time_s"] - last_end >= cfg["no_contact_dwell_s"] - TIME_TOL
                  and not rec.get("contact_active", True)
                  and rec.get("no_contact_duration_s", 0.) >= cfg["no_contact_dwell_s"] - TIME_TOL
                  and rec.get("mode") in ("Track", "Yield")
                  and error(after - before, [-amount, amount]) < ENERGY_TOL)
            if i < n:
                ok &= error(after, [a["E_c_start"][i] - 1., a["B_H_start"][i]]) < ENERGY_TOL
            paid[i] += amount
            receipt_ok &= ok
            receipts.append(dict(kind="paid_E_to_H", time_s=rec["time_s"], amount_J=amount,
                                 valid=bool(ok), native_boundary=i))
        native_E_delta = dt*(a["c_T"] + a["c_R"] - a["P_a"]) + a["delta_U_g_J"] - a["spill_E_J"]
        native_H_delta = -dt*a["p_H"] - a["spill_H_J"]
        e0, h0 = float(self.initial["energy"]), float(self.initial["B_H"])
        expected_E = e0 + np.cumsum(native_E_delta - paid[:-1])
        expected_H = h0 + np.cumsum(native_H_delta + paid[:-1])
        local_e = a["E_c"] - a["E_c_start"] - native_E_delta
        local_h = a["B_H"] - a["B_H_start"] - native_H_delta
        between_e = a["E_c_start"] - (np.r_[e0, a["E_c"][:-1]] - paid[:-1])
        between_h = a["B_H_start"] - (np.r_[h0, a["B_H"][:-1]] + paid[:-1])
        residuals = dict(global_E_J=error(a["E_c"], expected_E), global_H_J=error(a["B_H"], expected_H),
                         local_E_J=maximum(abs(local_e)), local_H_J=maximum(abs(local_h)),
                         boundary_E_J=maximum(abs(between_e)), boundary_H_J=maximum(abs(between_h)),
                         bE_coordinate_J=error(a["b_E"], a["E_c"] - 1.))
        self.check("ledger_step_jump_and_global_closure", max(residuals.values()) < ENERGY_TOL,
                   **residuals, raw_cT_already_contains_credit_jumps=True)
        self.check("paid_receipts_and_contact_admission", receipt_ok, count=len(self.transfers),
                   paid_total_J=float(paid.sum()))
        paid_credit = [r for r in self.credit if r.get("paid")]
        credit_ok, origin_end = True, 0
        for rec in paid_credit:
            i = self.index(rec["time_s"], endpoint=True)
            lo, hi = rec["origin_start_row"], rec["origin_end_row"]
            measured = float(np.sum(a["contact_eligible_credit_W"][lo:hi])*dt)
            amount = float(rec["credited_J"])
            ok = (0 <= lo < hi <= i <= n and lo >= origin_end and i > 0 and amount >= 0
                  and abs(a["task_credit_release_J"][i-1] - amount) < ENERGY_TOL
                  and abs(measured - rec["measured_eligible_J"]) < ENERGY_TOL
                  and amount <= measured + rec.get("carry_in_J", 0.) + ENERGY_TOL
                  and abs(rec["after_E_c_J"]-rec["before_E_c_J"]-amount+rec["spill_J"]) < ENERGY_TOL
                  and abs(rec["after_E_c_J"]-a["E_c"][i-1]) < ENERGY_TOL
                  and rec.get("predicted_credit_J", 0.) == 0.
                  and rec.get("certificate_feasible") is True
                  and rec.get("pending_commands_sha256") == rec.get("post_pending_commands_sha256")
                  and np.all(a["task_verified_execution"][lo:hi])
                  and abs(rec["after_H_J"] - rec["before_H_J"]) < ENERGY_TOL)
            origin_end = hi
            credit_ok &= ok
            receipts.append(dict(kind="earned_task_credit", time_s=rec["time_s"], amount_J=amount,
                                 origin_start_row=lo, origin_end_row=hi, measured_eligible_J=measured,
                                 valid=bool(ok), native_boundary=i))
        total_credit = sum(r["credited_J"] for r in paid_credit)
        credit_ok &= (abs(total_credit - float(a["c_T"].sum()*dt)) < ENERGY_TOL
                      and error(a["task_credit_release_J"], a["c_T"]*dt) < ENERGY_TOL
                      and np.all(a["c_T"] >= 0) and np.all(a["c_R"] == 0))
        self.check("actual_task_credit_receipts", credit_ok, credited_J=total_credit,
                   raw_cT_integral_J=float(a["c_T"].sum()*dt),
                   note="Receipts reconcile raw c_T; they are NOT added to E a second time")
        banks = np.r_[a["b_E"], a["E_c_start"] - 1., a["B_H"], a["B_H_start"]]
        floor_ok = float(banks.min()) >= -self.limits.energy_tolerance_J
        cap_ok = (maximum(a["E_c"]) <= 1. + cfg["b_E_cap_J"] + ENERGY_TOL
                  and maximum(a["B_H"]) <= cfg["H_cap_J"] + ENERGY_TOL)
        self.check("native_account_floors_and_caps", floor_ok and cap_ok,
                   min_available_E_J=float(min(a["b_E"].min(), (a["E_c_start"]-1.).min())),
                   min_H_J=float(min(a["B_H"].min(), a["B_H_start"].min())))
        self.metrics["ledger"] = dict(**residuals, initial_E_c_J=e0, initial_H_J=h0,
            signed_human_work_J=float(a["p_H"].sum()*dt), positive_outgoing_work_J=float(np.maximum(a["p_H"], 0).sum()*dt),
            incoming_human_work_J=float(-np.minimum(a["p_H"], 0).sum()*dt),
            spill_H_J=float(a["spill_H_J"].sum()), spill_E_J=float(a["spill_E_J"].sum()),
            paid_E_to_H_J=float(paid.sum()), task_credit_J=total_credit,
            final_boundary_banks_J=[float(a["E_c"][-1]-1.-paid[-1]), float(a["B_H"][-1]+paid[-1])])
        self.paid = paid
        self.tables["LEDGER_RECEIPTS.csv"] = receipts
        bad = np.flatnonzero(np.maximum.reduce([abs(local_e), abs(local_h), abs(between_e), abs(between_h)]) > ENERGY_TOL)
        self.tables["LEDGER_ERRORS.csv"] = [dict(native_index=int(i), t_s=self.t[i], local_E_J=local_e[i],
            local_H_J=local_h[i], boundary_E_J=between_e[i], boundary_H_J=between_h[i]) for i in bad[:1000]]

    def kinematics(self):
        m, a, n = self.model, self.a, self.n
        d = mujoco.MjData(m)
        site, body = m.site("tcp").id, m.body(self.cfg["human_body"]).id
        table, tip = m.geom("tabletop").id, m.geom("tool_tip").id
        local = np.asarray(self.cfg["human_local"])
        self.tcp = np.empty((n+1, 3)); self.point = np.empty((n+1, 3))
        self.tcp_v = np.empty((n, 3)); self.point_v = np.empty((n, 3)); self.gap = np.full(n+1, np.nan)
        jp, jr, jh = [np.empty((3, m.nv)) for _ in range(3)]
        qpos = np.vstack([a["q"], a["q_end"][-1]])
        for i, q in enumerate(qpos):
            d.qpos[:] = q
            mujoco.mj_kinematics(m, d)
            mujoco.mj_comPos(m, d)
            self.tcp[i] = d.site_xpos[site]
            self.point[i] = d.xpos[body] + d.xmat[body].reshape(3, 3) @ local
            if i < n:
                mujoco.mj_jacSite(m, d, jp, jr, site)
                mujoco.mj_jac(m, d, jh, None, self.point[i], body)
                self.tcp_v[i], self.point_v[i] = jp @ a["qvel"][i], jh @ a["qvel"][i]
            if int(m.geom_type[table]) == int(mujoco.mjtGeom.mjGEOM_BOX):
                normal = d.geom_xmat[table].reshape(3, 3)[:, 2]
                plane = d.geom_xpos[table] + normal*m.geom_size[table, 2]
                rotation, size = d.geom_xmat[tip].reshape(3, 3), m.geom_size[tip]
                kind, c = int(m.geom_type[tip]), rotation.T @ normal
                if kind == int(mujoco.mjtGeom.mjGEOM_SPHERE): support = size[0]
                elif kind == int(mujoco.mjtGeom.mjGEOM_BOX): support = abs(c) @ size
                elif kind == int(mujoco.mjtGeom.mjGEOM_CAPSULE): support = size[0] + size[1]*abs(c[2])
                elif kind == int(mujoco.mjtGeom.mjGEOM_CYLINDER): support = size[0]*math.sqrt(max(0., 1-c[2]**2)) + size[1]*abs(c[2])
                elif kind == int(mujoco.mjtGeom.mjGEOM_ELLIPSOID): support = np.linalg.norm(c*size)
                else: support = np.nan
                self.gap[i] = normal @ (d.geom_xpos[tip] - plane) - support
        fk_error, v_error = error(self.point[:-1], a["human_point"]), error(self.point_v, a["human_velocity"])
        self.check("full_native_material_point_FK", fk_error < POSITION_TOL and v_error < POSITION_TOL,
                   position_error_m=fk_error, velocity_error_m_s=v_error, native_samples=n)
        lim = self.limits
        joint_lo, joint_hi = m.jnt_range[self.arm.joint_ids].T
        q_all = qpos[:, self.arm.qpos_adr]
        joint_margin = min(float((q_all-joint_lo).min()), float((joint_hi-q_all).min()))
        speed = np.linalg.norm(self.tcp_v, axis=1)
        workspace_lo = float((self.tcp - np.array(lim.tool_low_m)).min())
        workspace_hi = float((np.array(lim.tool_high_m) - self.tcp).min())
        self.check("native_joint_workspace_speed_limits",
                   joint_margin >= lim.joint_margin_rad - lim.geometry_tolerance
                   and maximum(abs(a["qvel"][:, self.arm.dof_adr])) <= lim.joint_speed_rad_s + lim.geometry_tolerance
                   and workspace_lo >= -lim.geometry_tolerance and workspace_hi >= -lim.geometry_tolerance
                   and maximum(speed) <= self.cfg["tool_speed_m_s"] + lim.geometry_tolerance,
                   min_joint_distance_to_limit_rad=joint_margin, required_joint_margin_rad=lim.joint_margin_rad,
                   max_joint_speed_rad_s=maximum(abs(a["qvel"])), max_TCP_speed_m_s=maximum(speed),
                   TCP_min_m=self.tcp.min(axis=0), TCP_max_m=self.tcp.max(axis=0),
                   TCP_final_position_included=True)
        self.limitations.append("Velocity hard limits cover every logged native source state. Final successor q_end is included in FK/workspace; final successor velocity is not separately logged. No acceleration/contact-force dynamics are reconstructed.")
        self.metrics["kinematics"] = dict(FK_point_max_error_m=fk_error, FK_velocity_max_error_m_s=v_error,
            tool_support_plane_gap_min_m=float(np.nanmin(self.gap)) if np.isfinite(self.gap).any() else None,
            tool_support_plane_gap_max_m=float(np.nanmax(self.gap)) if np.isfinite(self.gap).any() else None,
            gap_scope="Exact supported-primitive support to tabletop upper plane; not finite-box collision distance. Negative gap is soft-contact penetration.",
            only_native_calls=["MjModel.from_binary_path", "MjData", "mj_kinematics", "mj_comPos", "mj_jacSite", "mj_jac"])

    def physical(self):
        a, lim = self.a, self.limits
        tau = a["tau_a"][::self.nsub]
        previous = np.vstack([self.initial["previous"], tau[:-1]])
        slew = abs(tau-previous)/self.tf
        torque_error = maximum(abs(a["tau_a"])-self.arm.torque_limit)
        hold_error = error(a["tau_a"], np.repeat(tau, self.nsub, axis=0))
        self.check("actual_torque_amplitude_slew_hold", torque_error <= TORQUE_TOL
                   and maximum(slew - np.array(lim.slew_Nm_s)) <= TORQUE_TOL/self.tf
                   and hold_error < 1e-12 and error(a["tau_a"], a["ctrl"]) < TORQUE_TOL,
                   max_torque_amplitude_excess_Nm=torque_error, max_slew_Nm_s=slew.max(axis=0),
                   slew_limits_Nm_s=lim.slew_Nm_s, max_substep_hold_error_Nm=hold_error)
        human_identity = error(a["p_H"], -np.einsum("ij,ij->i", a["human_force"], a["human_velocity"]))
        kin_identity = error(a["p_H"], -np.einsum("ij,ij->i", a["human_force"], self.point_v))
        actuator_identity = error(a["P_a"], np.einsum("ij,ij->i", a["tau_a"], a["qvel"]))
        self.check("native_power_sign_and_identity", max(human_identity, kin_identity, actuator_identity) < POWER_TOL,
                   outgoing_convention="p_H=-f_human_on_robot dot v_material", human_W=human_identity,
                   kinematic_human_W=kin_identity, actuator_W=actuator_identity)
        self.check("no_unexpected_native_contacts", not np.any(a["n_unexpected"]),
                   affected_native_rows=int(np.count_nonzero(a["n_unexpected"])))
        identities = [a[k] for k in ["task_verified_source_sha256", "task_verified_route_sha256"]]
        self.check("native_committed_execution_marks", np.all(a["task_verified_execution"])
                   and all(np.all(np.char.str_len(x) == 64) for x in identities),
                   unverified_native_rows=int(np.sum(~a["task_verified_execution"])),
                   note="Recorded execution provenance checked in addition to independently recomputed physical/account identities")
        endpoint = a["native_Fn_end_N"]
        self.check("native_force_quality_upper", max(maximum(self.fn), maximum(endpoint)) <= 15. + lim.geometry_tolerance,
                   Fn_peak_N=maximum(self.fn), Fn_end_peak_N=maximum(endpoint),
                   Fn_over15_s=float(np.sum(self.fn > 15.)*self.dt), Fn_end_over15_s=float(np.sum(endpoint > 15.)*self.dt),
                   native_upper_advisory=bool(self.cfg.get("native_force_upper_advisory")),
                   note="Readback quality gate checks actual force even though native verifier upper is advisory")
        self.check("native_force_advisory_metadata_consistent",
                   error(a["native_Fn_margin_N"], 15.-self.fn) < 1e-10
                   and error(a["native_Fn_end_margin_N"], 15.-endpoint) < 1e-10
                   and np.array_equal(a["native_interval_over_15"], (self.fn>15.) | (endpoint>15.)),
                   note="Actual force quality is computed from force channels, independently of these advisory labels")
        longest_loss = longest((self.modes == "Track") & (self.fn < 1.), self.dt)
        self.check("Track_contact_quality", longest_loss < .01 - 1e-10,
                   longest_Track_Fn_below1_s=longest_loss,
                   Track_Fn_below5_s=float(np.sum((self.modes == "Track") & (self.fn < 5.))*self.dt),
                   note="1N/10ms is advisor contact-loss quality, not an invented positive controller hard floor")
        self.tables["TRANSITIONS.csv"] = []
        for k, row in enumerate(self.ticks):
            phase = str(a["phase"][k*self.nsub])
            if k == 0 or row["mode"] != self.ticks[k-1]["mode"] or phase != str(a["phase"][(k-1)*self.nsub]):
                self.tables["TRANSITIONS.csv"].append(dict(fast_index=k, time_s=row["t_s"], mode=row["mode"],
                    controller_phase=phase, scheduled_phase=row.get("scheduled_phase"), policy_mode=row.get("policy_mode"),
                    guard=row.get("guard"), Fn_N=self.fn[k*self.nsub], H_mJ=1000*a["B_H_start"][k*self.nsub]))

    def objectives(self):
        errors, rows, command_errors, margin_errors = [], [], [], []
        snapshots, snapshot_verified = {}, 0
        for p in sorted((self.root / "actual_snapshots").glob("*.json")):
            rec = self.read(str(p.relative_to(self.root)))
            npz_key = str(p.with_suffix(".npz").relative_to(self.root))
            z = self.read(npz_key, kind="npz")
            snap = self.ds.FastSnapshot(z["plant"], float(z["energy"]), float(z["B_H"]),
                float(z.get("E_min", 1.)), float(z.get("E_cap", 1.+self.cfg["b_E_cap_J"])),
                float(z.get("H_cap", self.cfg["H_cap_J"])), z["previous"], self.cfg["controller_accounting"],
                self.cfg["gravity_reference_z"])
            valid = (self.ds.snapshot_signature(snap) == rec["snapshot_sha256"]
                     and self.hashes[npz_key] == rec["snapshot_file_sha256"])
            ni = self.index(rec["time_s"], endpoint=True)
            nq, nv = self.model.nq, self.model.nv
            native_q = self.a["q"][ni] if ni < self.n else self.a["q_end"][-1]
            native_previous = self.initial["previous"] if ni == 0 else self.a["tau_a"][ni-1]
            bank_E = self.a["E_c_start"][ni] if ni < self.n else self.a["E_c"][-1]-self.paid[-1]
            bank_H = self.a["B_H_start"][ni] if ni < self.n else self.a["B_H"][-1]+self.paid[-1]
            valid &= (abs(float(snap.state[0])-rec["time_s"]) < TIME_TOL
                      and error(snap.state[1:1+nq], native_q) < POSITION_TOL
                      and error(snap.previous, native_previous) < TORQUE_TOL
                      and abs(snap.E_c-bank_E) < ENERGY_TOL and abs(snap.B_H-bank_H) < ENERGY_TOL)
            if ni < self.n:
                valid &= error(snap.state[1+nq:1+nq+nv], self.a["qvel"][ni]) < POSITION_TOL
            if not valid:
                errors.append(dict(time_s=rec.get("time_s"), error="Archived actual snapshot hash/native-boundary mismatch"))
            snapshots[round((rec["time_s"]-self.start)/self.tf)] = (rec, snap)
        block_bindings = {round((b["start_s"]-self.start)/self.tf): b["source_snapshot_sha256"]
                          for b in self.blocks if b.get("source_snapshot_sha256")}
        raw_bindings = 0
        for k, row in enumerate(self.ticks):
            q, i = row.get("qp", {}), k*self.nsub
            if k in block_bindings:
                if self.a["task_verified_source_sha256"][i] != block_bindings[k]:
                    errors.append(dict(time_s=row["t_s"], error="Native block source identity differs from block record"))
                raw_bindings += 1
            nominal, requested = q.get("nominal_Nm"), q.get("torque_Nm")
            if nominal is not None and requested is not None:
                actual_delta = self.a["tau_a"][i] - np.asarray(nominal)
                if "delta_Nm" not in q:
                    errors.append(dict(time_s=row["t_s"], error="Missing represented QP delta"))
                command_errors.append(max(error(requested, self.a["tau_a"][i]),
                                          error(q.get("delta_Nm", actual_delta), actual_delta)))
                if q.get("affine_soft_A") is not None and q.get("slack") is not None:
                    sigma = np.asarray(q["slack"])
                    enabled = np.array(q["soft_model"].get("soft_enabled", [True, True]))
                    margins = np.asarray(q["soft_intercepts"]) + sigma - np.asarray(q["affine_soft_A"]) @ actual_delta
                    margin_errors.append(max(0., -float(margins[enabled].min(initial=0.)) - 1e-8))
                    diag = q.get("diagnostics", {})
                    if "slack_cost_budget" in diag:
                        norms, weights = np.asarray(diag.get("normalizers", [1., 1.])), np.asarray(diag.get("weights", [1., 1.]))
                        selected = sigma[enabled] if len(norms) == enabled.sum() else sigma
                        cost = float(weights @ (selected/norms))
                        if cost > diag["slack_cost_budget"] + 2e-9 or np.min(sigma) < -1e-9:
                            errors.append(dict(time_s=row["t_s"], error="Saved slack exceeds unchanged lexicographic budget"))
            obj = q.get("objective")
            fresh = row["mode"] in ("Track", "Recover") and row.get("qp_allowed", True) and not row.get("pending_command", False)
            expected_active = (self.field.enabled and self.field.weight > 0 and self.field.gain_m_s_N > 0
                               and self.fnorm[i] > self.field.deadband_N)
            if fresh and expected_active and obj is None:
                errors.append(dict(time_s=row["t_s"], error="Missing objective for active fresh field command"))
            if obj is None:
                continue
            try:
                # Independent acquisition of exact force/time/material-point contract from native records.
                observation = self.ff.ForceObservation(float(self.t[i]), self.cfg["human_body"],
                    tuple(self.cfg["human_local"]), tuple(self.a["human_force"][i]), "simulated_current_force")
                binding = obj["snapshot_sha256"]
                if k in block_bindings:
                    binding = block_bindings[k]
                if k in snapshots:
                    rec, snap = snapshots[k]
                    if abs(snap.E_c - self.a["E_c_start"][i]) < ENERGY_TOL and abs(snap.B_H-self.a["B_H_start"][i]) < ENERGY_TOL:
                        binding = rec["snapshot_sha256"]
                        snapshot_verified += 1
                if len(binding) != 64 or error(obj["nominal_Nm"], q["nominal_Nm"]) > 0.:
                    raise ValueError("Invalid snapshot identity or differing saved nominal")
                self.ff.validate_record(obj, self.field, observation, binding, self.a["tau_a"][i])
                if obj["field"]["active"]:
                    if fresh and q.get("status") == "solved_nominal":
                        raise ValueError("Active field improperly uses nominal shortcut")
                    delta = self.a["tau_a"][i] - np.asarray(obj["nominal_Nm"])
                    nominal_v = np.asarray(obj["vH0_plus"])
                    predicted_v = nominal_v + np.asarray(obj["GH"]) @ delta
                    target = np.asarray(obj["field"]["target_world_m_s"])
                    end_i = i + self.nsub
                    actual_error = (float(np.linalg.norm(self.a["human_velocity"][end_i]-target))*1000
                                    if end_i < self.n else None)
                    rows.append(dict(fast_index=k, time_s=row["t_s"], mode=row["mode"], fresh=fresh,
                        pending=bool(row.get("pending_command", False)), w_effective=obj["field"]["w_effective"],
                        force_N=self.fnorm[i], delta_peak_Nm=maximum(abs(delta)),
                        saved_nominal_endpoint_error_mm_s=float(np.linalg.norm(nominal_v-target))*1000,
                        saved_linear_predicted_endpoint_error_mm_s=float(np.linalg.norm(predicted_v-target))*1000,
                        actual_next_endpoint_error_mm_s=actual_error,
                        target_m_s=target, represented_delta_Nm=delta,
                        objective_snapshot_sha256=obj["snapshot_sha256"]))
            except (ValueError, KeyError, TypeError) as exc:
                errors.append(dict(time_s=row["t_s"], error=str(exc)))
        self.check("actual_commands_match_saved_QP", maximum(command_errors) < 1e-10,
                   commands_checked=len(command_errors), max_command_or_delta_error_Nm=maximum(command_errors))
        self.check("saved_QP_soft_lex_budget", not errors and maximum(margin_errors) < 1e-8,
                   max_soft_row_excess=maximum(margin_errors), errors=errors[:20])
        self.check("active_field_record_validation", not errors, active_records=len(rows), errors=errors[:20],
                   central_validator=str(Path(self.ff.__file__).resolve()),
                   exact_observation_provenance="simulated_current_force", block_head_bindings=raw_bindings,
                   actual_snapshot_bindings=snapshot_verified)
        self.limitations.append("Active objective config/time/force/body/local-point and represented-torque objective are centrally revalidated. Full integration-state hashes cannot be independently rebuilt at every tick from q/v logs; independently stored block-head/sparse actual snapshots are checked where available. Saved GH finite differences are not rerun.")
        self.limitations.append("Full hard affine matrices, dual multipliers and an IIS are not stored; active-row names are descriptive evidence, not an independently reconstructed active set or formal guarantee.")
        self.tables["FIELD_COMMANDS.csv"] = rows
        self.field_rows = rows

    def axis(self, ep):
        candidates = [ep.get("anchor_offset_direction_world"), ep.get("anchor_offset_world_m"),
                      np.asarray(ep.get("anchor_final", [0., 0., 0.]))-np.asarray(ep.get("anchor", [0., 0., 0.])),
                      ep.get("nominal_tangent_world")]
        for candidate in candidates:
            if candidate is not None and np.linalg.norm(candidate) > 1e-12:
                v = np.asarray(candidate, float)
                return v/np.linalg.norm(v)
        return np.array([1., 0., 0.])

    def stats(self, ids, axis):
        ids = np.asarray(ids, int)
        if not len(ids):
            return dict(samples=0, duration_s=0.)
        active = ids[self.fnorm[ids] > 1e-6]
        field = ids[self.fnorm[ids] > self.field.deadband_N]
        force_peak_i = int(ids[np.argmax(self.fnorm[ids])])
        fn_peak_i = int(ids[np.argmax(self.fn[ids])])
        fn_end_peak_i = int(ids[np.argmax(self.a["native_Fn_end_N"][ids])])
        displacement = np.sum(self.point[ids+1]-self.point[ids], axis=0)
        endpoint_displacement = self.point[ids[-1]+1]-self.point[ids[0]]
        target_error = np.linalg.norm(self.a["human_velocity"][active]-self.target[active], axis=1)
        return dict(samples=len(ids), duration_s=len(ids)*self.dt, start_s=self.t[ids[0]], end_s=self.a["t_end"][ids[-1]],
            force_peak_N=maximum(self.fnorm[ids]), force_active_s=len(active)*self.dt,
            force_peak_native_index=force_peak_i, force_peak_time_s=self.t[force_peak_i],
            above_deadband_s=len(field)*self.dt,
            signed_force_direction_travel_mm=float(self.parallel[active].sum()*self.dt*1000),
            fixed_axis_displacement_mm=float(displacement @ axis)*1000,
            fixed_axis_endpoint_displacement_mm=float(endpoint_displacement @ axis)*1000,
            endpoint_displacement_world_mm=displacement*1000,
            exact_first_to_last_endpoint_displacement_world_mm=endpoint_displacement*1000,
            diagnostic_target_RMS_mm_s=float(np.sqrt(np.mean(target_error**2))*1000) if len(active) else None,
            positive_force_direction_fraction=float(np.mean(self.parallel[active] > 0)) if len(active) else None,
            outgoing_signed_mJ=float(self.a["p_H"][ids].sum()*self.dt*1000),
            outgoing_positive_mJ=float(np.maximum(self.a["p_H"][ids], 0).sum()*self.dt*1000),
            incoming_mJ=float(-np.minimum(self.a["p_H"][ids], 0).sum()*self.dt*1000),
            H_spill_mJ=float(self.a["spill_H_J"][ids].sum()*1000),
            H_min_mJ=float(min(self.a["B_H"][ids].min(), self.a["B_H_start"][ids].min())*1000),
            E_available_min_J=float(min(self.a["b_E"][ids].min(), (self.a["E_c_start"][ids]-1.).min())),
            Fn_min_N=float(self.fn[ids].min()), Fn_max_N=maximum(self.fn[ids]),
            Fn_peak_native_index=fn_peak_i, Fn_peak_time_s=self.t[fn_peak_i],
            Fn_peak_mode=str(self.modes[fn_peak_i]), Fn_peak_controller_phase=str(self.a["phase"][fn_peak_i]),
            Fn_end_max_N=maximum(self.a["native_Fn_end_N"][ids]),
            Fn_end_peak_native_index=fn_end_peak_i, Fn_end_peak_time_s=self.a["t_end"][fn_end_peak_i],
            Fn_over15_s=float(np.sum(self.fn[ids]>15.)*self.dt),
            Fn_end_over15_s=float(np.sum(self.a["native_Fn_end_N"][ids]>15.)*self.dt),
            Fn_below5_s=float(np.sum(self.fn[ids]<5.)*self.dt), Fn_below1_s=float(np.sum(self.fn[ids]<1.)*self.dt),
            longest_Fn_below1_s=longest(self.fn[ids]<1., self.dt),
            phase_counts={str(k): int(v) for k, v in zip(*np.unique(self.a["phase"][ids], return_counts=True))},
            mode_counts={str(k): int(v) for k, v in zip(*np.unique(self.modes[ids], return_counts=True))},
            max_TCP_speed_m_s=maximum(np.linalg.norm(self.tcp_v[ids], axis=1)),
            max_material_point_speed_m_s=maximum(np.linalg.norm(self.a["human_velocity"][ids], axis=1)),
            max_joint_speed_rad_s=maximum(abs(self.a["qvel"][ids])),
            tool_plane_gap_min_m=float(np.nanmin(self.gap[ids])) if np.isfinite(self.gap[ids]).any() else None,
            tool_plane_gap_max_m=float(np.nanmax(self.gap[ids])) if np.isfinite(self.gap[ids]).any() else None,
            reference_phase_advance_rad=float(self.a["reference_phase_rad"][ids[-1]]-self.a["reference_phase_rad"][ids[0]]))

    def windows_and_admission(self):
        windows, pushes, receipts_ok = [], {}, True
        names = [e["name"] for e in self.inputs]
        for ep in self.inputs:
            start, end = ep["time_s"], ep["end_s"]
            axis = self.axis(ep)
            i = self.index(start)
            native_end = min(end, self.end)
            covered = self.end >= end-TIME_TOL
            actual_input_present = bool(np.any((self.t >= start-TIME_TOL)
                & (self.t < native_end-TIME_TOL) & (self.fnorm > 1e-6)))
            next_start = min([e["time_s"] for e in self.inputs if e["time_s"]>start+TIME_TOL] + [self.end])
            r = next((r for r in self.rounds if r["name"] == ep["name"]), {})
            ok = (r.get("actual_gate_pass") is True and r.get("actual_continuation_verified") is True
                  and abs(r.get("actual_B_H_J", 0.)-.008) < 1e-10
                  and abs(self.a["B_H_start"][i]-.008) < 1e-10 and self.modes[i] == "Track"
                  and r.get("no_contact_duration_s", 0.) >= self.cfg["no_contact_dwell_s"]-TIME_TOL
                  and abs(r.get("time_s", 0.)-start) < TIME_TOL
                  and not r.get("contact_active", True) and actual_input_present
                  and ep["body"] == self.cfg["human_body"] and error(ep["local"], self.cfg["human_local"]) == 0.)
            receipts_ok &= ok
            masks = {"interaction": (self.t>=start-TIME_TOL) & (self.t<native_end-TIME_TOL),
                     "post_release": (self.t>=end-TIME_TOL) & (self.t<next_start-TIME_TOL)}
            for mode in ["Track", "Brake", "Yield", "Recover"]:
                masks["interaction_"+mode] = masks["interaction"] & (self.modes==mode)
            result = dict(name=ep["name"], onset_s=start, requested_end_s=end, observed_end_s=native_end,
                          complete_interaction=covered, admission_verified=bool(ok),
                          actual_nonzero_force_present=actual_input_present, fixed_axis_world=axis)
            for label, mask in masks.items():
                st = self.stats(np.flatnonzero(mask), axis)
                result[label] = st
                windows.append(dict(push=ep["name"], window=label, **st))
            qrows = [q for q in self.field_rows if start-TIME_TOL<=q["time_s"]<end-TIME_TOL and q["fresh"]]
            meaningful = [q for q in qrows if q["mode"] == "Track" and q["delta_peak_Nm"]>self.cfg["intervention_epsilon_Nm"]]
            result["fresh_active_Track_QP_ticks"] = sum(q["mode"]=="Track" for q in qrows)
            result["meaningful_field_QP_ticks"] = len(meaningful)
            result["delta_peak_Nm"] = max([maximum(abs(self.a["tau_a"][j*self.nsub]
                - np.asarray(x["qp"]["nominal_Nm"]))) for j,x in enumerate(self.ticks)
                if start-TIME_TOL<=x["t_s"]<end-TIME_TOL and x.get("qp",{}).get("nominal_Nm") is not None] + [0.])
            result["predicted_endpoint_target_RMS_nominal_mm_s"] = float(np.sqrt(np.mean(
                [q["saved_nominal_endpoint_error_mm_s"]**2 for q in qrows]))) if qrows else None
            result["predicted_endpoint_target_RMS_executed_mm_s"] = float(np.sqrt(np.mean(
                [q["saved_linear_predicted_endpoint_error_mm_s"]**2 for q in qrows]))) if qrows else None
            pushes[ep["name"]] = result
        full = len(names)==3 and names==["weak", "medium", "strong"] and len(self.rounds)==3
        if full:
            full &= all(a["end_s"] < b["time_s"]-TIME_TOL for a,b in zip(self.inputs,self.inputs[1:]))
        self.check("three_admitted_pushes", self.available(full and receipts_ok
                   and all(p["complete_interaction"] for p in pushes.values())),
                   admitted_names=names, receipts_verified=bool(receipts_ok), complete_windows={k:p["complete_interaction"] for k,p in pushes.items()})
        active_windows = np.zeros(self.n, bool)
        for ep in self.inputs:
            active_windows |= (self.t>=ep["time_s"]-TIME_TOL) & (self.t<ep["end_s"]+TIME_TOL)
        self.check("only_declared_actual_inputs", not np.any((self.fnorm>1e-6) & ~active_windows),
                   force_outside_declared_rows=int(np.sum((self.fnorm>1e-6) & ~active_windows)))
        weak = pushes.get("weak")
        self.check("weak_negligible_correction", self.available(bool(weak and weak["complete_interaction"]
            and weak["delta_peak_Nm"] <= self.cfg["intervention_epsilon_Nm"]
            and set(weak["interaction"]["mode_counts"]) == {"Track"})),
            delta_peak_Nm=weak["delta_peak_Nm"] if weak else None,
            negligible_threshold_Nm=self.cfg["intervention_epsilon_Nm"])
        medium = pushes.get("medium")
        self.check("medium_meaningful_active_field", self.available(bool(medium and medium["complete_interaction"]
            and medium["meaningful_field_QP_ticks"]>=100
            and set(medium["interaction"]["mode_counts"]) == {"Track"})),
            minimum_meaningful_ticks=100, actual_ticks=medium["meaningful_field_QP_ticks"] if medium else 0)
        settling = False
        settling_detail = dict(required_post_release_s=.3)
        if medium:
            release = medium["requested_end_s"]
            stop = release+.3
            ids = np.flatnonzero((self.t >= release-TIME_TOL) & (self.t < stop-TIME_TOL))
            settling = (medium["complete_interaction"] and medium["admission_verified"]
                        and self.end >= stop-TIME_TOL and len(ids)*self.dt >= .3-TIME_TOL
                        and np.all(self.modes[ids] == "Track") and np.all(self.fnorm[ids] <= 1e-6))
            settling_detail.update(release_s=release, required_coverage_end_s=stop,
                observed_end_s=self.end, observed_post_release_s=len(ids)*self.dt,
                all_post_release_Track=bool(np.all(self.modes[ids] == "Track")),
                post_release_force_peak_N=maximum(self.fnorm[ids]))
        self.check("medium_release_plus_0p3_s", self.available(settling), **settling_detail)
        self.pushes = pushes
        windows.append(dict(push="ALL", window="all_actual_native", **self.stats(np.arange(self.n), np.array([1.,0.,0.]))))
        first = min([e["time_s"] for e in self.inputs] + [self.end])
        windows.append(dict(push="BASELINE", window="before_first_input",
            **self.stats(np.flatnonzero(self.t<first-TIME_TOL), np.array([1.,0.,0.]))))
        for mode in np.unique(self.modes):
            windows.append(dict(push="ALL", window="mode_"+str(mode),
                **self.stats(np.flatnonzero(self.modes==mode), np.array([1.,0.,0.]))))
        self.tables["WINDOWS.csv"] = windows
        self.tables["PUSHES.csv"] = [dict(name=k, onset_s=v["onset_s"], requested_end_s=v["requested_end_s"],
            complete=v["complete_interaction"], admission=v["admission_verified"],
            fresh_active_Track_QP_ticks=v["fresh_active_Track_QP_ticks"], meaningful_ticks=v["meaningful_field_QP_ticks"],
            delta_peak_Nm=v["delta_peak_Nm"], **v["interaction"]) for k,v in pushes.items()]
        self.metrics["pushes"] = pushes

    def restoration_contributions(self, start, stop):
        """Exact bank flow between native source boundaries, after their transactions.

        A payment at start is already in its source bank; a payment at stop
        belongs in this interval. Raw c_T already contains real credit releases.
        """
        if not (0 <= start < self.n and start <= stop <= self.n):
            raise ValueError("Restoration interval is outside actual native boundaries")
        a,dt=self.a,self.dt
        ids=slice(start,stop)
        e0,h0=float(a["E_c_start"][start]),float(a["B_H_start"][start])
        e1=float(a["E_c_start"][stop]) if stop<self.n else float(a["E_c"][-1]-self.paid[-1])
        h1=float(a["B_H_start"][stop]) if stop<self.n else float(a["B_H"][-1]+self.paid[-1])
        paid=float(self.paid[start+1:stop+1].sum())
        human_signed=float(a["p_H"][ids].sum()*dt)
        human_out=float(np.maximum(a["p_H"][ids],0).sum()*dt)
        human_in=float(-np.minimum(a["p_H"][ids],0).sum()*dt)
        robot_signed=float(a["P_a"][ids].sum()*dt)
        robot_out=float(np.maximum(a["P_a"][ids],0).sum()*dt)
        robot_in=float(-np.minimum(a["P_a"][ids],0).sum()*dt)
        spill_h,spill_e=float(a["spill_H_J"][ids].sum()),float(a["spill_E_J"][ids].sum())
        credit=float(a["c_T"][ids].sum()*dt)
        other_credit=float(a["c_R"][ids].sum()*dt)
        gravity=float(a["delta_U_g_J"][ids].sum())
        dh=-human_signed-spill_h+paid
        de=-robot_signed+gravity+credit+other_credit-spill_e-paid
        h_error,e_error=h1-h0-dh,e1-e0-de
        closed=(abs(h_error)<ENERGY_TOL and abs(e_error)<ENERGY_TOL
                and np.all(a["spill_H_J"][ids]>=-self.limits.energy_tolerance_J)
                and np.all(a["spill_E_J"][ids]>=-self.limits.energy_tolerance_J)
                and np.all(self.paid[start+1:stop+1]>=0))
        return dict(start_native_index=start,end_native_boundary=stop,start_s=float(self.t[start]),
            end_s=float(self.t[stop]) if stop<self.n else self.end,
            initial_E_c_J=e0,final_E_c_J=e1,initial_H_J=h0,final_H_J=h1,
            human_signed_outgoing_work_J=human_signed,human_positive_outgoing_work_J=human_out,
            human_incoming_work_J=human_in,robot_signed_outgoing_work_J=robot_signed,
            robot_positive_outgoing_work_J=robot_out,robot_incoming_work_J=robot_in,
            paid_E_to_H_J=paid,H_spill_J=spill_h,E_spill_J=spill_e,
            raw_task_credit_J=credit,other_credit_J=other_credit,gravity_settlement_J=gravity,
            expected_delta_H_J=dh,expected_delta_E_J=de,actual_delta_H_J=h1-h0,actual_delta_E_J=e1-e0,
            H_closure_error_J=h_error,E_closure_error_J=e_error,
            no_unexplained_deposit=bool(closed),
            payment_boundary_convention="Exclude start (already in source banks); include end",
            task_credit_convention="Raw c_T includes releases; receipts are not added again")

    def guard_and_recovery(self):
        a, S = self.a, self.nsub
        balance_error, threshold_error = 0., 0.
        packets={e["order"]:e for e in self.events if e.get("kind")=="reserve_received"}
        packet_ok=True
        for k, row in enumerate(self.ticks):
            packet_ok &= (np.isfinite(row["actual_balances_J"]).all()
                          and np.isfinite(row["raw_theta_J"]).all()
                          and np.isfinite(row["reserves_J"]).all() and min(row["reserves_J"])>=0.)
            balance_error = max(balance_error, error(row["actual_balances_J"], [a["E_c_start"][k*S]-1., a["B_H_start"][k*S]]))
            threshold_error = max(threshold_error, error(row["raw_theta_J"],
                np.asarray(row["reserves_J"])+[self.cfg["eta_E_J"], self.cfg["eta_H_J"]]))
            packet=packets.get(row.get("reserve_order"))
            packet_ok &= bool(packet and packet["available_at"]<=row["t_s"]+TIME_TOL
                and row["t_s"]-packet["sampled_at"]<=.05+TIME_TOL
                and abs(row.get("reserve_age_s",-1)-(row["t_s"]-packet["sampled_at"]))<TIME_TOL
                and error(row["raw_theta_J"],packet["theta_sw_J"])<ENERGY_TOL)
        self.check("raw_guard_packets_and_native_start_banks", max(balance_error, threshold_error)<ENERGY_TOL and packet_ok,
                   actual_bank_error_J=balance_error, raw_R_plus_eta_error_J=threshold_error,
                   atomic_delivered_packet_identity_age_verified=packet_ok,
                   H_source="B_H_start at fast source, not post-step B_H")
        departures = np.flatnonzero(self.modes_fast != "Track")
        raw_guards = [k for k,r in enumerate(self.ticks) if r.get("guard")]
        self.guard_k = None
        strong = self.pushes.get("strong")
        if len(departures):
            k = int(departures[0]);row=self.ticks[k];i=k*S
            egap=a["E_c_start"][i]-1.-row["raw_theta_J"][0]
            hgap=a["B_H_start"][i]-row["raw_theta_J"][1]
            event = any(e.get("kind")=="human_guard_brake" and abs(e.get("time",-1)-row["t_s"])<TIME_TOL for e in self.events)
            si=self.index(strong["onset_s"]) if strong else i
            outgoing_before=float(np.maximum(a["p_H"][si:i],0).sum()*self.dt)
            depletion=float(a["B_H_start"][si]-a["B_H_start"][i])
            last_track_positive=(k>0 and self.ticks[k-1]["mode"]=="Track"
                                 and a["B_H_start"][(k-1)*S]>self.ticks[k-1]["raw_theta_J"][1])
            good = (row["mode"]=="Brake" and row.get("guard")=="human" and event
                    and raw_guards and raw_guards[0]==k and egap>0 and hgap<=1e-12
                    and last_track_positive and outgoing_before>1e-6 and depletion>1e-6
                    and a["B_H_start"][i]>0 and not row.get("terminal_latched")
                    and strong and strong["onset_s"]<=row["t_s"]<=strong["requested_end_s"])
            self.check("first_actual_guard_human", bool(good), first_departure=row["t_s"], mode=row["mode"],
                       cause=row.get("guard"), H_J=a["B_H_start"][i], raw_H_J=row["raw_theta_J"][1],
                       H_gap_J=hgap, E_gap_J=egap, corroborated_event=event,
                       last_Track_H_above_its_raw_threshold=last_track_positive,
                       outgoing_positive_before_guard_J=outgoing_before,actual_H_depletion_J=depletion)
            if good:
                self.guard_k = k
        else:
            self.check("first_actual_guard_human", False if self.closed else None, reason="No actual Track departure yet")
        neighbors = []
        if len(departures):
            center = int(departures[0])
            for k in range(max(0,center-10), min(self.k,center+11)):
                r=self.ticks[k];q=r.get("qp",{});i=k*S;p=a["p_H"][i];h=a["B_H_start"][i]-r["theta_qp_J"][1]
                dp=(a["p_H"][i+S]-p)/self.tf if i+S<self.n else None
                model_lhs=None
                if q.get("affine_soft_A") is not None:
                    delta=a["tau_a"][i]-np.asarray(q["nominal_Nm"])
                    model_lhs=float(q["soft_model"]["value"][0]+np.asarray(q["affine_soft_A"])[0]@delta)
                neighbors.append(dict(fast_index=k,time_s=r["t_s"],mode=r["mode"],guard=r.get("guard"),
                    scheduled_phase=r.get("scheduled_phase"),policy_mode=r.get("policy_mode"),
                    H_mJ=a["B_H_start"][i]*1000,raw_H_mJ=r["raw_theta_J"][1]*1000,
                    R_H_mJ=r["reserves_J"][1]*1000,theta_QP_mJ=r["theta_qp_J"][1]*1000,
                    raw_H_gap_mJ=(a["B_H_start"][i]-r["raw_theta_J"][1])*1000,
                    E_gap_J=a["E_c_start"][i]-1.-r["raw_theta_J"][0],pH_mW=p*1000,psi_mW=(4*h-p)*1000,
                    dp_native_forward_1ms_W_s=dp,dp_saved_affine_W_s=model_lhs-8*p if model_lhs is not None else None,
                    L1=q.get("diagnostics",{}).get("level1_optimum"),slack=q.get("slack"),
                    active_affine_rows=q.get("active_rows"),Fn_N=self.fn[i],gap_m=self.gap[i],
                    reserve_order=r.get("reserve_order"),reserve_age_s=r.get("reserve_age_s"),
                    joint_speed_max_rad_s=maximum(abs(a["qvel"][i])),TCP_speed_m_s=float(np.linalg.norm(self.tcp_v[i]))))
        self.tables["GUARD_NEIGHBORS.csv"] = neighbors
        self.metrics["guard_neighbors"] = neighbors
        if self.guard_k is None:
            self.check("executed_Brake_stopped_Yield", False if self.closed else None, reason="No qualifying actual human Brake")
            self.check("actual_backup_debit_within_delivered_reserves", False if self.closed else None,
                       reason="No qualifying actual human Brake")
            self.check("legitimate_restoration_and_recovery", False if self.closed else None)
            self.check("continued_post_recovery_wiping", False if self.closed else None)
            return
        k=self.guard_k;gtime=self.ticks[k]["t_s"]
        brake=[j for j in range(k,self.k) if self.ticks[j].get("scheduled_phase")=="Brake"]
        yields=[j for j in range(k,self.k) if self.ticks[j]["mode"]=="Yield"]
        recover=[j for j in range(k,self.k) if self.ticks[j]["mode"]=="Recover"]
        handoff=next((j for j in range(k+1,self.k) if self.modes_fast[j]=="Track" and self.modes_fast[j-1]=="Recover"),None)
        no_new_qp=all(not (r.get("qp_allowed") or (r.get("qp_status") not in (None,"not_run","fixed_yield")
                      and not r.get("pending_command",False) and r.get("policy_mode")!="pending"))
                      for r in self.ticks[k:] if r["mode"] in ("Brake","Yield"))
        brake_good=False;detail=dict(no_fresh_QP_in_Brake_Yield=no_new_qp)
        if brake and yields:
            b,y=brake[0],yields[0];yi=y*S
            yield_ids=np.flatnonzero(self.modes=="Yield")
            delays=sum(self.ticks[j].get("scheduled_phase")=="Delay" for j in range(k,b))
            pending=sum(self.ticks[j].get("policy_mode")=="pending" for j in range(k,b))
            brake_good=(k<=b<y and delays==1 and b-k==delays+pending and no_new_qp
                         and maximum(abs(a["qvel"][yi]))<=.03+1e-7
                         and maximum(a["p_H"][yield_ids])<=1e-7
                         and all(self.ticks[j].get("policy_mode")=="fixed_yield" for j in yields)
                         and not any(r.get("terminal_latched") for r in self.ticks[k:]))
            detail.update(first_supervisory_Brake_s=gtime,first_physical_scheduled_Brake_s=self.ticks[b]["t_s"],
                first_Yield_s=self.ticks[y]["t_s"],delay_ms=delays,pending_ms=pending,
                stopped_Yield_entry_joint_speed_rad_s=maximum(abs(a["qvel"][yi])),
                Yield_max_outgoing_power_W=maximum(a["p_H"][yield_ids]),
                Yield_deflection_from_entry_mm=maximum(np.linalg.norm(self.point[yield_ids]-self.point[yi],axis=1))*1000)
            prefix=np.arange(k*S,yi)
            detail["actual_max_H_backup_debit_mJ"]=max(0.,float(a["B_H_start"][k*S]-a["B_H"][prefix].min()))*1000
            detail["actual_max_E_backup_debit_J"]=max(0.,float(a["E_c_start"][k*S]-a["E_c"][prefix].min()))
            detail["delivered_R_H_mJ"]=self.ticks[k]["reserves_J"][1]*1000
            detail["delivered_R_E_J"]=self.ticks[k]["reserves_J"][0]
        self.check("executed_Brake_stopped_Yield", self.available(brake_good), **detail)
        reserve_covered = (brake_good
            and detail["actual_max_H_backup_debit_mJ"] <= detail["delivered_R_H_mJ"]+1000*ENERGY_TOL
            and detail["actual_max_E_backup_debit_J"] <= detail["delivered_R_E_J"]+ENERGY_TOL)
        self.check("actual_backup_debit_within_delivered_reserves", self.available(reserve_covered),
                   **{key: value for key, value in detail.items() if "debit" in key or "delivered_R" in key},
                   tolerance_J=ENERGY_TOL, scope="Measured maximum bank excursion from guard through entry to Yield")
        interval_end=(recover[0]*S if recover else self.n)
        ids=np.arange(k*S,interval_end)
        self.metrics["guard_to_recovery_work"] = self.stats(ids,np.array([1.,0.,0.]))
        si=self.index(strong["onset_s"])
        self.metrics["strong_outgoing_work_before_guard_mJ"]=float(a["p_H"][si:k*S].sum()*self.dt*1000)
        self.metrics["strong_actual_before_guard"]=dict(self.stats(np.arange(si,k*S),
            np.asarray(strong["fixed_axis_world"])),paid_E_to_H_J=float(self.paid[si:k*S+1].sum()))
        contributions=self.restoration_contributions(k*S,interval_end)
        paid_after=contributions["paid_E_to_H_J"]
        self.metrics["guard_to_recovery_bank_flows"]=contributions
        restoration=False
        flow_checks=["ledger_step_jump_and_global_closure","paid_receipts_and_contact_admission",
                     "actual_task_credit_receipts","native_account_floors_and_caps","native_power_sign_and_identity",
                     "native_committed_execution_marks"]
        verified_flows=all(self.checks.get(name) is True for name in flow_checks)
        human_in=contributions["human_incoming_work_J"]
        mechanism=("mixed" if human_in>ENERGY_TOL and paid_after>ENERGY_TOL else
                   "natural_incoming_work" if human_in>ENERGY_TOL else
                   "paid_E_to_H" if paid_after>ENERGY_TOL else "none")
        if recover:
            rr=recover[0]*S;t=self.ticks[recover[0]]["t_s"]
            last_release=max(e["end_s"] for e in self.inputs)
            restoration=(t-last_release>=self.cfg["no_contact_dwell_s"]-TIME_TOL
                         and abs(a["B_H_start"][rr]-self.cfg["H_cap_J"])<ENERGY_TOL
                         and human_in+paid_after>ENERGY_TOL
                         and contributions["actual_delta_H_J"]>ENERGY_TOL
                         and contributions["no_unexplained_deposit"] and verified_flows
                         and any(e.get("kind")=="verified_recover_started" and abs(e.get("time",-1)-t)<TIME_TOL for e in self.events))
        self.check("legitimate_restoration_and_recovery", self.available(restoration), paid_after_guard_J=paid_after,
                   mechanism=mechanism,requires_reconciled_actual_work_or_genuine_paid_transfer=True,
                   required_flow_checks=flow_checks,all_required_flow_checks_pass=verified_flows,
                   contributions=contributions,
                   Recover_time_s=self.ticks[recover[0]]["t_s"] if recover else None)
        post=False;postdetail={}
        if handoff is not None:
            start=handoff*S;stop=min(self.n,start+round(self.post_track_s/self.dt));ids=np.arange(start,stop)
            post=(len(ids)*self.dt>=self.post_track_s-1e-9 and np.all(self.modes[ids]=="Track")
                  and np.min(self.fn[ids])>=5. and maximum(self.fn[ids])<=15.+1e-7
                  and self.a["reference_phase_rad"][ids[-1]]-self.a["reference_phase_rad"][ids[0]]>.01
                  and float(np.linalg.norm(np.diff(self.tcp[np.r_[ids,ids[-1]+1]],axis=0),axis=1).sum())>.001
                  and any(e.get("kind")=="verified_recover_handoff_track" and abs(e.get("time",-1)-self.ticks[handoff]["t_s"])<TIME_TOL for e in self.events))
            postdetail=self.stats(ids,np.array([1.,0.,0.]))
        self.check("continued_post_recovery_wiping", self.available(post), minimum_observation_s=self.post_track_s,
                   measured_handoff_s=self.ticks[handoff]["t_s"] if handoff is not None else None, **postdetail)
        self.metrics["Brake_Yield_chronology"] = detail

    def matched_protocol(self, other, declared_off_maximum_s=None):
        """Compare declared configs; the sole optional observation exception is OFF maximum_s."""
        a,b=copy.deepcopy(self.cfg),copy.deepcopy(other.cfg)
        a["force_field"].pop("enabled",None);b["force_field"].pop("enabled",None)
        for c in [a,b]:c.pop("component_anchor_path",None)
        observation=dict(declared_OFF_maximum_s=declared_off_maximum_s,
            ON_maximum_s=a.get("maximum_s"), OFF_maximum_s=b.get("maximum_s"), exception_used=False)
        bound_ok=True
        if declared_off_maximum_s is not None:
            path=self.source/"kuka_table_sim/stage9_study.py"
            module=ast.parse(path.read_text())
            fn=next(n for n in module.body if isinstance(n,ast.FunctionDef) and n.name=="run")
            uses=[n for n in ast.walk(fn) if isinstance(n,ast.Attribute) and n.attr=="maximum_s"
                  and isinstance(n.value,ast.Name) and n.value.id=="config"]
            expected=ast.dump(ast.parse("float(sim.data.time)-t0 < config.maximum_s",mode="eval").body)
            exit_only=(len(uses)==1 and any(isinstance(n,ast.While) and ast.dump(n.test)==expected
                                          for n in ast.walk(fn)))
            bound_ok=(math.isfinite(declared_off_maximum_s) and declared_off_maximum_s>0
                and b.get("maximum_s")==declared_off_maximum_s
                and other.recipe.get("maximum_s",15.)==declared_off_maximum_s
                and self.recipe.get("maximum_s",15.)==a.get("maximum_s") and exit_only)
            observation.update(exception_used=a.get("maximum_s")!=b.get("maximum_s"),
                source_exit_only=exit_only, source_path=str(path), source_sha256=sha(path.read_bytes()),
                source_use_lines=[n.lineno for n in uses], declaration_matches_recipe_and_config=bound_ok)
            a.pop("maximum_s",None);b.pop("maximum_s",None)
        protocol=(bound_ok and a==b and self.field.enabled and not other.field.enabled
                  and self.hashes[self.model_key]==other.hashes[other.model_key]
                  and self.recipe.get("pushes")==other.recipe.get("pushes")
                  and self.invocation.get("source",{}).get("source_sha256")==other.invocation.get("source",{}).get("source_sha256"))
        observation.update(other_config_identical=a==b,
                           same_episode_names=self.cfg.get("episode_names")==other.cfg.get("episode_names"),
                           identical_declared_pushes=self.recipe.get("pushes")==other.recipe.get("pushes"))
        return bool(protocol),observation

    def comparison(self, other, declared_off_maximum_s=None):
        self.matched_off_maximum_s=declared_off_maximum_s
        if other is None:
            self.check("medium_matched_OFF_gain", None, reason="Supply --matched-off-root for independent medium gain acceptance")
            return
        protocol,observation=self.matched_protocol(other,declared_off_maximum_s)
        self.check("matched_OFF_protocol", protocol, observation_bound=observation,
                   note="Same config/episode_names/model/source/push recipe except enable/path and one explicitly declared OFF maximum_s")
        baseline_checks=["native_physical_ledger", "continuous_actual_run", "no_recorded_execution_failure",
                         "closed_run_records_available", "medium_release_plus_0p3_s"]
        if declared_off_maximum_s is None:
            baseline_checks.append("three_admitted_pushes")
        else:
            admitted=[p for name,p in other.pushes.items() if name in ("weak","medium")]
            self.check("matched_OFF_weak_medium_admitted", len(admitted)==2
                and all(p["admission_verified"] and p["complete_interaction"] for p in admitted),
                actual_input_names=[p["name"] for p in other.inputs],
                scope="Bounded OFF comparison only; ON still requires all three actual admitted pushes")
        baseline=all(other.checks.get(k) is True for k in baseline_checks)
        if declared_off_maximum_s is not None:
            baseline &= self.checks["matched_OFF_weak_medium_admitted"] is True
        self.check("matched_OFF_actual_baseline", other.available(baseline),
            run_root=str(other.root), required_checks=baseline_checks, observation_bound=observation,
            note="OFF must be closed, fresh and physically sound over every saved row, with medium release+0.3s covered")
        rows=[];comparison={}
        for name in ["weak","medium","strong"]:
            if name not in self.pushes or name not in other.pushes:continue
            on,off=self.pushes[name],other.pushes[name]
            duration=min(on["requested_end_s"]-on["onset_s"],off["requested_end_s"]-off["onset_s"],
                         self.end-on["onset_s"],other.end-off["onset_s"])
            n=max(0,int(round(duration/self.dt)))
            if not n:continue
            oi=self.index(on["onset_s"])+np.arange(n);fi=other.index(off["onset_s"])+np.arange(n)
            common=(self.modes[oi]=="Track") & (other.modes[fi]=="Track")
            bad=np.flatnonzero(~common)
            if len(bad):common[bad[0]:]=False
            onactive=self.fnorm[oi]>1e-6;offactive=other.fnorm[fi]>1e-6
            axis=np.asarray(on["fixed_axis_world"])
            masks={"all_common_Track":common,"both_force_active_intersection":common&onactive&offactive}
            result=dict(alignment="each arm's own actual onset on identical native relative-time grid; initial common Track prefix",
                        common_Track_s=float(common.sum()*self.dt),fixed_axis_world=axis,
                        fixed_axis_scope="ON declared exogenous axis used for both arms; neither arm's instantaneous force direction",
                        OFF_own_declared_axis_world=off["fixed_axis_world"],arms={})
            for arm,run,ids,own in [("ON",self,oi,onactive),("OFF",other,fi,offactive)]:
                result["arms"][arm]={}
                for label,mask in dict(masks,own_force_active_Track=common&own).items():
                    st=run.stats(ids[mask],axis);result["arms"][arm][label]=st
                    rows.append(dict(push=name,arm=arm,mask=label,**st))
            comparison[name]=result
        medium=comparison.get("medium");good=False
        if medium:
            on=medium["arms"]["ON"]["both_force_active_intersection"]
            off=medium["arms"]["OFF"]["both_force_active_intersection"]
            gain=on.get("signed_force_direction_travel_mm",0)-off.get("signed_force_direction_travel_mm",0)
            rms=[on.get("diagnostic_target_RMS_mm_s"),off.get("diagnostic_target_RMS_mm_s")]
            full=self.pushes["medium"]["complete_interaction"] and other.pushes["medium"]["complete_interaction"]
            desired=self.pushes["medium"]["requested_end_s"]-self.pushes["medium"]["onset_s"]
            good=(protocol and full and medium["common_Track_s"]>=desired-TIME_TOL
                  and self.checks["medium_release_plus_0p3_s"] is True
                  and other.checks["medium_release_plus_0p3_s"] is True
                  and gain>=.1 and None not in rms and rms[0]<rms[1])
            medium["acceptance"]=dict(signed_travel_gain_mm=gain,minimum_gain_mm=.1,
                target_RMS_improved=None not in rms and rms[0]<rms[1],whole_medium_common_Track=medium["common_Track_s"]>=desired-TIME_TOL,
                ON_medium_release_plus_0p3_s=self.checks["medium_release_plus_0p3_s"],
                OFF_medium_release_plus_0p3_s=other.checks["medium_release_plus_0p3_s"])
        self.check("medium_matched_OFF_gain", self.available(good),
                   evidence=medium.get("acceptance") if medium else None)
        self.metrics["matched_comparison"]=comparison
        self.metrics["matched_OFF"]=dict(run_root=str(other.root),hashes=other.hashes,
            checks=other.checks,check_details=other.details,
            note="OFF is a matched behavioral baseline; it is not required to have an ON human guard, but its failures remain reported")
        self.tables["COMMON_TRACK.csv"]=rows

    def core(self):
        self.provenance();self.timing();self.ledger();self.kinematics();self.physical();self.declared_hand_force();self.objectives()
        self.windows_and_admission();self.guard_and_recovery()
        physical_names=["native_tick_alignment","physical_channels_finite","full_native_material_point_FK",
            "native_joint_workspace_speed_limits","actual_torque_amplitude_slew_hold","native_power_sign_and_identity",
            "no_unexpected_native_contacts","native_force_quality_upper","Track_contact_quality",
            "native_committed_execution_marks",
            "declared_hand_force_reconstruction",
            "native_force_advisory_metadata_consistent",
            "ledger_step_jump_and_global_closure","paid_receipts_and_contact_admission","actual_task_credit_receipts",
            "native_account_floors_and_caps"]
        self.check("native_physical_ledger", all(self.checks[k] is True for k in physical_names), component_checks=physical_names)
        self.check("continuous_actual_run", all(self.checks[k] is True for k in
            ["native_tick_alignment","q_continuity","initial_native_state","original_admission_preserved",
             "fresh_original_run","archived_host_runner_hashes","generated_engine_native_body_unchanged",
             "ledger_step_jump_and_global_closure","reference_continuity"]),
             observed_native_rows=self.n,native_start_s=self.start,native_end_s=self.end)
        return self

    def stable(self):
        changed=[k for k,p in self.files.items() if not p.exists() or sha(p.read_bytes())!=self.hashes[k]]
        self.check("input_files_unchanged_during_readback", not changed, changed=changed)
        return changed

    def result(self):
        failed=[k for k,v in self.checks.items() if v is False]
        pending=[k for k,v in self.checks.items() if v is None]
        status="FAIL" if failed or self.explicit_failure else "PENDING" if pending else "PASS"
        if not self.closed and not self.explicit_failure:
            status="PENDING" if not failed else "FAIL"
        self.limitations.append("Kinematic/native readback is finite evidence, not a robust passivity or uniform backup theorem. Native-upper advisory is not proof of actual Fn<=15N; this audit separately checks that quality bound.")
        return dict(status=status,run_root=str(self.root),checks=self.checks,check_details=self.details,
            failed_checks=failed,pending_checks=pending,hashes=self.hashes,metrics=self.metrics,
            native_rows=self.n,fast_ticks=self.k,native_start_s=self.start,native_end_s=self.end,
            acceptance_policy=dict(expected_weight=self.expected_weight,expected_gain_m_s_N=self.expected_gain_m_s_N,
                declared_matched_OFF_maximum_s=self.matched_off_maximum_s,
                medium_post_release_min_s=.3,medium_meaningful_min_ticks=100,
                medium_signed_travel_gain_min_mm=.1,post_recovery_observation_min_s=self.post_track_s,
                Track_contact_loss_N=1.,Track_contact_loss_duration_s=.01,native_upper_quality_N=15.),
            limitations=self.limitations,scope="Existing actual native rows; FK/Jacobians only; no dynamics, replay, integration or movie QA",
            checker_sha256=sha(Path(__file__).read_bytes()))


def main(argv=None):
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--run-root",type=Path,required=True)
    parser.add_argument("--matched-off-root",type=Path)
    parser.add_argument("--out",type=Path,required=True)
    parser.add_argument("--execution-root",type=Path,default=STUDY/"execution")
    parser.add_argument("--expected-weight",type=float,default=10.)
    parser.add_argument("--expected-gain-m-s-N",dest="expected_gain_m_s_N",type=float,default=.01,
                        help="Exact declared gain for ON/OFF configs and all centrally validated active records (default: .01)")
    parser.add_argument("--matched-off-maximum-s",type=float,
                        help="Explicit OFF maximum_s observation bound; no other config/episode change is permitted")
    parser.add_argument("--post-track-min-s",type=float,default=MIN_POST_TRACK_S,
                        help="Actual recovered-Track observation, at least 1s; may only increase this requirement")
    args=parser.parse_args(argv)
    if Path.cwd().resolve()!=ROOT or subprocess.check_output(["git","branch","--show-current"],text=True).strip()!="track/compliance":
        parser.error("Run from the authorized C worktree on track/compliance")
    out=confined(args.out);run=confined(args.run_root)
    if out.is_relative_to(run) or out.is_relative_to(confined(args.execution_root)):
        parser.error("--out must be a new directory outside source/run artifacts")
    if args.matched_off_root and out.is_relative_to(confined(args.matched_off_root)):
        parser.error("--out must also be outside the matched OFF artifacts")
    if out.is_relative_to(STUDY.parent/"three_pushes_A09ce00a"):
        parser.error("The old C reference directory must remain unchanged")
    if (not math.isfinite(args.expected_weight) or args.expected_weight<=0
        or not math.isfinite(args.expected_gain_m_s_N) or args.expected_gain_m_s_N<=0
        or not math.isfinite(args.post_track_min_s) or args.post_track_min_s<MIN_POST_TRACK_S):
        parser.error("Positive declared weight/gain and >=1s post-Track observation required")
    if args.matched_off_maximum_s is not None and (not args.matched_off_root
        or not math.isfinite(args.matched_off_maximum_s) or args.matched_off_maximum_s<=0):
        parser.error("--matched-off-maximum-s requires --matched-off-root and a positive finite bound")
    out.mkdir(parents=True,exist_ok=False)
    audit=Audit(run,args.execution_root,args.expected_weight,args.post_track_min_s,args.expected_gain_m_s_N)
    try:
        audit.load().core()
        other=Audit(args.matched_off_root,args.execution_root,args.expected_weight,args.post_track_min_s,args.expected_gain_m_s_N).load().core() if args.matched_off_root else None
        audit.comparison(other,args.matched_off_maximum_s)
        if other:
            audit.check("matched_OFF_files_unchanged", not other.stable())
        audit.stable()
        result=audit.result()
        for name,rows in audit.tables.items():write_csv(out/name,rows)
    except Exception as exc:
        result=dict(status="FAIL" if audit.explicit_failure else "PENDING",run_root=str(run),checks={"three_admitted_pushes":False,
            "first_actual_guard_human":False,"continuous_actual_run":False,"native_physical_ledger":False},
            hashes=audit.hashes,error=f"{type(exc).__name__}: {exc}",
            scope="Incomplete/inconsistent or unsupported input; never renderer-eligible",
            checker_sha256=sha(Path(__file__).read_bytes()))
    write_json(out/"audit.json",result)
    write_json(out/"MANIFEST.json",dict(run_root=str(run),status=result["status"],
        files={p.name:sha(p.read_bytes()) for p in sorted(out.iterdir()) if p.is_file()}))
    print(json.dumps(dict(status=result["status"],audit=str(out/"audit.json"),
        failed_checks=result.get("failed_checks"),pending_checks=result.get("pending_checks"),error=result.get("error"))))
    return {"PASS":0,"FAIL":1,"PENDING":2}[result["status"]]


if __name__=="__main__":
    raise SystemExit(main())
