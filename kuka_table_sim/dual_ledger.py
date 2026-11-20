"""Stage-1 physical power measurement and Ec/BH bookkeeping, without a filter.

The native soft-contact meter supplies physical *work*, not a certified task
storage/dissipation split. Task credit is therefore zero. No model residual is
settled in BH. All powers use the same pre-integration velocity and physical
acceleration-stage channels; the observer never refreshes plant dynamics.
"""
from dataclasses import dataclass
import hashlib
import math

import mujoco
import numpy as np

from .holding import full_mass_matrix
from .oracle_physics import HumanPort, TaskMeter, integration_state
from .selective_ports import TaskModel


@dataclass(frozen=True)
class LedgerConfig:
    E_c0: float = 50.0
    E_min: float = 1.0
    B_H0: float = 0.05
    E_cap: float | None = None
    H_cap: float | None = 0.1
    controller_accounting: str = 'actuator_work'
    gravity_reference_z: float = -.55
    native_force_upper_advisory: bool = False

    def __post_init__(self):
        if type(self.native_force_upper_advisory) is not bool:raise ValueError('explicit native force policy required')
        for value in (self.E_c0, self.E_min, self.B_H0):
            if not math.isfinite(value):
                raise ValueError('finite initial balances/floor required')
        if self.E_min < 0 or self.E_c0 < self.E_min or self.B_H0 < 0:
            raise ValueError('initial balance below floor')
        for cap, initial in ((self.E_cap, self.E_c0), (self.H_cap, self.B_H0)):
            if cap is not None and (not math.isfinite(cap) or cap < initial):
                raise ValueError('upper cap below initial balance')
        if self.controller_accounting not in ('actuator_work','gravity_settled'):
            raise ValueError('unknown controller accounting mode')
        if not math.isfinite(self.gravity_reference_z):
            raise ValueError('finite gravitational potential reference required')


@dataclass
class LedgerState:
    E_c: float
    B_H: float
    E_min: float

    @property
    def b_E(self):
        return self.E_c - self.E_min


class DualLedger:
    """Signed physical work settlement. Upper spill is explicit; no bottom clip.

    A caller supplying nonzero credit must supply a physically verified lower
    bound. This arithmetic validation alone does not certify that evidence.
    """
    def __init__(self, config=LedgerConfig()):
        self.config = config
        self.state = LedgerState(config.E_c0, config.B_H0, config.E_min)
        self.work_a = self.work_h = self.credit_T = self.credit_R = 0.0
        self.spill_E = self.spill_H = self.refill = 0.0
        self.gravity_exchange_J = 0.0

    def settle(self, dt, *, P_a, p_H, c_T=0., c_R=0., D_T_lower=0., D_R=0.,
               delta_U_g_J=None):
        values = (dt, P_a, p_H, c_T, c_R, D_T_lower, D_R)
        if not all(math.isfinite(float(x)) for x in values) or dt <= 0:
            raise ValueError('finite powers and positive timestep required')
        if not (0 <= c_T <= D_T_lower and 0 <= c_R <= D_R):
            raise ValueError('invalid dissipation credit or lower bound')
        gravity_settled=self.config.controller_accounting=='gravity_settled'
        if gravity_settled and delta_U_g_J is None:
            raise ValueError('gravity-settled account requires same-step signed potential change')
        delta=0. if delta_U_g_J is None else float(delta_U_g_J)
        if not math.isfinite(delta):raise ValueError('finite signed potential change required')
        if not gravity_settled and delta!=0.:
            raise ValueError('potential exchange cannot enter actuator-work accounting')
        ec = self.state.E_c + dt * (c_T + c_R - P_a)
        if gravity_settled:ec += delta  # signed, same native step, BEFORE upper spill
        bh = self.state.B_H - dt * p_H
        se = max(0., ec-self.config.E_cap) if self.config.E_cap is not None else 0.
        sh = max(0., bh-self.config.H_cap) if self.config.H_cap is not None else 0.
        self.state.E_c, self.state.B_H = ec-se, bh-sh
        self.work_a += dt*P_a
        if gravity_settled:self.gravity_exchange_J+=delta
        self.work_h += dt*p_H
        self.credit_T += dt*c_T
        self.credit_R += dt*c_R
        self.spill_E += se
        self.spill_H += sh
        return dict(spill_E_J=se, spill_H_J=sh, o_E_W=se/dt, o_H_W=sh/dt,
                    E_c=self.state.E_c, b_E=self.state.b_E, B_H=self.state.B_H,
                    floor_violated=self.state.b_E < 0 or self.state.B_H < 0)

    def paid_refill(self, delta_J, termination_reserve_J=0.):
        """Atomic ledger-only transfer; later policy must establish no-human dwell."""
        if not all(math.isfinite(x) and x >= 0 for x in (delta_J, termination_reserve_J)):
            raise ValueError('nonnegative finite transfer/reserve required')
        if self.state.b_E-delta_J < termination_reserve_J:
            raise ValueError('transfer would consume termination reserve')
        if self.config.H_cap is not None and self.state.B_H+delta_J > self.config.H_cap:
            raise ValueError('transfer exceeds human upper cap')
        self.state.E_c -= delta_J
        self.state.B_H += delta_J
        self.refill += delta_J
        return dict(paid_refill_J=delta_J, E_c=self.state.E_c, B_H=self.state.B_H)

    def closure(self):
        ec = self.config.E_c0+self.credit_T+self.credit_R-self.work_a-self.spill_E-self.refill
        if self.config.controller_accounting=='gravity_settled':ec+=self.gravity_exchange_J
        bh = self.config.B_H0-self.work_h-self.spill_H+self.refill
        return self.state.E_c-ec, self.state.B_H-bh


class KnownHumanForce:
    """Known world translational force on one body-fixed material point.

    force_fn(t, world_point, world_velocity) is reusable for a later scripted
    spring/damper anchor. The default channel is identically inactive.
    """
    def __init__(self, sim, force_fn=None, body='link5', local=(0., .04, .12)):
        self.port = HumanPort(sim.model, body, local)
        self.force_fn = force_fn
        self.base = sim.data.qfrc_applied.copy()
        if np.any(self.base) or np.any(sim.data.xfrc_applied):
            raise ValueError('Stage 1 requires no unmetered external force')
        self.time = None
        self.force = np.zeros(3)
        self.sample = None

    def apply(self, t_k, data):
        point, velocity, *_ = self.port.sample(data, np.zeros(3))
        force = np.zeros(3) if self.force_fn is None else np.asarray(
            self.force_fn(t_k, point.copy(), velocity.copy()), dtype=float)
        if force.shape != (3,) or not np.all(np.isfinite(force)):
            raise ValueError('known human force must be a finite world 3-vector')
        self.force = force.copy()
        self.sample = self.port.apply(data, force, self.base)
        self.time = t_k


def gravity_potential(model,data,reference_z=-.55):
    """Conservative model potential on fresh kinematics; arbitrary zero is fixed."""
    origin=np.array([0.,0.,reference_z])
    return -float(np.sum(model.body_mass[:,None]*(data.xipos-origin)*model.opt.gravity))


def validate_gravity_settlement_model(model):
    """This opt-in instance budgets actuator torque, with native gravity enabled.

    Automatic body gravcomp is a separate active passive-force channel. It is
    outside this study rather than silently counted as conservative motor work.
    """
    if model.opt.disableflags & int(mujoco.mjtDisableBit.mjDSBL_GRAVITY):
        raise ValueError('gravity-settled mode requires enabled native gravity')
    if np.any(model.body_gravcomp!=0.):
        raise ValueError('automatic body gravcomp is not supported by this accounting instance')


def gravity_potential_at_q(model,q,reference_z=-.55,data=None):
    """Private FK only; never refresh native plant contacts or FT samples."""
    data=mujoco.MjData(model) if data is None else data
    data.qpos[:]=q
    mujoco.mj_kinematics(model,data)
    return gravity_potential(model,data,reference_z)


def gravity_power(model,data,velocity):
    """grad(Ug)^T v, using the actual model gravity/masses and COM Jacobian."""
    jac=np.empty((3,model.nv))
    mujoco.mj_jacSubtreeCom(model,data,jac,0)
    return float((-float(model.body_subtreemass[0])*(jac.T@model.opt.gravity))@velocity)


def robot_storage(model, data, velocity, gravity_reference_z=-.55):
    """Robot kinetic + gravitational storage; no task-contact storage is inferred."""
    mass = full_mass_matrix(model, data)
    origin = np.array([0., 0., gravity_reference_z])
    ug = -float(np.sum(model.body_mass[:, None]*(data.xipos-origin)*model.opt.gravity))
    kinetic = .5*float(velocity @ mass @ velocity)
    return kinetic+ug, kinetic, ug, mass


class DualLedgerObserver:
    """Optional Simulation pre/post hook; no QP, torque selection, or floor guard."""
    def __init__(self, sim, config=LedgerConfig(), human=None, predictor_friction=None,
                 predictor_stride=None, gravity_reference_z=-.55,
                 predictor_normal_time_scale=1.):
        self.config, self.human = config, human
        self.model = sim.model
        if config.controller_accounting=='gravity_settled':validate_gravity_settlement_model(sim.model)
        self.gravity_reference_z = (config.gravity_reference_z if config.controller_accounting=='gravity_settled'
                                    else gravity_reference_z)
        self.task = TaskMeter(sim.model)
        body = human.port.body_name if human else 'link5'
        local = human.port.local if human else (0., .04, .12)
        self.predictor = TaskModel(sim.model, body, local, predictor_friction)
        if not math.isfinite(predictor_normal_time_scale) or predictor_normal_time_scale <= 0:
            raise ValueError('positive finite contact predictor time scale required')
        pair = self.predictor.model.pair('tip_tabletop').id
        if self.predictor.model.pair_solref[pair, 0] <= 0:
            raise ValueError('Stage 1 normal-time pilot requires positive-format solref')
        self.predictor.model.pair_solref[pair, 0] *= predictor_normal_time_scale
        self.predictor.parameter_hash = hashlib.sha256(
            self.predictor.nominal_friction.tobytes()+self.predictor.model.pair_solref.tobytes()
            +self.predictor.model.pair_solreffriction.tobytes()).hexdigest()
        self.predictor_normal_time_scale = predictor_normal_time_scale
        self.predictor_stride = predictor_stride or sim.timing.control_interval
        if self.predictor_stride < 1:
            raise ValueError('positive predictor stride required')
        self._final = mujoco.MjData(sim.model)
        self._gravity_endpoint = mujoco.MjData(sim.model)
        self.on_reset(sim)

    def on_reset(self, sim):
        self.ledger = DualLedger(self.config)
        self.rows = []
        self._ready = False

    def pre(self, sim, t_k):
        if (self.config.controller_accounting=='gravity_settled' or
            self.ledger.config.controller_accounting=='gravity_settled'):
            if self.ledger.config!=self.config or self.gravity_reference_z!=self.config.gravity_reference_z:
                raise ValueError('gravity observer/config reference mismatch')
        d = sim.data
        self._velocity = d.qvel.copy()
        self._position = d.qpos.copy()
        self._storage, self._kinetic, self._ug, self._mass = robot_storage(
            sim.model, d, self._velocity, self.gravity_reference_z)
        self._bias = d.qfrc_bias.copy()
        self._snapshot = integration_state(sim.model, d) if len(self.rows) % self.predictor_stride == 0 else None
        self._ready = True

    def post(self, sim, t_k):
        if not self._ready:
            raise RuntimeError('missing matching pre-integration power sample')
        m, d, v = sim.model, sim.data, self._velocity
        task = self.task.sample(d)
        force = np.zeros(3)
        point = np.full(3, np.nan)
        velocity = np.zeros(3)
        tau_h = np.zeros(m.nv)
        mapping_error = 0.
        if self.human is not None:
            if self.human.time != t_k:
                raise RuntimeError('known human channel was not applied at this substep')
            force = self.human.force.copy()
            point, velocity, tau_h, inward, mapping_error = self.human.sample
            p_h = -float(inward)
        else:
            p_h = 0.0
        if np.any(d.xfrc_applied) or not np.allclose(d.qfrc_applied, tau_h, atol=1e-12, rtol=0):
            raise ValueError('unmetered external force; do not charge it to BH')
        p_a = float(d.qfrc_actuator @ v)
        p_passive = float(d.qfrc_passive @ v)
        damping = float(np.sum(m.dof_damping*v*v))
        # Native damping is verified as a channel only; no reimbursement is taken.
        passive_error = p_passive+damping
        p_constraint = float(d.qfrc_constraint @ v)
        p_other_constraint = p_constraint-task['power']
        dynamic_error = float(v @ (self._mass @ d.qacc+self._bias))-(
            p_a-p_h+p_passive+p_constraint)
        gravity_settled=self.config.controller_accounting=='gravity_settled'
        ec_before=self.ledger.state.E_c;bh_before=self.ledger.state.B_H
        if gravity_settled:
            ug_end=gravity_potential_at_q(m,d.qpos,self.gravity_reference_z,self._gravity_endpoint)
            delta_ug=ug_end-self._ug
            # d.xipos remains the pre-integration acceleration-stage pose.
            pg=gravity_power(m,d,v)
            update=self.ledger.settle(m.opt.timestep,P_a=p_a,p_H=p_h,delta_U_g_J=delta_ug)
        else:
            update = self.ledger.settle(m.opt.timestep, P_a=p_a, p_H=p_h)
        predicted = None
        if self._snapshot is not None:
            predicted = self.predictor.sample(self._snapshot,
                d.ctrl[sim.arm.actuator_ids], force, np.zeros(m.nv))
        requested = np.asarray(getattr(sim.controller, 'tau_cmd', d.ctrl[sim.arm.actuator_ids])).copy()
        row = dict(t=float(t_k), t_end=float(t_k+m.opt.timestep), q=self._position.copy(),
            qvel=v.copy(), tau_a=d.qfrc_actuator.copy(), tau_requested=requested,
            ctrl=d.ctrl[sim.arm.actuator_ids].copy(), P_a=p_a, p_H=p_h,
            human_force=force, human_point=np.asarray(point).copy(), human_velocity=np.asarray(velocity).copy(),
            human_generalized_power=float(d.qfrc_applied @ v),
            power_identity_error=float(-p_h-d.qfrc_applied @ v),
            jacobian_mapping_error=float(mapping_error),
            P_task=float(task['power']), task_force=task['F'].copy(), task_point=task['pc'].copy(),
            task_velocity=task['vp'].copy(), task_moment=task['M'].copy(),
            task_angular_velocity=task['omega'].copy(), P_constraint=p_constraint,
            P_other_constraint=p_other_constraint, n_unexpected=task['nu'],
            P_passive=p_passive, D_R_viscous=damping, passive_channel_error=passive_error,
            dynamic_power_residual=dynamic_error, S_robot_start=self._storage,
            kinetic_start=self._kinetic, U_g_start=self._ug, S_T_unknown=np.nan,
            D_T_unknown=np.nan, D_T_lower=0., c_T=0., c_R=0.,
            E_c=self.ledger.state.E_c, b_E=self.ledger.state.b_E, B_H=self.ledger.state.B_H,
            E_c_start=self.ledger.state.E_c-m.opt.timestep*(-p_a)+update['spill_E_J'],
            B_H_start=self.ledger.state.B_H+m.opt.timestep*p_h+update['spill_H_J'],
            spill_E_J=update['spill_E_J'], spill_H_J=update['spill_H_J'],
            ledger_error=np.asarray(self.ledger.closure()),
            task_force_predicted=np.full(3,np.nan) if predicted is None else predicted['F'].copy(),
            P_task_predicted=np.nan if predicted is None else float(predicted['power']),
            phase=str(getattr(sim.controller, 'phase', 'holding')),
            strokes=int(getattr(getattr(sim.controller, 'stroke', None), 'strokes', 0)))
        if gravity_settled:
            row.update(U_g_end=ug_end,delta_U_g_J=delta_ug,W_E_debit_J=m.opt.timestep*p_a-delta_ug,
                P_E_residual=p_a-delta_ug/m.opt.timestep,P_g_instantaneous=pg,
                controller_accounting=self.config.controller_accounting,
                q_end=d.qpos.copy(),E_c_start=ec_before,B_H_start=bh_before)
        if self.config.native_force_upper_advisory:
            ctl=sim.controller
            row.update(native_Fn_margin_N=15.-float(task['F'][2]),
                native_Fn_end_N=np.nan,native_Fn_end_margin_N=np.nan,
                native_interval_over_15=False,contact_eligible_credit_W=0.,contact_booked_credit_W=0.,
                reference_phase_rad=float(getattr(ctl,'circle_phase',0.)),
                reference_rate_rad_s=float(getattr(ctl,'circle_phase_rate',0.)),
                normal_reference_m=float(getattr(ctl,'z_d',0.)),
                detector_Fn_N=float(getattr(ctl,'f_n',0.)),
                contact_model_stable=bool(getattr(ctl,'contact_model_stable',False)),
                normal_position_blend=float(getattr(ctl,'w_pos',0.)))
        self.rows.append(row)
        self._last_q, self._last_v = d.qpos.copy(), d.qvel.copy()
        self._ready = False

    def arrays(self):
        if not self.rows:
            return {}
        a = {k: np.asarray([r[k] for r in self.rows]) for k in self.rows[0]}
        m = self.model
        # Kinematics/inertia on separate data only; never refresh the plant's FT sample.
        self._final.qpos[:] = self._last_q
        self._final.qvel[:] = self._last_v
        mujoco.mj_kinematics(m, self._final)
        mujoco.mj_comPos(m, self._final)
        mujoco.mj_crb(m, self._final)
        last, *_ = robot_storage(m, self._final, self._last_v, self.gravity_reference_z)
        a['S_robot_end'] = np.r_[a['S_robot_start'][1:], last]
        dt = a['t_end']-a['t']
        input_work = np.cumsum(dt*(a['P_a']-a['p_H']+a['P_constraint']+a['P_passive']))
        a['robot_balance_residual'] = a['S_robot_end']-a['S_robot_start'][0]-input_work
        return a
