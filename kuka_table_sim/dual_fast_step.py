"""Isolated candidate replay, approximate linearization and sim-truth verification.

No backup or admission supervisor is implemented. A successful QP is only a
proposal: a separately calibrated native-model replay can reject it. Human
forces are generated from the scripted anchor and predicted material-point
state, never from future realized plant force samples.
"""
from dataclasses import dataclass, replace
import copy
import hashlib
from time import perf_counter

import mujoco
import numpy as np

from .dual_ledger import DualLedger, LedgerConfig, gravity_potential, gravity_power
from .oracle_physics import HumanPort, TaskMeter, integration_state, restore_state, validate_oracle_model
from .scene import ArmIndex
from .spring_hand import point_acceleration_affine, power_rate_and_torque_gradient
from .human_activity import human_branch_status
from .force_field import ForceFieldConfig, ForceObservation, velocity_field


def model_signature(model):
    buffer=np.empty(mujoco.mj_sizeModel(model),dtype=np.uint8)
    mujoco.mj_saveModel(model,buffer=buffer)
    return hashlib.sha256(buffer.tobytes()).hexdigest()


def snapshot_signature(snapshot):
    values=[snapshot.E_c,snapshot.B_H,snapshot.E_min,
            np.nan if snapshot.E_cap is None else snapshot.E_cap,
            np.nan if snapshot.H_cap is None else snapshot.H_cap]
    payload=(snapshot.state.tobytes()+np.asarray(values,dtype=float).tobytes()
             +snapshot.previous.tobytes())
    # Preserve all archived default-mode signatures. New accounting is a
    # different state coordinate and must never reuse an old certificate.
    if snapshot.controller_accounting!='actuator_work':
        payload+=snapshot.controller_accounting.encode()+np.asarray(
            [snapshot.gravity_reference_z],dtype=float).tobytes()
    return hashlib.sha256(payload).hexdigest()


@dataclass(frozen=True)
class FastLimits:
    joint_margin_rad: float = .01
    joint_speed_rad_s: float = 2.
    tool_low_m: tuple = (.35, -.35, .145)
    tool_high_m: tuple = (.95, .35, .35)
    # Supplemental WORLD TCP-speed acceptance policy, independent of the
    # physical joint-speed bounds. None removes this row, not its telemetry.
    tool_speed_m_s: float | None = .2
    force_low_N: float | None = 5.
    force_high_N: float = 15.
    slew_Nm_s: tuple = (300., 300., 250., 250., 200., 150., 150.)
    energy_tolerance_J: float = 1e-10
    geometry_tolerance: float = 1e-7
    torque_tolerance_Nm: float = 1e-7
    native_force_upper_advisory: bool = False
    force_field: ForceFieldConfig = ForceFieldConfig()

    def __post_init__(self):
        if type(self.force_field) is not ForceFieldConfig:raise ValueError('explicit force-field config required')
        if type(self.native_force_upper_advisory) is not bool:raise ValueError('explicit native force policy required')
        if self.tool_speed_m_s is not None and (
            not np.isfinite(self.tool_speed_m_s) or self.tool_speed_m_s<=0):
            raise ValueError('positive finite optional TCP speed limit or None required')


def configured_fast_limits(config,*,force_low_N=0.):
    """Bind the experiment's optional TCP gate into prefix AND backup limits.

    The dataclass limits are part of route identities; None is never encoded
    as an arbitrarily large cap. Old configurations without the field retain
    the historical .2 m/s policy.
    """
    return FastLimits(force_low_N=force_low_N,
                      tool_speed_m_s=getattr(config,'tool_speed_m_s',.2),
                      native_force_upper_advisory=getattr(config,'native_force_upper_advisory',False),
                      force_field=getattr(config,'force_field',ForceFieldConfig()))


def tool_speed_satisfied(speed,limit,*,tolerance=1e-7):
    return limit is None or bool(np.all(np.asarray(speed)<=limit+tolerance))


def tool_speed_margin(speed,limit):
    values=np.asarray(speed)
    return None if limit is None or not values.size else float(limit-values.max())


def force_lower_satisfied(force,lower,*,tolerance=1e-7):
    """Optional policy floor; None removes this restriction, not the upper cap."""
    return lower is None or bool(np.all(np.asarray(force)>=lower-tolerance))


def force_lower_margin(force,lower):
    values=np.asarray(force)
    return None if lower is None or not values.size else float(values.min()-lower)


@dataclass(frozen=True)
class FastSnapshot:
    state: np.ndarray
    E_c: float
    B_H: float
    E_min: float
    E_cap: float | None
    H_cap: float | None
    previous: np.ndarray
    controller_accounting: str = 'actuator_work'
    gravity_reference_z: float = -.55

    @classmethod
    def capture(cls, sim, ledger):
        return cls(integration_state(sim.model, sim.data).copy(), ledger.state.E_c,
                   ledger.state.B_H, ledger.config.E_min, ledger.config.E_cap,
                   ledger.config.H_cap, sim.data.qfrc_actuator.copy(),
                   ledger.config.controller_accounting,ledger.config.gravity_reference_z)

    @property
    def balances(self):
        return np.array([self.E_c-self.E_min, self.B_H])


@dataclass
class FastResult:
    accepted: bool
    reasons: list
    trace: dict
    final_state: np.ndarray | None
    seconds: float
    sim_truth: bool
    model_sha256: str
    snapshot_sha256: str = ''
    hand_identity: int | None = None
    human_material_point: tuple | None = None
    native_force_upper_advisory: bool = False
    force_field_config: ForceFieldConfig = ForceFieldConfig()


class FastReplay:
    def __init__(self, sim, *, hand=None, normal_time_scale=1., sim_truth=False,
                 limits=FastLimits(),controller_accounting=None,gravity_reference_z=None):
        self.model = copy.deepcopy(sim.model)
        self.arm = ArmIndex.from_model(self.model)
        validate_oracle_model(self.model, self.arm)
        self.timing, self.limits, self.hand = sim.timing, limits, hand
        observer=getattr(sim,'power_observer',None)
        ledger=getattr(observer,'ledger',None)
        config=getattr(ledger,'config',None)
        self.controller_accounting=(getattr(config,'controller_accounting','actuator_work')
            if controller_accounting is None else controller_accounting)
        self.gravity_reference_z=float(getattr(config,'gravity_reference_z',-.55)
            if gravity_reference_z is None else gravity_reference_z)
        if self.controller_accounting not in ('actuator_work','gravity_settled') or not np.isfinite(self.gravity_reference_z):
            raise ValueError('known controller accounting and finite gravity reference required')
        if self.controller_accounting=='gravity_settled':
            from .dual_ledger import validate_gravity_settlement_model
            validate_gravity_settlement_model(self.model)
        pair = self.model.pair('tip_tabletop').id
        if not np.isfinite(normal_time_scale) or normal_time_scale <= 0:
            raise ValueError('positive finite independent model scale required')
        if sim_truth and normal_time_scale != 1.:
            raise ValueError('sim-truth verifier must preserve realized plant model')
        self.model.pair_solref[pair, 0] *= normal_time_scale
        self.normal_time_scale, self.sim_truth = normal_time_scale, sim_truth
        self.model_sha256 = model_signature(self.model)
        self.data = mujoco.MjData(self.model)
        self.endpoint = mujoco.MjData(self.model)
        body = hand.body if hand else 'link5'
        local = hand.local if hand else (0., .04, .12)
        self.port = HumanPort(self.model, body, local)
        self.task = TaskMeter(self.model)
        self.tcp = self.model.site('tcp').id

    @property
    def accounting_identity(self):
        return (self.controller_accounting,self.gravity_reference_z)

    def accounting_matches(self,snapshot):
        return (snapshot.controller_accounting==self.controller_accounting and
                (self.controller_accounting=='actuator_work' or
                 snapshot.gravity_reference_z==self.gravity_reference_z))

    def _kinematics(self, q, v):
        d = self.endpoint
        d.qpos[:], d.qvel[:] = q, v
        mujoco.mj_kinematics(self.model, d)
        mujoco.mj_comPos(self.model, d)
        jp, jr = np.zeros((3,self.model.nv)), np.zeros((3,self.model.nv))
        mujoco.mj_jacSite(self.model,d,jp,jr,self.tcp)
        return d.site_xpos[self.tcp].copy(), jp@v, jp, jr

    def replay(self, snapshot, torque):
        started = perf_counter()
        if not self.accounting_matches(snapshot):
            return FastResult(False,['controller_accounting_mismatch'],{},None,
                perf_counter()-started,self.sim_truth,self.model_sha256)
        tau = np.asarray(torque, float)
        if tau.shape != (7,) or not np.all(np.isfinite(tau)):
            return FastResult(False,['invalid_torque'],{},None,perf_counter()-started,
                              self.sim_truth,self.model_sha256)
        cfg, m, d = self.limits, self.model, self.data
        amp = float(np.max(abs(tau)-self.arm.torque_limit))
        slew = float(np.max(abs(tau-snapshot.previous)-np.asarray(cfg.slew_Nm_s)*self.timing.control_period))
        if amp > cfg.torque_tolerance_Nm:
            return FastResult(False,['torque_magnitude'],{},None,perf_counter()-started,
                              self.sim_truth,self.model_sha256)
        restore_state(m,d,snapshot.state)
        if np.any(d.xfrc_applied):
            return FastResult(False,['unmetered_external_wrench'],{},None,perf_counter()-started,
                              self.sim_truth,self.model_sha256)
        ledger = DualLedger(LedgerConfig(snapshot.E_c,snapshot.E_min,snapshot.B_H,
            snapshot.E_cap,snapshot.H_cap,snapshot.controller_accounting,snapshot.gravity_reference_z))
        d.ctrl[self.arm.actuator_ids] = tau
        rows=[]
        for _ in range(self.timing.control_interval):
            t=float(d.time)
            mujoco.mj_step1(m,d)
            v=d.qvel.copy()
            if self.controller_accounting=='gravity_settled':
                ug_start=gravity_potential(m,d,self.gravity_reference_z)
                pg=gravity_power(m,d,v)
            point,vh,*_=self.port.sample(d,np.zeros(3))
            force=np.zeros(3) if self.hand is None else self.hand(t,point,vh)
            self.port.apply(d,force,np.zeros(m.nv))
            mujoco.mj_step2(m,d)
            measured=self.task.sample(d)
            pa=float(d.qfrc_actuator@v)
            ph=-float(force@vh)
            if self.controller_accounting=='gravity_settled':
                # mj_step2 has updated q but not its cached COM kinematics.
                # Refresh ONLY private endpoint data before signed settlement.
                x,vt,_,_=self._kinematics(d.qpos,d.qvel)
                ug_end=gravity_potential(m,self.endpoint,self.gravity_reference_z)
                delta_ug=ug_end-ug_start
                update=ledger.settle(m.opt.timestep,P_a=pa,p_H=ph,delta_U_g_J=delta_ug)
            else:
                update=ledger.settle(m.opt.timestep,P_a=pa,p_H=ph)
                x,vt,_,_=self._kinematics(d.qpos,d.qvel)
            # Endpoint force is independently evaluated under the last held
            # torque and the scripted continuous hand, without refreshing d.
            restore_state(m,self.endpoint,integration_state(m,d))
            mujoco.mj_step1(m,self.endpoint)
            pe,ve,*_=self.port.sample(self.endpoint,np.zeros(3))
            fe=np.zeros(3) if self.hand is None else self.hand(float(self.endpoint.time),pe,ve)
            self.port.apply(self.endpoint,fe,np.zeros(m.nv))
            mujoco.mj_forward(m,self.endpoint)
            fn_end=float(self.task.sample(self.endpoint)['F'][2])
            row=dict(t=t,t_end=float(d.time),q=d.qpos.copy(),v=d.qvel.copy(),
                tool=x,tool_v=vt,Fn=float(measured['F'][2]),Fn_end=fn_end,unexpected=measured['nu'],
                tau_a=d.qfrc_actuator.copy(),Pa=pa,pH=ph,human_force=np.asarray(force).copy(),
                human_point=point.copy(),human_v=vh.copy(),
                debit=snapshot.balances-np.array([ledger.state.b_E,ledger.state.B_H]),
                balances=np.array([ledger.state.b_E,ledger.state.B_H]),
                spill=np.array([update['spill_E_J'],update['spill_H_J']]),
                ledger_error=np.asarray(ledger.closure()))
            if cfg.force_field.enabled:
                row['human_v_end']=ve.copy()
            if self.controller_accounting=='gravity_settled':
                row.update(U_g_start=ug_start,U_g_end=ug_end,delta_U_g_J=delta_ug,
                    W_E_debit_J=pa*m.opt.timestep-delta_ug,
                    P_E_residual=pa-delta_ug/m.opt.timestep,
                    P_g_instantaneous=pg,controller_accounting=self.controller_accounting)
            rows.append(row)
        trace={k:np.asarray([r[k] for r in rows]) for k in rows[0]}
        if cfg.native_force_upper_advisory and self.sim_truth:
            from .contact_policy import native_force_diagnostics
            trace.update(native_force_diagnostics(trace['Fn'],trace['Fn_end']))
        reasons=[]
        if slew>cfg.torque_tolerance_Nm:reasons.append('torque_slew')
        if np.max(abs(trace['tau_a']-tau))>cfg.torque_tolerance_Nm:reasons.append('applied_torque')
        if np.min(trace['balances']) < -cfg.energy_tolerance_J:reasons.append('energy_prefix')
        residual,_,_,_=self.hard_values(snapshot,trace)
        if np.max(residual)>0:reasons.append('physical_prefix')
        if np.any(trace['unexpected']):reasons.append('unexpected_contact')
        return FastResult(not reasons,reasons,trace,integration_state(m,d).copy(),
                          perf_counter()-started,self.sim_truth,self.model_sha256,
                          snapshot_signature(snapshot),id(self.hand),
                          ((self.port.body_name,tuple(self.port.local))
                           if self.controller_accounting=='gravity_settled' or cfg.force_field.enabled else None),
                          cfg.native_force_upper_advisory and self.sim_truth,cfg.force_field)

    def hard_values(self,snapshot,trace,*,affine=False):
        """Residual <= 0 rows, in J/rad/rad s^-1/m/N; floors have no slack."""
        if not self.accounting_matches(snapshot):raise ValueError('controller accounting mismatch')
        cfg=self.limits
        if cfg.native_force_upper_advisory:
            fn,end=np.asarray(trace['Fn']),np.asarray(trace['Fn_end'])
            if fn.shape!=end.shape or not fn.size or not np.all(np.isfinite(np.r_[fn.ravel(),end.ravel()])):
                raise ValueError('complete finite native force evidence required even when advisory')
        lo=self.model.jnt_range[:,0]+cfg.joint_margin_rad
        hi=self.model.jnt_range[:,1]-cfg.joint_margin_rad
        values=[];names=[];tols=[]
        def add(name,array,tol):
            z=np.asarray(array).ravel();values.extend(z.tolist())
            names.extend([name+':'+str(j) for j in range(len(z))]);tols.extend([tol]*len(z))
        add('energy_J',trace['debit']-snapshot.balances,cfg.energy_tolerance_J)
        add('joint_upper_rad',trace['q']-hi,cfg.geometry_tolerance)
        add('joint_lower_rad',lo-trace['q'],cfg.geometry_tolerance)
        add('joint_speed_plus',trace['v']-cfg.joint_speed_rad_s,cfg.geometry_tolerance)
        add('joint_speed_minus',-trace['v']-cfg.joint_speed_rad_s,cfg.geometry_tolerance)
        add('tool_upper_m',trace['tool']-np.asarray(cfg.tool_high_m),cfg.geometry_tolerance)
        add('tool_lower_m',np.asarray(cfg.tool_low_m)-trace['tool'],cfg.geometry_tolerance)
        if cfg.tool_speed_m_s is not None:
            add('tool_speed_m_s',np.linalg.norm(trace['tool_v'],axis=1)-cfg.tool_speed_m_s,cfg.geometry_tolerance)
        advisory=cfg.native_force_upper_advisory and self.sim_truth and not affine
        if not advisory:add('force_upper_N',trace['Fn']-cfg.force_high_N,cfg.geometry_tolerance)
        if cfg.force_low_N is not None:
            add('force_lower_N',cfg.force_low_N-trace['Fn'],cfg.geometry_tolerance)
        if not advisory:add('force_endpoint_upper_N',trace['Fn_end']-cfg.force_high_N,cfg.geometry_tolerance)
        if cfg.force_low_N is not None:
            add('force_endpoint_lower_N',cfg.force_low_N-trace['Fn_end'],cfg.geometry_tolerance)
        vals=np.asarray(values);tolerances=np.asarray(tols)
        return vals-tolerances,names,tolerances,vals

    def local_power_rows(self,snapshot,nominal,theta_qp,lambda_H=(10.,10.),lambda_E=5.):
        """Soft local rows only; active native-contact acceleration is approximate."""
        if not self.accounting_matches(snapshot):raise ValueError('controller accounting mismatch')
        m=self.model;d=mujoco.MjData(m);restore_state(m,d,snapshot.state)
        d.ctrl[self.arm.actuator_ids]=nominal
        mujoco.mj_step1(m,d)
        point,vh,*_=self.port.sample(d,np.zeros(3))
        force=np.zeros(3) if self.hand is None else self.hand(float(d.time),point,vh)
        self.port.apply(d,force,np.zeros(m.nv));mujoco.mj_forward(m,d)
        A=np.zeros((2,7));value=np.zeros(2)
        sample=None if self.hand is None else self.hand.sample(float(d.time),point,vh)
        branch=human_branch_status(self.hand,float(d.time),sample)
        if not branch['definitely_inactive']:
            affine=point_acceleration_affine(m,d,body=self.port.body_name,local=self.port.local,
                                            frozen_contact_torque=d.qfrc_constraint.copy(),human_force=force)
            rate=power_rate_and_torque_gradient(sample,vh,affine.ac0,affine.A,nominal)
            value[0]=rate['dp_H_dt']+sum(lambda_H)*rate['p_H']
            A[0]=rate['gradient_tau']
        value[1]=float(nominal@d.qvel)
        A[1]=d.qvel
        pg=0.
        if self.controller_accounting=='gravity_settled':
            # At a frozen state G(q)·v is an affine-row offset. The torque
            # sensitivity remains v; native prefix FD uses exact signed ΔUg.
            pg=gravity_power(m,d,d.qvel)
            value[1]-=pg
        if snapshot.E_cap is not None and snapshot.E_c >= snapshot.E_cap-1e-12 and value[1]<0:
            # Upper spill cancels incoming work at the cap; freeze that active
            # branch for the soft rate row. Full cap switches remain in replay.
            value[1]=0.
            A[1]=0.
        upper=np.array([np.prod(lambda_H)*(snapshot.B_H-theta_qp[1]),
                        lambda_E*(snapshot.E_c-snapshot.E_min-theta_qp[0])])-value
        if branch['definitely_inactive']:
            # An inactive Eq. (10) has no shaping row/slack.  Keep the public
            # two-row array layout; callers omit its variable via soft_enabled.
            upper[0]=0.
        info=dict(value=value.tolist(),
            soft_enabled=[not branch['definitely_inactive'],True],human_branch=branch,
            scope='frozen current calibrated contact for soft HOCBF; native sensitivity gap disclosed; zero state-fixed credits')
        if self.controller_accounting=='gravity_settled':
            info.update(controller_accounting=self.controller_accounting,
                gravity_power_W=float(pg),actuator_power_W=float(nominal@d.qvel),
                controller_residual_power_W=float(nominal@d.qvel-pg),
                gravity_scope='model-specific conservative current-state offset; exact native ΔUg in prefix settlement')
        return A,upper,info

    def force_observation(self,snapshot,center):
        if float(center.trace['t'][0])!=float(snapshot.state[0]):
            raise ValueError('force observation must belong to the current snapshot time')
        return ForceObservation(float(center.trace['t'][0]), self.port.body_name,
            tuple(self.port.local), tuple(center.trace['human_force'][0]), 'simulated_current_force')

    def field_at(self,snapshot,center):
        return velocity_field(self.limits.force_field,self.force_observation(snapshot,center))

    def linearize(self,snapshot,nominal,epsilon_Nm=.005,*,center=None):
        start=perf_counter();center=self.replay(snapshot,nominal) if center is None else center
        if not center.trace:raise ValueError('invalid linearization center')
        residual,names,tol,raw=self.hard_values(snapshot,center.trace,affine=True)
        J=np.zeros((len(raw),7));L=np.zeros((7,7))
        GH=np.zeros((3,7))
        nominal=np.asarray(nominal,float)
        for j in range(7):
            delta=np.zeros(7);delta[j]=epsilon_Nm
            plus=self.replay(snapshot,nominal+delta);minus=self.replay(snapshot,nominal-delta)
            if not plus.trace or not minus.trace:raise ValueError('FD stencil exceeds actuator amplitude')
            J[:,j]=(self.hard_values(snapshot,plus.trace,affine=True)[3]-self.hard_values(snapshot,minus.trace,affine=True)[3])/(2*epsilon_Nm)
            L[:,j]=(plus.trace['v'][-1]-minus.trace['v'][-1])/(2*epsilon_Nm)
            if self.limits.force_field.enabled:
                GH[:,j]=(plus.trace['human_v_end'][-1]-minus.trace['human_v_end'][-1])/(2*epsilon_Nm)
        _,_,jp,jr=self._kinematics(center.trace['q'][-1],center.trace['v'][-1])
        result=dict(center=center,hard_A=J,hard_upper=-raw,hard_names=names,
                    hard_tolerances=tol,L=L,Jlin=jp,Jang=jr,epsilon_Nm=epsilon_Nm,
                    seconds=perf_counter()-start,scope='central finite differences of independent contact predictor; nonlinear verifier required')
        if self.limits.force_field.enabled:result.update(GH=GH,vH0_plus=center.trace['human_v_end'][-1].copy())
        return result


def execute_verified_candidate(sim,snapshot,torque,verification,hand=None):
    """Explicit accepted one-step commit, never a fallback; no state supervisor."""
    if not verification.sim_truth or not verification.accepted:
        raise ValueError('candidate lacks accepted independent sim-truth verification')
    if verification.snapshot_sha256 != snapshot_signature(snapshot):
        raise ValueError('verification belongs to a different snapshot')
    if verification.hand_identity != id(hand) or verification.model_sha256 != model_signature(sim.model):
        raise ValueError('verification belongs to different hand/model')
    if not np.array_equal(integration_state(sim.model,sim.data),snapshot.state):
        raise ValueError('stale candidate snapshot')
    if sim.n_steps % sim.timing.control_interval:
        raise ValueError('candidate commit requires a fast control-step boundary')
    observer=getattr(sim,'power_observer',None)
    if observer is None:
        raise ValueError('actual dual-ledger observer required for candidate commit')
    state,cfg=observer.ledger.state,observer.ledger.config
    if verification.force_field_config!=getattr(sim.controller,'force_field_config',ForceFieldConfig()):
        raise ValueError('force-field verification/actual behavior configuration mismatch')
    if verification.native_force_upper_advisory!=cfg.native_force_upper_advisory:
        raise ValueError('native verification/actual ledger policy mismatch')
    if (state.E_c != snapshot.E_c or state.B_H != snapshot.B_H or
        cfg.E_min != snapshot.E_min or cfg.E_cap != snapshot.E_cap or cfg.H_cap != snapshot.H_cap or
        cfg.controller_accounting!=snapshot.controller_accounting or
        (cfg.controller_accounting=='gravity_settled' and cfg.gravity_reference_z!=snapshot.gravity_reference_z)):
        raise ValueError('stale candidate ledger snapshot')
    tau=np.asarray(torque,float)
    if not np.allclose(verification.trace['tau_a'],tau,atol=1e-10,rtol=0):
        raise ValueError('verification belongs to different torque')
    from .dual_ledger import KnownHumanForce
    original,disturbance=sim.controller,sim.disturbance
    class Held:
        # The power observer must record this held motor request, rather than
        # delegating tau_cmd to the unrelated nominal controller state.
        tau_cmd=tau.copy()
        def compute(self,data):return tau.copy()
        def __getattr__(self,name):return getattr(original,name)
    channel=observer.human
    if cfg.controller_accounting=='gravity_settled' or verification.force_field_config.enabled:
        expected=((channel.port.body_name,tuple(channel.port.local)) if channel is not None else
                  (hand.body,tuple(hand.local)) if hand is not None else ('link5',(0.,.04,.12)))
        if verification.human_material_point!=expected:
            raise ValueError('candidate verifier and actual human material point differ')
    if channel is None:
        channel=KnownHumanForce(sim,hand,body=hand.body if hand else 'link5',
                               local=hand.local if hand else (0.,.04,.12))
    elif hand is not None and (channel.port.body_name != hand.body or not np.array_equal(channel.port.local,hand.local)):
        raise ValueError('candidate hand material point differs from bound execution channel')
    # Even inactive contact explicitly clears the preceding known external force.
    channel.force_fn=hand
    observer.human=channel
    sim.controller=Held()
    sim.disturbance=channel.apply
    first_row=len(observer.rows)
    try:
        sim.advance(sim.timing.control_interval)
    finally:
        sim.controller,sim.disturbance=original,disturbance
    if cfg.native_force_upper_advisory:
        from .contact_policy import attach_native_diagnostics
        attach_native_diagnostics(observer.rows[first_row:],verification.trace)
    return integration_state(sim.model,sim.data)
