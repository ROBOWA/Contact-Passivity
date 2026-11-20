"""One continuous deterministic Stage4B demo; failed prefixes remain evidence.

python -m kuka_table_sim.continuous_demo --out results/demo-NEW
"""
import argparse
import copy
from dataclasses import asdict,dataclass,replace
import hashlib
import json
from pathlib import Path
from time import perf_counter

import mujoco
import numpy as np

from .common_brake import AugmentedBrakeState,BrakeConfig,CommonBrakeRollout
from .compliant_yield import apply_torque_limits,requested_yield_torque
from .demo_hands import CompositeHand
from .demo_hand_calibration import LinearAnchor
from .demo_runtime import RuntimeContactLedger,batch_commit,controller_state_hash
from .dual_candidate_qp import advance_shaping
from .dual_candidate_study import write as _strict_write
from .dual_fast_step import FastReplay,FastSnapshot,FastLimits,snapshot_signature,force_lower_satisfied,configured_fast_limits
from .dual_ledger import LedgerConfig
from .dual_supervisor import SupervisorConfig,ReserveMessage,SettledBalances,ContinuationRef,ContinuationVerification,Mode,YieldEntryVerification
from .energy_state import HybridSnapshot,controller_bytes,controller_from_bytes
from .holding import Simulation
from .oracle_physics import restore_state,HumanPort,integration_state
from .paid_recovery import PaidRecovery,RecoveryConfig as PaidConfig,FundingBudget,TransferVerification
from .recover_reference import RecoverCircularForceController,RecoveryConfig as RefConfig,tcp_kinematics
from .recovery_certificate import RouteIdentity,certify_route,rebase_certificate
from .recovery_supervisor import RecoverySupervisor
from .recovery_study import HANDOFF
from .scene import ArmIndex
from .spring_hand import SmoothHandAnchor,QuinticAnchor
from .stage3_supervised_study import prepare_entry
from .demo_qp import candidate
from .force_field import ForceFieldConfig, canonical, digest


@dataclass(frozen=True)
class DemoConfig:
    b_E0_J: float = 3.
    B_H0_J: float = .0042
    H_cap_J: float = .006
    B_target_J: float = .0055
    eta_E_J: float = .015
    eta_H_J: float = .00115
    lambda_H: tuple = (4.,4.)
    lambda_E: float = 200.
    gamma_E_J_s: float = 5.
    gamma_H_J_s: float = .00001
    no_contact_dwell_s: float = .3
    transfer_rate_J_s: float = .003
    nominal_block_steps: int = 1000
    active_block_steps: int = 10
    yield_s: float = 2.5
    first_payment_delay_steps: int = 1
    continued_push_final_m: float = .010
    weak_start_s: float = 12.
    medium_start_s: float = 12.8
    strong_start_s: float = 13.6
    maximum_s: float = 65.
    raw_checkpoint_period_s: float = 5.
    intervention_epsilon_Nm: float = .01
    weak_medium_offset_m: float = .005
    strong_offset_m: float = .01
    strong_ramp_s: float = .25
    Track_force_low_N: float | None = 6.
    tool_speed_m_s: float | None = .2
    circle_scale: float = 1.
    recovery_policy: str = 'legacy'
    brake_durations_s: tuple = (.08,)
    brake_strategy: str = 'joint_quintic'
    b_E_cap_J: float | None = None
    controller_accounting: str = 'actuator_work'
    gravity_reference_z: float = -.55
    force_field: ForceFieldConfig = ForceFieldConfig()


def state(sim):return FastSnapshot.capture(sim,sim.power_observer.ledger)


def controller_energy_cap(config):
    """Absolute cap; capacity never changes the separately admitted initial bank."""
    capacity=config.b_E0_J if config.b_E_cap_J is None else config.b_E_cap_J
    if not np.isfinite(capacity) or not np.isfinite(config.b_E0_J) or capacity<config.b_E0_J or config.b_E0_J<0:
        raise ValueError('finite controller capacity at least the initial available balance required')
    return 1.+capacity


def write(path,value):
    def finite(x):
        if isinstance(x,np.ndarray):return finite(x.tolist())
        if isinstance(x,np.generic):return finite(x.item())
        if isinstance(x,float) and not np.isfinite(x):return None
        if isinstance(x,dict):return {k:finite(v) for k,v in x.items()}
        if isinstance(x,(list,tuple)):return [finite(v) for v in x]
        return x
    _strict_write(path,finite(value))


class Predictor(FastReplay):
    def __init__(self,*a,config=DemoConfig(),**kw):super().__init__(*a,**kw);self.config=config
    def local_power_rows(self,s,nominal,theta,lambda_H=None,lambda_E=None):
        return super().local_power_rows(s,nominal,theta,self.config.lambda_H,self.config.lambda_E)


def private_clone(sim,hand):
    """Owned native graph for proposal computation; no source state is advanced."""
    b=Simulation.__new__(Simulation);b.model=copy.deepcopy(sim.model);b.timing=sim.timing
    b.arm=ArmIndex.from_model(b.model);b.q_home=sim.q_home.copy();b.data=mujoco.MjData(b.model)
    mujoco.mj_copyData(b.data,b.model,sim.data)
    b.n_steps,b.n_control_updates=sim.n_steps,sim.n_control_updates;b.recorder=b.oracle=None
    b.controller=controller_from_bytes(controller_bytes(sim.controller),b.model)
    old=sim.power_observer
    observer=RuntimeContactLedger(b,old.ledger.config,copy.deepcopy(old.paid),hand,carry_previous_known=True)
    observer.ledger=copy.deepcopy(old.ledger);observer.rows=[]
    b.power_observer=observer;b.disturbance=observer.human.apply
    return b


def physical_nominal(sim,s,common):
    d,*_=common._evaluate(s)
    controller=controller_from_bytes(controller_bytes(sim.controller),sim.model)
    return controller.compute(d),controller


def advance_private(sim,tau,verification,controller=None):
    """Proposal-only native execution; accepted actual execution uses batch_commit."""
    if not verification.accepted or not verification.sim_truth:raise ValueError('unverified private proposal')
    original=sim.controller if controller is None else controller
    class Held:
        tau_cmd=np.asarray(tau)
        def compute(self,data):return np.asarray(tau).copy()
        def __getattr__(self,name):return getattr(original,name)
    sim.controller=Held()
    try:sim.advance(sim.timing.control_interval)
    finally:sim.controller=original
    if not np.array_equal(integration_state(sim.model,sim.data),verification.final_state):
        raise RuntimeError('private actual native proposal differs from independent verifier')
    rows=sim.power_observer.rows[-4:]
    if not np.array_equal([[r['b_E'],r['B_H']] for r in rows],verification.trace['balances']):
        raise RuntimeError('private actual account prefixes differ')


def shape_schedule(manager,start,count,config,*,with_raw=False):
    """Proposal-only QP-enabled stream using the manager's activation history.

    The first actual tick was normally already guarded. A component forecast
    that starts inactive predicts entry initialization, never an arbitrary old
    shaped value. Subsequent known packet deliveries retain the active limiter.
    Actual balance guards and acceptance remain in independent preflight.
    """
    from .demo_supervision import clone_supervisor
    shadow=clone_supervisor(manager)
    if not count:return ([],[]) if with_raw else []
    theta=shadow.theta_qp.copy() if shadow._qp_active else shadow.theta_sw.copy()
    result=[theta.copy()];raw_result=[shadow.theta_sw.copy()]
    for k in range(1,count):
        now=start+shadow.config.fast_period_s*k
        shadow.deliver_due(now)
        theta=advance_shaping(theta,shadow.theta_sw,
            np.array([shadow.config.gamma_E_J_s,shadow.config.gamma_H_J_s]),shadow.config.fast_period_s)
        result.append(theta.copy());raw_result.append(shadow.theta_sw.copy())
    return (result,raw_result) if with_raw else result


def aligned_short_count(now,t0,count,config):
    """Do not cross an unseen slow reserve update inside an active short QP queue."""
    if count<=config.active_block_steps:
        elapsed_ticks=round((now-t0)/.001)
        return min(count,10-elapsed_ticks%10)
    return count


def plan_prefix(sim,base,count,theta,config,*,fixed_yield=False,mode=Mode.TRACK,zero_only=False,raw_thresholds=None,candidate_fn=None):
    branch=private_clone(sim,base);common=CommonBrakeRollout(branch,hand=base,config=BrakeConfig(
        yield_duration_s=config.yield_s,limits=configured_fast_limits(config)))
    limits=replace(common.config.limits,force_low_N=config.Track_force_low_N if mode==Mode.TRACK and not fixed_yield else 0.)
    truth=FastReplay(branch,hand=base,sim_truth=True,limits=limits)
    predictor=Predictor(branch,hand=base,normal_time_scale=1.05,limits=limits,config=config)
    commands=[];rows=[];hashes=[controller_state_hash(branch.controller)];start=perf_counter();stop=None
    solve_candidate_step=candidate if candidate_fn is None else candidate_fn
    if raw_thresholds is not None and len(raw_thresholds)!=count:raise ValueError('raw guard schedule must cover proposal')
    for k in range(count):
        s=state(branch);now=float(branch.data.time)
        if raw_thresholds is not None and not fixed_yield:
            raw=np.asarray(raw_thresholds[k],float)
            guard='controller' if s.balances[0]<=raw[0] else 'human' if s.B_H<=raw[1] else None
            if guard is not None:
                stop=dict(time_s=now,index=k,guard=guard,provisional_settled_balances_J=s.balances,
                    raw_theta_J=raw,scope='known queued reserve packet and provisional settled prefix; no QP at this node')
                break
        if fixed_yield:
            d,*_=common._evaluate(s);requested=requested_yield_torque(branch.model,d,branch.arm)
            ctrl=None;actual=apply_torque_limits(requested,s.previous,branch.arm.torque_limit,np.array(common.config.limits.slew_Nm_s),.001)
            verified=truth.replay(s,actual);qp=dict(status='fixed_yield',delta_peak_Nm=0.,slack=[0.,0.])
        else:
            try:requested,ctrl=physical_nominal(branch,s,common)
            except RuntimeError as exc:return None,dict(stage='nominal_reference',time_s=now,reason=str(exc))
            nominal=apply_torque_limits(requested,s.previous,branch.arm.torque_limit,np.array(common.config.limits.slew_Nm_s),.001)
            if zero_only:
                center=predictor.replay(s,nominal)
                _,upper,_=predictor.local_power_rows(s,nominal,theta[k])
                active_field=config.force_field.enabled and predictor.field_at(s,center)['active']
                if not center.accepted or np.any(upper<-1e-8) or active_field:
                    return None,dict(stage='long_queue_needs_short',time_s=now,
                        reason='zero optimum not established; replan at unchanged actual source')
            verified,qp,reason=solve_candidate_step(branch,s,nominal,base,theta[k],predictor,truth)
            if reason:return None,dict(stage='candidate',time_s=now,reason=reason,qp=qp)
            actual=np.asarray(qp['torque_Nm'])
        if not verified.accepted:return None,dict(stage='prefix_truth',time_s=now,reasons=verified.reasons)
        if ctrl is not None:ctrl.filter_intervened=bool(np.max(abs(actual-requested))>1e-10)
        advance_private(branch,actual,verified,ctrl)
        row=dict(t_s=now,phase=float(branch.controller.circle_phase),force_target_N=None if fixed_yield else float(branch.controller._force_desired(now)),
            reference_x=None if fixed_yield else branch.controller.x_d.copy(),requested_Nm=requested,
            qp=qp,qp_delta_peak_Nm=float(qp.get('delta_peak_Nm',0.)),qp_status=qp['status'],
            qp_slack=qp.get('slack',qp.get('sigma',[0.,0.])),native_prefix_valid=True)
        rows.append(row);commands.append(actual);hashes.append(controller_state_hash(branch.controller))
    return dict(branch=branch,commands=np.asarray(commands).reshape(-1,7),rows=rows,controller_hashes=hashes,seconds=perf_counter()-start,stop_before_raw_guard=stop),None


class ContinuationCache:
    def __init__(self):self.values={};self.hits=0;self.misses=0;self.history=[]
    def build(self,sim,base,commands,config,*,reference='Track',candidate_rows=None):
        s=state(sim);queue=np.asarray(commands,float).reshape(-1,7)
        records=tuple(canonical(row['qp']['objective']) for row in candidate_rows) if config.force_field.enabled and candidate_rows is not None else ()
        key=(snapshot_signature(s),controller_state_hash(sim.controller),base.fingerprint(),
             hashlib.sha256(queue.tobytes()).hexdigest(),repr(config),reference,digest(records))
        if key in self.values:self.hits+=1;return self.values[key]
        self.misses+=1;started=perf_counter()
        # Replay prefix only once to locate its terminal source. Its actual
        # commands may contain QP corrections; no ideal state is imposed.
        track_floor_disabled=reference=='Track' and config.Track_force_low_N is None
        replay=FastReplay(sim,hand=base,sim_truth=True,
            limits=configured_fast_limits(config,force_low_N=None if track_floor_disabled else 0.))
        source=s
        for tau in queue:
            r=replay.replay(source,tau)
            if not r.accepted:return None,dict(stage='queued_prefix',reasons=r.reasons)
            b=r.trace['balances'][-1];source=FastSnapshot(r.final_state,float(b[0]+source.E_min),float(b[1]),source.E_min,source.E_cap,source.H_cap,r.trace['tau_a'][-1],source.controller_accounting,source.gravity_reference_z)
        from .verified_brake_candidates import brake_candidate_configs
        t=float(sim.data.time)+len(queue)*.001
        trials=[]
        configurations=brake_candidate_configs(BrakeConfig(yield_duration_s=config.yield_s,strategy=config.brake_strategy,
            limits=configured_fast_limits(config)),
            getattr(config,'brake_durations_s',(.08,)),fast_period_s=sim.timing.control_period)
        for brake_config in configurations:
            failure=None
            if getattr(config,'include_yield_followup',True):
                # Legacy default: the same selected duration is used for the
                # preview, conditional hand timing and full original gate.
                entry=t+brake_config.initial_delay_steps*sim.timing.control_period+brake_config.brake_duration_s
                last_end=max([episode.end for episode in base.episodes],default=-1e6)
                up_start=max(entry+.5,last_end+.2)
                preview_duration=max(.501,np.ceil((up_start-entry+.001)/.001)*.001)
                preview=CommonBrakeRollout(sim,hand=base,config=replace(brake_config,yield_duration_s=preview_duration))
                plan=preview.plan(AugmentedBrakeState(source,t,task_mode=reference,task_phase_rad=float(sim.controller.circle_phase)))
                if not plan.feasible:failure=dict(stage='pre_continued_push_brake',first_failure=plan.first_failure)
                elif up_start+.75>entry+config.yield_s+1e-8:
                    failure=dict(stage='continued_push_outside_horizon',up_start_s=up_start,entry_s=entry)
                if failure is None:
                    j=int(np.argmin(abs(plan.trace['t']-up_start)));point=plan.trace['human_point'][j]
                    up=SmoothHandAnchor(QuinticAnchor(point+[0,0,.005],point+[0,0,config.continued_push_final_m],up_start+.3,.2),40.,5.,start=up_start,ramp=.15,hold=.45)
                    program=base.with_episode(up)
            else:
                # Opt-in independent rounds: no additional human onset is
                # synthesized inside Yield. The preview only located that
                # optional anchor; the complete native common-policy gate
                # below remains mandatory, including its full Yield horizon.
                up=None;program=base
            if failure is None:
                common=CommonBrakeRollout(sim,hand=program,config=brake_config)
                # None is an explicit Track-policy revision, including empty
                # prefixes: bind its omitted force row into the route identity.
                # Brake/Yield (and Recover capture) keep their original limits.
                prefix_replay=(FastReplay(sim,hand=program,sim_truth=True,
                    limits=replace(common.config.limits,force_low_N=None))
                    if track_floor_disabled else None)
                identity=RouteIdentity.capture(common,hand_trace_id=program.fingerprint(),reference_id=reference+'-'+key[1],pending_id=key[3],prefix_replay=prefix_replay)
                cert=certify_route(common,s,queue,identity=identity,prefix_phase='Recover' if reference=='Recover' else 'Track',prefix_replay=prefix_replay,ledger_independent_policy=True,objective_records=records)
                if not cert.feasible:failure=dict(stage='joint_prefix_termination',first_failure=cert.first_failure)
            trials.append(dict(brake_duration_s=brake_config.brake_duration_s,brake_strategy=brake_config.strategy,
                accepted=failure is None,first_failure=failure))
            if failure is not None:continue
            self.history.append(dict(time_s=float(sim.data.time),snapshot_sha256=key[0],queued_steps=len(queue),
                reference=reference,selected_duration_s=brake_config.brake_duration_s,brake_strategy=brake_config.strategy,
                configuration_sha256=cert.identity.configuration_sha256,trials=trials))
            result=(dict(cert=cert,program=program,up_episode=up,seconds=perf_counter()-started,
                selected_brake_duration_s=brake_config.brake_duration_s,brake_candidate_trials=trials),None)
            self.values[key]=result
            # Bound only cached certificates; compact trial outcomes remain logged.
            if len(self.values)>3:self.values.pop(next(iter(self.values)))
            return result
        self.history.append(dict(time_s=float(sim.data.time),snapshot_sha256=key[0],queued_steps=len(queue),
            reference=reference,selected_duration_s=None,brake_strategy=config.brake_strategy,trials=trials))
        if len(trials)==1:return None,trials[0]['first_failure']
        return None,dict(stage='joint_brake_candidate_search_exhausted',trials=trials,
            first_failure=trials[0]['first_failure'])


def activate_hand(sim,program):
    sim.power_observer.known_hand=program;sim.power_observer.human.force_fn=program


def require_preflight(pre,count):
    if pre.count!=count or pre.manager.failure or any(r.get('failure') for r in pre.rows):
        raise RuntimeError('supervisor preflight did not admit complete dispatch: '+str(
            pre.manager.failure or [r.get('failure') for r in pre.rows if r.get('failure')] or 'short prefix'))


def suffix_chunk(sim,manager,cert,cursor,count):
    from .demo_supervision import preflight_block,route_ref,route_verifier
    now=float(sim.data.time);count=min(count,len(cert.commands)-cursor)
    pre=preflight_block(manager,cert,cursor,count,first_tick_done=True)
    require_preflight(pre,count)
    result=batch_commit(sim,cert,cursor,count,policy_modes=pre.policy_modes,
        pending_commands=cert.commands[cursor:cursor+count])
    for r in pre.rows:r.update(phase=float(sim.controller.circle_phase),qp_delta_peak_Nm=0.,qp_status='not_run',reference_x=None,force_target_N=None)
    cursor+=count;manager=pre.manager
    ref=route_ref(cert,cursor,float(sim.data.time),'suffix-successor') if cursor<len(cert.commands) else None
    if ref is not None:
        manager.install_continuation(ref,float(sim.data.time),snapshot_signature(state(sim)),route_verifier)
    last=cert.step(cursor-1,cert.snapshots[cursor-1],cert.identity)
    return manager,cursor,pre.rows,result,last,ref


def capture_yield_entries(cert,committed,base,entries,out):
    """Retain actual strict-entry proof for an isolated posthoc input comparison."""
    for row in committed:
        kind=row['mode']
        if kind not in ('Yield','TerminalYield') or kind in entries:continue
        index=row['index']
        if cert.phases[index]!='Yield' or index!=cert.phases.index('Yield'):continue
        snapshot=cert.snapshots[index]
        entries[kind]=(cert,index,base)
        np.savez_compressed(out/('entry_'+kind+'.npz'),state=snapshot.state,previous=snapshot.previous,
            E_c=snapshot.E_c,B_H=snapshot.B_H,E_min=snapshot.E_min,E_cap=snapshot.E_cap,H_cap=snapshot.H_cap)
        write(out/('entry_'+kind+'.json'),dict(time_s=float(snapshot.state[0]),
            snapshot_sha256=snapshot_signature(snapshot),without_secondary=base.to_dict(),
            actual_program=cert._common.hand.to_dict(),scope='actual fixed-piY entry; independent counterfactual is not a second main trajectory'))


def make_episode(sim,name,config):
    d=mujoco.MjData(sim.model);restore_state(sim.model,d,state(sim).state);mujoco.mj_step1(sim.model,d)
    p,v,*_=HumanPort(sim.model).sample(d,np.zeros(3));direction=v/np.linalg.norm(v);t=float(d.time)
    K,D={'weak':(4.,.5),'medium':(24.,3.),'strong':(40.,5.)}[name]
    offset=config.strong_offset_m if name=='strong' else config.weak_medium_offset_m
    anchor=QuinticAnchor(p-offset*direction,p-offset*direction,t,.4)
    ramp=config.strong_ramp_s if name=='strong' else .1;hold=.8 if name=='strong' else .4
    return SmoothHandAnchor(anchor,K,D,start=t,ramp=ramp,hold=hold),dict(name=name,time_s=t,end_s=t+2*ramp+hold,point=p,velocity=v,K=K,D=D,ramp_s=ramp,hold_s=hold,anchor=anchor.initial)


def initialize(config):
    if config.circle_scale == 1.:
        source,snapshot,_=prepare_entry()
    else:
        from .stage8_circle import prepare_enlarged_entry
        source,snapshot,_=prepare_enlarged_entry(config.circle_scale)
    sim=snapshot.fork(source);sim.data.qfrc_actuator[:]=snapshot.previous
    program=CompositeHand(())
    paid=PaidRecovery(PaidConfig(transfer_rate_J_s=config.transfer_rate_J_s,target_B_H_J=config.B_target_J,
        no_contact_dwell_s=config.no_contact_dwell_s,max_contact_gap_s=.0003,eta_E_J=config.eta_E_J,eta_H_J=config.eta_H_J))
    obs=RuntimeContactLedger(sim,LedgerConfig(1.+config.b_E0_J,1.,config.B_H0_J,controller_energy_cap(config),config.H_cap_J,
        config.controller_accounting,config.gravity_reference_z),paid,program)
    sim.power_observer=obs;sim.disturbance=obs.human.apply
    return sim,program


def run(out,config=DemoConfig(),*,stop_after_recovery=False):
    from .demo_supervision import preflight_block,route_ref,route_verifier
    out=Path(out);out.mkdir(parents=True,exist_ok=False);started=perf_counter();sim,base=initialize(config)
    t0=float(sim.data.time);initial=state(sim);initial_phase=float(sim.controller.circle_phase)
    (out/'runner_source.py').write_bytes(Path(__file__).read_bytes())
    write(out/'source_hashes.json',{p.name:hashlib.sha256(p.read_bytes()).hexdigest() for p in Path(__file__).parent.glob('demo_*.py') }|{Path(__file__).name:hashlib.sha256(Path(__file__).read_bytes()).hexdigest()})
    HybridSnapshot.capture(sim,initial.E_c,initial.previous,np.zeros(sim.model.nv)).save(out/'initial.npz',B_H=initial.B_H)
    if config.b_E_cap_J is not None:
        write(out/'admission_energy.json',dict(initial_b_E_J=float(initial.balances[0]),
            initial_B_H_J=initial.B_H,E_min_J=initial.E_min,E_c_J=initial.E_c,
            available_controller_capacity_J=initial.E_cap-initial.E_min,E_cap_J=initial.E_cap,
            H_cap_J=initial.H_cap,initial_snapshot_sha256=snapshot_signature(initial),
            initial_energy_not_capacity=initial.E_c==1.+config.b_E0_J,
            scope='actual mission admission after controlled entry; capacity is an upper bound, never an initial deposit'))
    write(out/'config.json',dict(config=asdict(config),source_base_commit='a36032b53ac404fe3662c56741aa28010867140f',
        initial_time_s=t0,circle=asdict(sim.controller.circle),reference_origin_m=sim.controller.x_ref,
        normal_predictor_solref_s=.021,plant_solref_s=.020,initialization='explicit budget at actual audited on-cycle snapshot; no in-run assignments'))
    manager=RecoverySupervisor(SupervisorConfig(eta_E_J=config.eta_E_J,eta_H_J=config.eta_H_J,
        gamma_E_J_s=config.gamma_E_J_s,gamma_H_J_s=config.gamma_H_J_s,yield_power_tolerance_W=1e-7),event_prefix='continuous')
    cache=ContinuationCache();built,failure=cache.build(sim,base,np.empty((0,7)),config)
    if failure:write(out/'first_failure.json',failure);return dict(passed=False,first_failure=failure)
    cert=built['cert'];activate_hand(sim,built['program']);cursor=0
    R=cert.remaining_reserves(0);ref=route_ref(cert,0,t0,'initial')
    manager.initialize(t0,ReserveMessage(0,t0,t0,t0,*R,ref.identifier),ref,snapshot_signature(initial),route_verifier)
    manager.note_slow_sample(t0)
    rows=[];blocks=[];inputs=[];attempts=[];episode_index=0;last=None;recoveries=0;paid_jumps=[];failure=None;last_checkpoint=t0
    recovery=None;funding_audits=[];last_rec_row=None;short_contact_programs=set();yield_entries={}
    schedule=[('weak',t0+config.weak_start_s),('medium',t0+config.medium_start_s),('strong',t0+config.strong_start_s)]
    try:
        while float(sim.data.time)-t0<config.maximum_s:
            now=float(sim.data.time);s=state(sim);obs=sim.power_observer
            if recovery is None and manager.mode==Mode.TRACK and episode_index<len(schedule) and now>=schedule[episode_index][1]-1e-9:
                hand,record=make_episode(sim,schedule[episode_index][0],config);base=base.with_episode(hand);inputs.append(record);episode_index+=1
                fresh,failure=cache.build(sim,base,np.empty((0,7)),config)
                if failure:break
                cert=fresh['cert'];cursor=0;activate_hand(sim,fresh['program'])
                ref=route_ref(cert,0,now,'input-revision')
                if not manager.install_continuation(ref,now,snapshot_signature(s),route_verifier):failure='input_continuation_install';break
            obs.sample_contact(now)
            if manager.terminal_latched:
                obs.paid.step(now,Mode.TERMINAL_YIELD,True,obs.ledger,snapshot_signature(s))
            # Payments occur before this tick's actual guard. A plan compiled on an
            # already-guarded tick has one explicitly queued piY step before payment.
            if recovery is not None and now>recovery['created_s']+1e-9 and manager.mode==Mode.YIELD:
                from .demo_recovery import funding_budget,transfer_admission
                budget=funding_budget(cert,cursor,s,now)
                td=obs.paid.step(now,manager.mode,manager.terminal_latched,obs.ledger,snapshot_signature(s),budget,
                    lambda p:transfer_admission(p,cert,cursor,manager,config,diagnostics=funding_audits))
                if td.full_funding_insufficient:
                    # Unissued connector commands are not a braking policy. Replace
                    # them by a fresh common termination from the unchanged state.
                    fresh,error=cache.build(sim,recovery['base'],np.empty((0,7)),config)
                    if error:failure=dict(stage='funding_termination_backup',detail=error);break
                    cert=fresh['cert'];cursor=0;activate_hand(sim,fresh['program'])
                    ref=route_ref(cert,0,now,'funding-terminal-common')
                    manager.install_continuation(ref,now,snapshot_signature(s),route_verifier)
                    manager.terminal_funding_failure(now,snapshot_signature(s),ref,route_verifier,direct_yield=False)
                    attempts.append(dict(time_s=now,reason='whole_refill_recover_funding_insufficient',budget=asdict(budget)))
                    recovery=None
                elif td.verification is not None and td.full_funding_verified:
                    before=s;cert=td.verification.continuation;cursor=0;s=state(sim)
                    ref=route_ref(cert,0,now,'post-paid-route')
                    if not manager.install_continuation(ref,now,snapshot_signature(s),route_verifier):failure='post_paid_install';break
                    if td.amount_J:
                        paid_jumps.append(dict(time_s=now,delta_J=td.amount_J,before_J=before.balances,after_J=s.balances,
                            contact_active=obs.paid.contact.contact_active,sum_error_J=float(s.balances.sum()-before.balances.sum()),mode=manager.mode.value))
                    recovery['target_ready']=td.recover_ready;recovery['whole_funded']=td.full_funding_verified
            # Actual current-state guards run before any new QP/prefix proposal.
            if manager.slow_due(now):
                order=manager.reserve.order+1+len(manager._queue);R=cert.remaining_reserves(cursor)
                delay=.002+.001*(order%2)
                manager.schedule_reserve(ReserveMessage(order,now,now,now+delay,*R,ref.identifier),now);manager.note_slow_sample(now)
            maxp=0. if last is None else float(last.trace['pH'].max())
            decision=manager.fast_tick(now,SettledBalances(now,*s.balances,maxp),snapshot_signature(s),route_verifier)
            if decision.failure:failure=decision.failure;break
            if (recovery is None and manager.mode==Mode.YIELD and obs.paid.contact.dwell_ready
                and all(ep.end<=now+1e-9 for ep in obs.known_hand.episodes)):
                from .demo_recovery import prepare_recovery
                # The reactive continued-push episode is now REAL past history.
                base=obs.known_hand
                prepared,error=prepare_recovery(sim,base,manager,config,cache)
                if error:failure=dict(stage='recovery_prepare',detail=error);break
                recovery=dict(prepared=prepared,base=base,created_s=now,consumed=0,target_ready=False,whole_funded=False,started=False,handoff=False)
                cert=prepared['cert'];cursor=0;activate_hand(sim,prepared['program'])
                ref=route_ref(cert,0,now,'paid-recover-plan')
                if not manager.install_continuation(ref,now,snapshot_signature(s),route_verifier):failure='recovery_plan_install';break
                write(out/f'recovery_plan_{recoveries}.json',{k:v for k,v in prepared['detail'].items() if k not in ('planned_native_log','controller_hashes')})
                np.savez_compressed(out/f'recovery_planned_{recoveries}.npz',**prepared['detail']['planned_native_log'])
            if recovery is not None:
                detail=recovery['prepared']['detail'];consumed=recovery['consumed']
                if manager.mode==Mode.YIELD and consumed>=detail['wait_steps']:
                    manager.begin_recover(now,snapshot_signature(s),obs.paid.contact,obs.paid.contact.dwell_ready,
                        recovery['target_ready'],recovery['whole_funded'],ref,route_verifier)
                    if manager.mode!=Mode.RECOVER:failure='actual_paid_target_or_dwell_did_not_admit_Recover';break
                    d,*_=cert._common._evaluate(s)
                    sim.controller=RecoverCircularForceController.from_controller(sim.controller,d,
                        config=RefConfig(**detail.get('reference_config',
                            dict(connector_duration_s=1.2,force_ramp_s=1.2))))
                    recovery['started']=True
                if manager.mode==Mode.RECOVER and last_rec_row is not None and last_rec_row.get('handoff_window_ready') and not recovery['handoff']:
                    manager.complete_recover(now,snapshot_signature(s),True,ref,route_verifier)
                    if manager.mode!=Mode.TRACK:failure='measured_recovery_handoff_not_admitted';break
                    recovery['handoff']=True;recoveries+=1
                if manager.mode not in (Mode.YIELD,Mode.RECOVER,Mode.TRACK):
                    # Raw guard aborts the connector before new reference work.
                    fresh,error=cache.build(sim,recovery['base'],np.empty((0,7)),config)
                    if error:failure=dict(stage='recovery_guard_backup',detail=error);break
                    cert=fresh['cert'];cursor=0;activate_hand(sim,fresh['program']);recovery=None
                    ref=route_ref(cert,0,now,'recovery-guard-backup');manager.install_continuation(ref,now,snapshot_signature(s),route_verifier)
                else:
                    remaining=detail['planned_steps']-consumed
                    N=min(100,remaining)
                    if manager.mode==Mode.YIELD:N=min(N,1 if consumed==0 else 10,detail['wait_steps']-consumed)
                    if N<=0:failure='empty_recovery_queue_before_target';break
                    pre=preflight_block(manager,cert,cursor,N,first_tick_done=True)
                    require_preflight(pre,N)
                    modes=pre.policy_modes
                    # Nominal zero correction is checked against the ACTUAL bounded
                    # threshold stream before dispatch, not assumed from stability.
                    predictor=Predictor(sim,hand=obs.known_hand,normal_time_scale=1.05,limits=cert._prefix_replay.limits,config=config)
                    if manager.mode!=Mode.YIELD:
                        for k in range(N):
                            if modes[k] not in ('nominal','candidate'):continue
                            sp=cert.snapshots[cursor+k];tau=cert.commands[cursor+k]
                            pred=predictor.replay(sp,tau);_,upper,_=predictor.local_power_rows(sp,tau,np.array(pre.rows[k]['theta_qp_J']))
                            if not pred.accepted or np.any(upper<-1e-8):failure=dict(stage='recovery_nominal_QP_row',time_s=now+.001*k,reasons=pred.reasons,upper=upper);break
                    if failure:break
                    result=batch_commit(sim,cert,cursor,N,policy_modes=modes,pending_commands=cert.commands[cursor:cursor+N])
                    for k in range(N):
                        r=dict(detail['rows'][consumed+k]);r.update(pre.rows[k]);r.update(qp_status='not_run' if modes[k]=='fixed_yield' else 'solved_nominal',qp_delta_peak_Nm=0.,qp_slack=[0.,0.])
                        r['force_target_N']=r.get('target_force_N');rows.append(r)
                    last_rec_row=detail['rows'][consumed+N-1]
                    recovery['consumed']+=N;manager=pre.manager;cursor+=N
                    last=cert.step(cursor-1,cert.snapshots[cursor-1],cert.identity)
                    blocks.append(dict(start_s=now,steps=N,kind='paid_recovery',runtime=result.seconds))
                    ref=route_ref(cert,cursor,float(sim.data.time),'recovery-successor')
                    manager.install_continuation(ref,float(sim.data.time),snapshot_signature(state(sim)),route_verifier)
                    if recovery['consumed']>=detail['planned_steps']:
                        if not recovery['handoff']:failure='recovery_prefix_ended_without_measured_Track';break
                        base=recovery['base'];recovery=None;last_rec_row=None
                        if stop_after_recovery:break
                    write(out/'checkpoint.json',dict(time_s=float(sim.data.time),mode=manager.mode.value,
                        balances_J=state(sim).balances,accepted_blocks=len(blocks),raw_saved_through_s=last_checkpoint,
                        status='running_verified_prefix; full native checkpoint every 5 simulated seconds'))
                    if float(sim.data.time)-last_checkpoint>=config.raw_checkpoint_period_s-1e-9:
                        np.savez_compressed(out/'physical_log.npz',**sim.power_observer.arrays())
                        write(out/'ticks.json',rows);write(out/'events.json',manager.events)
                        write(out/'attempts.json',attempts);write(out/'inputs.json',inputs);write(out/'transfers.json',paid_jumps)
                        write(out/'checkpoint.json',dict(time_s=float(sim.data.time),mode=manager.mode.value,
                            balances_J=state(sim).balances,accepted_blocks=len(blocks),status='running_verified_recovery_prefix'))
                        last_checkpoint=float(sim.data.time)
                    continue
            if manager.mode in (Mode.TRACK,Mode.RECOVER):
                active=base.contact_active(now)
                contact_key=base.fingerprint()
                N=config.active_block_steps if active and contact_key in short_contact_programs else config.nominal_block_steps
                if active:
                    end=min(ep.end for ep in base.episodes if ep.start-1e-9<=now<=ep.end+1e-9)
                    N=min(N,max(1,round((end-now)/.001)))
                if not active and episode_index<len(schedule):N=min(N,max(1,round((schedule[episode_index][1]-now)/.001)))
                if active and N<=config.active_block_steps:
                    elapsed_ticks=round((now-t0)/.001)
                    N=min(N,10-elapsed_ticks%10)
                N=max(1,N)
                for retry in range(3):
                    N=aligned_short_count(now,t0,N,config)
                    theta,raw_schedule=shape_schedule(manager,now,N,config,with_raw=True)
                    planned,error=plan_prefix(sim,base,N,theta,config,mode=manager.mode,zero_only=N>config.active_block_steps,raw_thresholds=raw_schedule)
                    if error and error.get('stage')=='long_queue_needs_short':
                        attempts.append(dict(time_s=now,N=N,reason='shorten_nonzero_long_queue',detail=error))
                        if active:short_contact_programs.add(contact_key)
                        N=config.active_block_steps if active or N<=100 else 100;continue
                    if error:failure=error;break
                    if planned.get('stop_before_raw_guard') is not None:
                        stop=planned['stop_before_raw_guard'];actual_count=len(planned['commands'])
                        attempts.append(dict(time_s=now,N=N,accepted_uncommitted_steps=actual_count,
                            reason='stop_uncommitted_before_raw_guard',detail=stop))
                        if not actual_count:
                            failure=dict(stage='source_raw_guard_not_dispatched',detail=stop);break
                        N=actual_count;theta=theta[:N]
                    built,error=cache.build(sim,base,planned['commands'],config,reference=manager.mode.value,candidate_rows=planned['rows'])
                    if error and N>config.active_block_steps:
                        attempts.append(dict(time_s=now,N=N,reason='shorten_uncommitted_joint_prefix',detail=error))
                        N=100 if N>100 else config.active_block_steps;continue
                    if error:failure=error;break
                    proposed=built['cert']
                    pre=preflight_block(manager,proposed,0,N,first_tick_done=True)
                    require_preflight(pre,N)
                    # Long nominal blocks may only remain nominal with no guard;
                    # otherwise replan a short ready queue before committing it.
                    mismatch=False
                    for k,row in enumerate(pre.rows):
                        if pre.policy_modes[k] in ('nominal','candidate'):
                            old=theta[k];new=np.array(row['theta_qp_J'])
                            if planned['rows'][k]['qp_delta_peak_Nm']>1e-8 and np.max(abs(old-new))>1e-10:
                                mismatch=True;break
                    if N>config.active_block_steps and (pre.first_guard_index is not None or mismatch):
                        attempts.append(dict(time_s=now,N=N,reason='shorten_before_queue_commit'));N=100 if N>100 else config.active_block_steps;continue
                    if mismatch:failure=dict(stage='queued_QP_shape_inconsistency',time_s=now);break
                    # Recheck exact zero-optimum rows with the ACTUAL preflight theta.
                    predictor=Predictor(sim,hand=built['program'],normal_time_scale=1.05,config=config,limits=proposed._prefix_replay.limits)
                    for k,r in enumerate(planned['rows']):
                        if r['qp_delta_peak_Nm']>1e-8 or pre.policy_modes[k]=='pending':continue
                        sp=proposed.snapshots[k];tau=proposed.commands[k]
                        pred=predictor.replay(sp,tau);_,upper,_=predictor.local_power_rows(sp,tau,np.array(pre.rows[k]['theta_qp_J']))
                        if not pred.accepted or np.any(upper<-1e-8):failure=dict(stage='nominal_zero_optimum_failed',time_s=now+.001*k,reasons=pred.reasons,soft_upper=upper);break
                    break
                if failure:
                    # A rejected proposal does not erase the still-valid joint
                    # continuation at the unchanged actual source state.
                    attempts.append(dict(time_s=now,reason='proposal_rejected_stored_fallback',detail=failure))
                    fault=failure.get('reason') if isinstance(failure,dict) else None
                    manager.candidate_fault(fault if fault in manager.FAULTS else 'qp_solved_rejected',now,snapshot_signature(s),route_verifier)
                    if manager.failure:break
                    failure=None
                    manager,cursor,committed,result,last,ref=suffix_chunk(sim,manager,cert,cursor,100)
                    capture_yield_entries(cert,committed,base,yield_entries,out)
                    rows.extend(committed);blocks.append(dict(start_s=now,steps=result.fast_steps,kind='rejected_proposal_fallback',runtime=result.seconds))
                    continue
                activate_hand(sim,built['program']);cert=proposed;cursor=0
                # Policy modes distinguish commands computed while Track from an
                # unavoidable ready queue after a raw guard. No new QP in Brake.
                modes=['candidate' if r['qp_delta_peak_Nm']>1e-8 else 'nominal' for r in planned['rows']]
                if pre.first_guard_index is not None:
                    modes[pre.first_guard_index:]=['pending']*(N-pre.first_guard_index)
                result=batch_commit(sim,cert,0,N,policy_modes=modes,pending_commands=cert.commands[:N])
                blocks.append(dict(start_s=now,steps=N,planning_s=planned['seconds'],tail_s=built['seconds'],runtime=result.seconds))
                manager=pre.manager;cursor=N;last=cert.step(N-1,cert.snapshots[N-1],cert.identity)
                for k,r in enumerate(planned['rows']):
                    r.update(pre.rows[k]);r['pending_command']=modes[k]=='pending'
                    if modes[k]=='pending':r['phase']=float(sim.controller.circle_phase);r['reference_x']=None;r['force_target_N']=None
                    rows.append(r)
                ref=route_ref(cert,cursor,float(sim.data.time),'accepted-successor')
                if not manager.install_continuation(ref,float(sim.data.time),snapshot_signature(state(sim)),route_verifier):failure='successor_install';break
            else:
                # Brake and fixed Yield use the already verified same-input suffix.
                remaining=len(cert.commands)-cursor
                if not remaining:failure='finite_termination_horizon_ended';break
                N=min(100,remaining)
                manager,cursor,committed,result,last,ref=suffix_chunk(sim,manager,cert,cursor,N)
                capture_yield_entries(cert,committed,base,yield_entries,out)
                rows.extend(committed)
                blocks.append(dict(start_s=now,steps=N,runtime=result.seconds))
                if manager.terminal_latched and cursor==len(cert.commands):break
            if len(blocks)%10==0:
                print('BLOCK',len(blocks),float(sim.data.time)-t0,manager.mode.value,state(sim).balances.tolist(),flush=True)
            write(out/'checkpoint.json',dict(time_s=float(sim.data.time),mode=manager.mode.value,
                balances_J=state(sim).balances,accepted_blocks=len(blocks),raw_saved_through_s=last_checkpoint,
                status='running_verified_prefix; full native checkpoint every 5 simulated seconds'))
            if float(sim.data.time)-last_checkpoint>=config.raw_checkpoint_period_s-1e-9:
                np.savez_compressed(out/'physical_log.npz',**sim.power_observer.arrays())
                write(out/'ticks.json',rows);write(out/'events.json',manager.events)
                write(out/'attempts.json',attempts);write(out/'inputs.json',inputs);write(out/'transfers.json',paid_jumps)
                write(out/'checkpoint.json',dict(time_s=float(sim.data.time),mode=manager.mode.value,
                    balances_J=state(sim).balances,accepted_blocks=len(blocks),status='running_verified_prefix'))
                last_checkpoint=float(sim.data.time)
    except Exception as exc:
        failure=dict(stage='runner_exception_after_last_committed_prefix',exception=type(exc).__name__,
            reason=str(exc),time_s=float(sim.data.time),logged_fast_steps=len(rows))
        write(out/'runner_exception.json',failure)
    arrays=sim.power_observer.arrays();np.savez_compressed(out/'physical_log.npz',**arrays)
    write(out/'ticks.json',rows);write(out/'events.json',manager.events);write(out/'blocks.json',blocks)
    write(out/'inputs.json',inputs);write(out/'attempts.json',attempts);write(out/'transfers.json',paid_jumps)
    write(out/'funding_audits.json',funding_audits)
    write(out/'brake_search.json',cache.history)
    if not rows:
        summary=dict(passed=False,complete_continuous_pass=False,prefix_verified=False,
            first_failure=failure or dict(stage='no_applied_steps'),
            initial_time_s=t0,end_time_s=float(sim.data.time),duration_s=0.,
            final_mode=manager.mode.value,initial_balances_J=initial.balances,
            final_balances_J=state(sim).balances,actual_fast_steps=0,actual_native_rows=0,
            wall_seconds=perf_counter()-started,scope='stopped before the first actual demo step')
        write(out/'summary.json',summary)
        write(out/'checkpoint.json',dict(status='stopped_not_complete',**summary))
        return summary
    summary=dict(passed=failure is None,first_failure=failure,complete_continuous_pass=False,
        source_base_commit='a36032b53ac404fe3662c56741aa28010867140f',initial_time_s=t0,
        end_time_s=float(sim.data.time),duration_s=float(sim.data.time)-t0,final_mode=manager.mode.value,
        terminal_latched=manager.terminal_latched,latch_time_s=manager.terminal_latch_time,
        initial_balances_J=initial.balances,final_balances_J=state(sim).balances,
        minimum_balances_J=[float(arrays['b_E'].min()),float(arrays['B_H'].min())],
        controller_work_J=sim.power_observer.ledger.work_a,human_work_J=sim.power_observer.ledger.work_h,
        paid_J=sim.power_observer.ledger.refill,controller_spill_J=sim.power_observer.ledger.spill_E,
        ledger_closure_J=sim.power_observer.ledger.closure(),recoveries=recoveries,
        cache_hits=cache.hits,cache_misses=cache.misses,wall_seconds=perf_counter()-started,
        no_in_run_assignments=True,scope='single continuous actual native trajectory; offline exact-prefix verification, not realtime')
    mode=np.repeat(np.array([r['mode'] for r in rows]),4)
    aligned=len(mode)==len(arrays['t'])
    if not aligned:
        failure=dict(stage='tick_native_record_alignment',native_rows=len(arrays['t']),tick_rows=len(rows),previous_failure=failure)
        summary['first_failure']=failure
        mode=np.r_[mode[:len(arrays['t'])],np.full(max(0,len(arrays['t'])-len(mode)),'Unrecorded')]
    yi=np.isin(mode,['Yield','TerminalYield']);track=mode=='Track'
    summary.update(max_positive_Yield_power_W=float(max(0.,arrays['p_H'][yi].max())) if yi.any() else None,
        positive_Yield_work_J=float(np.maximum(arrays['p_H'][yi],0).sum()*.00025),
        ledger_closure_max_J=float(abs(arrays['ledger_error']).max()),human_spill_J=sim.power_observer.ledger.spill_H,
        actual_native_rows=len(arrays['t']),actual_fast_steps=len(rows))
    checks=dict(actual_tick_native_alignment=aligned,physical_channels_finite=all(np.isfinite(arrays[k]).all() for k in ('q','qvel','tau_a','P_a','p_H','b_E','B_H','task_force','ledger_error')),no_actual_floor_crossing=bool(arrays['b_E'].min()>=0 and arrays['B_H'].min()>=0),
        ledger_work_and_jump_closure=summary['ledger_closure_max_J']<=1e-10,
        Track_force_hard_band=bool(not track.any() or (force_lower_satisfied(arrays['task_force'][track,2],config.Track_force_low_N) and np.all(arrays['task_force'][track,2]<=15.+1e-7))),
        no_unverified_dissipation_credits=not np.any(arrays['c_T']) and not np.any(arrays['c_R']),
        no_paid_transfer_in_contact=all(not p['contact_active'] and p['mode']=='Yield' for p in paid_jumps),
        paid_jump_conservation=all(abs(p['sum_error_J'])<=1e-12 for p in paid_jumps),
        strict_Yield_power=bool(yi.any() and summary['max_positive_Yield_power_W']<=1e-7))
    episodes={}
    for item in inputs:
        duration=item.get('end_s',item['time_s']+(1. if item['name']=='strong' else .6))-item['time_s']
        selected=[r for r in rows if item['time_s']-1e-9<=r['t_s']<item['time_s']+duration-1e-9]
        active=[r for r in selected if r['mode']=='Track' and r.get('qp_delta_peak_Nm',0.)>config.intervention_epsilon_Nm]
        episodes[item['name']]=dict(start_s=item['time_s'],end_s=item['time_s']+duration,
            correction_steps=len(active),peak_correction_Nm=max([r.get('qp_delta_peak_Nm',0.) for r in selected],default=0.),
            modes=sorted(set(r['mode'] for r in selected)),corrected_duration_s=.001*len(active))
    nominal=arrays['t']<t0+config.weak_start_s-1e-9
    center=sim.controller.x_ref[:2]-sim.controller.circle.radius_m*np.array([np.cos(sim.controller.circle.orientation_rad),np.sin(sim.controller.circle.orientation_rad)])
    if nominal.any():
        xy=arrays['task_point'][nominal,:2];angle=np.unwrap(np.arctan2(xy[:,1]-center[1],xy[:,0]-center[0]))
        measured_turns=float((angle[-1]-angle[0])/(2*np.pi))
    else:measured_turns=0.
    summary['pre_contact_measured_turns']=measured_turns;summary['episodes']=episodes
    guards=[e for e in manager.events if e['kind']=='human_guard_brake']
    strong=episodes.get('strong');human_guard=next((e for e in guards if strong and strong['start_s']<=e['time']<=strong['end_s']+.2),None)
    summary['strong_human_guard_time_s']=None if human_guard is None else human_guard['time']
    if human_guard:
        summary['strong_pre_guard_correction_steps']=sum(r['mode']=='Track' and r.get('qp_delta_peak_Nm',0.)>config.intervention_epsilon_Nm and strong['start_s']<=r['t_s']<human_guard['time'] for r in rows)
    full=dict(two_actual_nominal_turns=measured_turns>=1.98,
        weak_no_meaningful_correction='weak' in episodes and episodes['weak']['peak_correction_Nm']<=config.intervention_epsilon_Nm and episodes['weak']['modes']==['Track'],
        medium_visible_QP_and_Track='medium' in episodes and episodes['medium']['correction_steps']>=100 and episodes['medium']['modes']==['Track'],
        strong_QP_then_raw_H_guard=human_guard is not None and summary.get('strong_pre_guard_correction_steps',0)>=50,
        actual_paid_recovery=recoveries>=1 and sim.power_observer.ledger.refill>1e-6,
        raw_controller_reserve_termination=manager.terminal_latched and any(e['kind']=='controller_guard_terminal_latch' for e in manager.events),
        terminal_fixed_Yield=manager.mode==Mode.TERMINAL_YIELD,
        no_post_latch_transfer=manager.terminal_latch_time is None or not any(p['time_s']>=manager.terminal_latch_time-1e-9 for p in paid_jumps),
        no_post_latch_restart=manager.terminal_latch_time is None or all(r['mode'] in ('Brake','TerminalYield') for r in rows if r['t_s']>=manager.terminal_latch_time-1e-9))
    compliance={}
    for kind,(entry_cert,entry_cursor,without) in yield_entries.items():
        from .demo_yield_analysis import compare_yield_without_secondary
        begin=float(entry_cert.snapshots[entry_cursor].state[0])
        select=np.array([r['t_s']>=begin-1e-9 and r['mode']==kind for r in rows])
        candidates=np.flatnonzero(select)
        # Stop before any subsequent Recover/Track; the comparison contains
        # complete actual fixed-policy fast steps, never padded future states.
        horizon=0.
        if len(candidates):
            first=candidates[0];end=first
            while end<len(rows) and rows[end]['mode']==kind:end+=1
            horizon=min(config.yield_s,(end-first)*.001)
        try:
            metrics,counter=compare_yield_without_secondary(sim,entry_cert,entry_cursor,without,arrays,
                horizon_s=horizon,return_trace=True)
            np.savez_compressed(out/('counterfactual_'+kind+'.npz'),**counter)
            compliance[kind]=metrics
        except (ValueError,RuntimeError) as exc:
            compliance[kind]=dict(verified=False,first_failure=str(exc),horizon_s=horizon)
    write(out/'yield_compliance.json',compliance)
    summary['yield_compliance']=compliance
    # Declare a one-millimetre extra-displacement threshold, distinct from coast.
    full['ordinary_Yield_movable']=compliance.get('Yield',{}).get('actual_minus_without_secondary_peak_m',0.)>=.001
    full['terminal_Yield_movable']=compliance.get('TerminalYield',{}).get('actual_minus_without_secondary_peak_m',0.)>=.001
    summary['checks']=checks;summary['demo_checks']=full
    summary['prefix_verified']=all(v for k,v in checks.items() if k!='strict_Yield_power') and (not yi.any() or checks['strict_Yield_power'])
    summary['complete_continuous_pass']=failure is None and all(checks.values()) and all(full.values())
    summary['passed']=summary['complete_continuous_pass']
    write(out/'summary.json',summary)
    write(out/'checkpoint.json',dict(time_s=float(sim.data.time),mode=manager.mode.value,balances_J=state(sim).balances,
        raw_saved_through_s=float(sim.data.time),status='complete_finite_demo' if summary['passed'] else 'stopped_not_complete',
        complete_continuous_pass=summary['passed'],first_failure=failure))
    print(json.dumps(summary,default=lambda v:v.tolist() if hasattr(v,'tolist') else str(v)),flush=True)
    return summary


def main(argv=None):
    p=argparse.ArgumentParser(description=__doc__);p.add_argument('--out',type=Path,required=True)
    p.add_argument('--interaction-probe',action='store_true');p.add_argument('--nominal-only',type=float)
    a=p.parse_args(argv);config=DemoConfig()
    if a.interaction_probe:config=replace(config,weak_start_s=0.,medium_start_s=.8,strong_start_s=1.6,maximum_s=8.)
    if a.nominal_only is not None:config=replace(config,weak_start_s=1000.,medium_start_s=1001.,strong_start_s=1002.,maximum_s=a.nominal_only)
    d=run(a.out,config);return 0 if d['passed'] else 2


if __name__=='__main__':raise SystemExit(main())
