"""Independent finite Stage4A paid-refill/Recover fixtures, no multi-push clip.

python -m kuka_table_sim.recovery_study --out results/recovery-NEW
"""
import argparse
import copy
from dataclasses import asdict,dataclass,replace
import json
from pathlib import Path
from time import perf_counter

import mujoco
import numpy as np

from .common_brake import BrakeConfig,CommonBrakeRollout
from .compliant_yield import apply_torque_limits,requested_yield_torque
from .dual_candidate_study import write
from .dual_fast_step import FastLimits,FastReplay,FastSnapshot,snapshot_signature,execute_verified_candidate,model_signature
from .dual_ledger import DualLedgerObserver,LedgerConfig,KnownHumanForce
from .dual_supervisor import (DualSupervisor,SupervisorConfig,ReserveMessage,
    SettledBalances,ContinuationRef,ContinuationVerification,Mode,YieldEntryVerification)
from .energy_state import HybridSnapshot,controller_bytes,controller_from_bytes
from .oracle_physics import restore_state,HumanPort
from .paid_recovery import (PaidRecovery,RecoveryConfig as PaidConfig,FundingBudget,
    TransferVerification)
from .recover_reference import (RecoverCircularForceController,RecoveryConfig as ReferenceConfig,
    tcp_kinematics)
from .recovery_certificate import RouteIdentity,certify_route,rebase_certificate,ExactRecoveryCertificate
from .recovery_supervisor import RecoverySupervisor,RecoveryContinuationVerification
from .spring_hand import QuinticAnchor,SmoothHandAnchor
from .stage3_supervised_study import prepare_entry,make_hand,nominal_command,hand_signature,candidate

HANDOFF=dict(position_m=.005,velocity_m_s=.003,acceleration_m_s2=.01,force_N=.25,dwell_s=.1)


def current(sim):return FastSnapshot.capture(sim,sim.power_observer.ledger)


def physical_nominal(sim,snapshot,common):
    # Contact-entry connector acceleration must use current PREVIOUS ACTUAL
    # command, not an uninitialized MjData.qacc or a future nominal oracle.
    data,*_=common._evaluate(snapshot)
    controller=controller_from_bytes(controller_bytes(sim.controller),sim.model)
    return controller.compute(data),controller


def contact_active(hand,t):
    # Contact is a separately declared coupling branch, including its zero-force
    # ramp endpoints. Neither force magnitude nor port power defines clearance.
    return bool(hand.start-1e-10<=t<hand.start+2*hand.ramp+hand.hold-1e-10)


class ContactLedger(DualLedgerObserver):
    def __init__(self,sim,config,paid,hand,*,carry_previous_known=False):
        self.paid,self.known_hand=paid,hand
        previous=sim.data.qfrc_applied.copy()
        if np.any(previous) and not carry_previous_known:
            raise ValueError('explicit known previous human channel required')
        sim.data.qfrc_applied[:]=0
        try:channel=KnownHumanForce(sim,hand,body=hand.body,local=hand.local)
        finally:sim.data.qfrc_applied[:]=previous
        super().__init__(sim,config,human=channel)
    def sample_contact(self,t):
        if self.paid.contact is None or t-self.paid.contact.time_s>1e-10:
            return self.paid.observe_contact(t,contact_active(self.known_hand,t))
        return self.paid.contact
    def pre(self,sim,t):
        self.sample_contact(t);super().pre(sim,t)


def fork(sim,*,paid=None,hand=None,budget=None):
    old=sim.power_observer.ledger
    snap=HybridSnapshot.capture(sim,old.state.E_c,sim.data.qfrc_actuator,np.zeros(sim.model.nv))
    branch=snap.fork(sim);branch.data.qfrc_actuator[:]=snap.previous
    hand=hand or sim.power_observer.human.force_fn
    cfg=budget or replace(old.config,E_c0=old.state.E_c,B_H0=old.state.B_H)
    paid=paid or PaidRecovery(PaidConfig(transfer_rate_J_s=.04,no_contact_dwell_s=.3,max_contact_gap_s=.0003))
    obs=ContactLedger(branch,cfg,paid,hand,carry_previous_known=True);branch.power_observer=obs;branch.disturbance=obs.human.apply
    return branch


def load_seed(folder):
    from .circular_reference import make_circle_sim
    folder=Path(folder);report=json.loads((folder/'summary.json').read_text())
    info=report['hand'];t0,t1=info['anchor_motion_s']
    hand=SmoothHandAnchor(QuinticAnchor(info['first_anchor_m'],info['final_anchor_m'],t0,t1-t0),
        info['K_N_m'],info['D_Ns_m'],start=info['release_s'][1]-.4-2.4,ramp=.2,hold=2.4)
    source=make_circle_sim(record=False);state=HybridSnapshot.load(folder/'entry.npz')
    sim=state.fork(source);sim.data.qfrc_actuator[:]=state.previous
    paid=PaidRecovery(PaidConfig(transfer_rate_J_s=.04,no_contact_dwell_s=.3,max_contact_gap_s=.0003))
    with np.load(folder/'physical_log.npz') as z:
        for t in z['t']:paid.observe_contact(float(t),contact_active(hand,float(t)))
    paid.observe_contact(float(sim.data.time),contact_active(hand,float(sim.data.time)))
    with np.load(folder/'entry.npz') as z:bh=float(z['B_H'])
    cfg=LedgerConfig(float(state.energy),1.,bh,None,.1)
    obs=ContactLedger(sim,cfg,paid,hand,carry_previous_known=True)
    sim.power_observer=obs;sim.disturbance=obs.human.apply
    seedticks=json.loads((folder/'ticks.json').read_text())
    sim._source_yield_entry_s=next(r['t_s'] for r in seedticks if r.get('mode')=='Yield')
    return sim


def common_route(sim,hand,*,duration=1.,reference='fixed-yield'):
    common=CommonBrakeRollout(sim,hand=hand,config=BrakeConfig(yield_duration_s=duration))
    identity=RouteIdentity.capture(common,hand_trace_id=hand_signature(hand),
        reference_id=reference,pending_id='one-held-fast-step')
    cert=certify_route(common,current(sim),np.empty((0,7)),identity=identity)
    return cert


def apply_cached(sim,cert,cursor,*,controller=None,coverage=None):
    before=current(sim)
    verified=(cert.step(cursor,before,cert.identity) if coverage is None else
        cert.step_after_coverage(cursor,before,cert.identity,coverage))
    if controller is not None:sim.controller=controller
    execute_verified_candidate(sim,before,cert.commands[cursor],verified,hand=cert._common.hand)
    actual=current(sim)
    if snapshot_signature(actual)!=snapshot_signature(cert.snapshots[cursor+1]):
        raise RuntimeError('actual native successor differs from certified boundary')
    rows=sim.power_observer.rows[-sim.timing.control_interval:]
    settled=np.array([[r['b_E'],r['B_H']] for r in rows])
    if not np.array_equal(settled,verified.trace['balances']):
        raise RuntimeError('actual resolved ledger prefixes differ from certificate')
    return verified


def seed_ordinary_yield(out):
    """Physically reach the accepted strong case; stop at genuine clearance+dwell."""
    started=perf_counter();source,entry,_=prepare_entry();sim=entry.fork(source)
    sim.data.qfrc_actuator[:]=entry.previous
    paid=PaidRecovery(PaidConfig(transfer_rate_J_s=.04,no_contact_dwell_s=.3,max_contact_gap_s=.0003))
    cfg=LedgerConfig(20.,1.,.000179921577930855+.00005+.000005,None,.1)
    base=DualLedgerObserver(sim,cfg);sim.power_observer=base
    hand,info=make_hand(sim,1.)
    obs=ContactLedger(sim,cfg,paid,hand);sim.power_observer=obs;sim.disturbance=obs.human.apply
    initial=current(sim);records=[]
    # Exact accepted two QP steps; equations/predictor unchanged from Stage3.
    predictor=FastReplay(sim,hand=hand,normal_time_scale=1.05)
    truth=FastReplay(sim,hand=hand,sim_truth=True)
    theta=None  # The first guard-passing QP initializes to the latest raw pair.
    cert=common_route(sim,hand,duration=2.5)
    if not cert.feasible:raise RuntimeError(str(cert.first_failure))
    raw=cert.remaining_reserves(0)+[.001,.00005]
    guard_reason=None
    for k in range(20):
        s=current(sim);nominal,ctrl=nominal_command(sim,s)
        # Latest bootstrap raw pair remains available until the first 10ms
        # slow sample. The actual H guard fires before then in this fixture.
        if s.balances[0]<=raw[0]:guard_reason='controller';break
        if s.balances[1]<=raw[1]:guard_reason='human';break
        from .dual_candidate_qp import advance_shaping
        theta=raw.copy() if theta is None else advance_shaping(theta,raw,np.array([.5,.1]),.001)
        verified,qp,failure=candidate(sim,s,nominal,hand,theta,predictor,truth)
        if failure:raise RuntimeError('seed QP:'+failure)
        final=verified.trace['balances'][-1]
        following=FastSnapshot(verified.final_state,float(final[0]+s.E_min),float(final[1]),s.E_min,s.E_cap,s.H_cap,verified.trace['tau_a'][-1],s.controller_accounting,s.gravity_reference_z)
        # Admission requires successor continuation, not just the one-step gate.
        old_sim=sim
        branch=fork(sim,hand=hand)
        restore_state(branch.model,branch.data,following.state);branch.data.qfrc_actuator[:]=following.previous
        branch.power_observer=ContactLedger(branch,LedgerConfig(following.E_c,following.E_min,following.B_H,following.E_cap,following.H_cap,following.controller_accounting,following.gravity_reference_z),PaidRecovery(paid.config),hand,carry_previous_known=True)
        nextcert=common_route(branch,hand,duration=2.5)
        if not nextcert.feasible:raise RuntimeError('seed successor:'+str(nextcert.first_failure))
        sim.controller=ctrl;execute_verified_candidate(sim,s,qp['torque_Nm'],verified,hand=hand)
        if snapshot_signature(current(sim))!=snapshot_signature(following):raise RuntimeError('seed physical mismatch')
        cert=nextcert;records.append(dict(t_s=float(s.state[0]),mode='Track',qp=qp))
    if guard_reason!='human':raise RuntimeError('seed did not reach genuine ordinary human guard')
    cursor=0;mode='Brake';t_guard=float(sim.data.time);strict_entry=None
    while cursor<len(cert.commands):
        now=float(sim.data.time);obs.sample_contact(now)
        if cert.phases[cursor]=='Yield':
            mode='Yield'
            if strict_entry is None:strict_entry=now
        if mode=='Yield' and paid.contact.dwell_ready:break
        apply_cached(sim,cert,cursor);records.append(dict(t_s=now,mode=mode,phase=cert.phases[cursor]));cursor+=1
    if mode!='Yield' or not paid.contact.dwell_ready:raise RuntimeError('no natural ordinary-Yield dwell entry')
    out=Path(out);out.mkdir(parents=True,exist_ok=False)
    np.savez_compressed(out/'physical_log.npz',**obs.arrays())
    snap=HybridSnapshot.capture(sim,obs.ledger.state.E_c,sim.data.qfrc_actuator,np.zeros(sim.model.nv))
    snap.save(out/'entry.npz',B_H=obs.ledger.state.B_H,E_min=1.,E_cap=np.nan,H_cap=.1)
    write(out/'ticks.json',records)
    write(out/'summary.json',dict(scope='naturally executed accepted Stage3 strong history, no account reset',
        initial_balances_J=initial.balances,entry_balances_J=current(sim).balances,
        hand=info,guard_time_s=t_guard,guard_reason=guard_reason,raw_guard_J=raw,
        guard_actual_balances_J=cert.snapshots[0].balances,
        entry_time_s=float(sim.data.time),strict_yield_entry_s=strict_entry,contact=asdict(paid.contact),
        strict_yield_positive_work_J=float(np.maximum(obs.arrays()['p_H'][4*(2+81):],0).sum()*.00025),
        duration_wall_s=perf_counter()-started,no_in_run_resets=True))
    sim._source_yield_entry_s=strict_entry
    return sim,cert,cursor


def plan_recovery(sim,*,wait_steps=0,post_track_s=.2,max_recovery_s=5.):
    """Compute actual slew-processed commands on an isolated physical branch."""
    started=perf_counter();branch=fork(sim);hand=branch.power_observer.known_hand
    common=CommonBrakeRollout(branch,hand=hand,config=BrakeConfig(yield_duration_s=1.))
    replay=common.replay;commands=[];rows=[];kinematics=[];controller_entry=None
    predictor=FastReplay(branch,hand=hand,normal_time_scale=1.05,limits=replay.limits)
    entry_snapshot=current(branch);recovery_start=None;track_start=None;gate_since=None
    for k in range(wait_steps+round(max_recovery_s/.001)):
        now=float(branch.data.time);s=current(branch)
        if k<wait_steps:
            d,_,_,_=common._evaluate(s)
            wanted=requested_yield_torque(branch.model,d,branch.arm);ctrl=None;status='RefillWait'
        else:
            if recovery_start is None:
                d,_,_,_=common._evaluate(s)
                branch.controller=RecoverCircularForceController.from_controller(branch.controller,d,
                    config=ReferenceConfig(connector_duration_s=1.2,force_ramp_s=1.2))
                recovery_start=now;controller_entry=controller_bytes(branch.controller)
            wanted,ctrl=physical_nominal(branch,s,common);status=ctrl.recovery_status
        actual=apply_torque_limits(wanted,s.previous,branch.arm.torque_limit,np.array(replay.limits.slew_Nm_s),.001)
        verified=replay.replay(s,actual)
        if not verified.accepted:
            return None,dict(first_failure=dict(stage=status,time_s=now,reasons=verified.reasons),seconds=perf_counter()-started)
        if ctrl is not None:
            center=predictor.replay(s,actual)
            if not center.accepted:
                return None,dict(first_failure=dict(stage='planned_nominal_predictor_hard_rows',time_s=now,reasons=center.reasons),seconds=perf_counter()-started)
        if ctrl is not None:branch.controller=ctrl
        execute_verified_candidate(branch,s,actual,verified,hand=hand)
        commands.append(actual);rows.append(dict(t_s=now,status=status,phase=float(branch.controller.circle_phase),
            force_target_N=float(branch.controller._force_desired(now)) if ctrl else None,
            requested_Nm=wanted,applied_Nm=actual))
        if ctrl is not None:
            d,_,_,_=common._evaluate(current(branch))
            kin=tcp_kinematics(branch.model,d,branch.controller.tcp)
            kin_data=dict(t_s=now+.001,actual_x=kin[0],actual_v=kin[1],actual_a=kin[2])
            if branch.controller.recovery_reference is not None:
                ref=branch.controller.recovery_reference.sample(now+.001)
                kin_data.update(reference_x=ref.position,reference_v=ref.velocity,reference_a=ref.acceleration,
                    phase=ref.phase,phase_rate=ref.phase_rate,phase_accel=ref.phase_accel)
                fn=float(common.replay.task.sample(d)['F'][2])
                errors=np.array([np.linalg.norm((kin[0]-ref.position)[:2]),np.linalg.norm(kin[1]-ref.velocity),
                    np.linalg.norm(kin[2]-ref.acceleration),abs(fn-branch.controller._force_desired(now+.001))])
                good=status=='Track' and np.all(errors<=np.array([HANDOFF[k] for k in ['position_m','velocity_m_s','acceleration_m_s2','force_N']]))
                gate_since=(now+.001 if gate_since is None else gate_since) if good else None
                if gate_since is not None and now+.001-gate_since>=HANDOFF['dwell_s']-1e-10 and track_start is None:
                    track_start=now+.001
                kin_data.update(actual_Fn_N=fn,errors=errors,handoff_sample_pass=bool(good))
            kinematics.append(kin_data)
        if status=='Track' and track_start is None:rows[-1]['status']='CircleCapture'
        if track_start is not None and now+.001-track_start>=post_track_s-1e-10:break
    if track_start is None:return None,dict(first_failure='no Track before finite timeout',rows=rows[-1:],seconds=perf_counter()-started)
    identity=RouteIdentity.capture(common,hand_trace_id=hand_signature(hand),reference_id='C2-recover-plus-track',pending_id='one-held-fast-step')
    cert=certify_route(common,entry_snapshot,np.asarray(commands),identity=identity,ledger_independent_policy=True)
    cert.metadata['planned_approximate_hard_nominal_rows_checked']=True
    detail=dict(first_failure=cert.first_failure,seconds=perf_counter()-started,certification_s=cert.seconds,
        rows=rows,kinematics=kinematics,wait_steps=wait_steps,recovery_start_s=recovery_start,
        track_start_s=track_start,controller_entry=controller_entry,planned_steps=len(commands),
        final_controller=controller_bytes(branch.controller),reference=None,handoff_tolerances=HANDOFF,
        planned_physical_log=branch.power_observer.arrays())
    if branch.controller.recovery_reference is not None:
        r=branch.controller.recovery_reference
        detail['reference']=dict(t0=r.t0,t_end=r.t_end,phase_end=r.phase_end,rate_end=r.rate_end,accel_end=r.accel_end,
            start_x=r.cartesian.sample(r.t0)[0],start_v=r.cartesian.sample(r.t0)[1],start_a=r.cartesian.sample(r.t0)[2],
            end_x=r.sample(r.t_end).position,end_v=r.sample(r.t_end).velocity,end_a=r.sample(r.t_end).acceleration)
    return cert,detail


def fixed_yield_route(sim,horizon_s=1.):
    hand=sim.power_observer.known_hand
    common=CommonBrakeRollout(sim,hand=hand,config=BrakeConfig(yield_duration_s=horizon_s))
    s=current(sim);initial=s;commands=[]
    for _ in range(round(horizon_s/.001)):
        d,*_=common._evaluate(s)
        torque=apply_torque_limits(requested_yield_torque(common.model,d,common.replay.arm),s.previous,
            common.replay.arm.torque_limit,np.array(common.config.limits.slew_Nm_s),.001)
        r=common.replay.replay(s,torque)
        if not r.accepted:raise RuntimeError('fixed piY prefix failed:'+str(r.reasons))
        b=r.trace['balances'][-1]
        s=FastSnapshot(r.final_state,float(b[0]+s.E_min),float(b[1]),s.E_min,s.E_cap,s.H_cap,r.trace['tau_a'][-1],s.controller_accounting,s.gravity_reference_z)
        commands.append(torque)
    result=common.replay_tail(initial,np.asarray(commands),['Yield']*len(commands))
    identity=RouteIdentity.capture(common,hand_trace_id=hand_signature(hand),reference_id='ongoing-identical-fixed-piY',pending_id='current-held-command')
    return ExactRecoveryCertificate(result.feasible,result.first_failure,identity,tuple(result.snapshots),
        result.commands,result.requested_commands,result.phases,result.trace,0,result,{},result.seconds,
        dict(native_step_s=.00025,fast_step_s=.001,scope='ongoing strict fixed piY finite continuation'),None,common,common.replay)


@dataclass
class Cursor:
    cert: object
    index: int = 0


def funding_budget(cert,cursor,snapshot,now):
    n=cert._prefix_replay.timing.control_interval
    end=max(cursor,cert.prefix_steps)
    prefix=cert.trace['balances'][n*cursor:n*end]
    debit=np.maximum(0.,np.max(snapshot.balances-prefix,axis=0)) if len(prefix) else np.zeros(2)
    terminal=np.maximum(0.,np.max(cert.snapshots[end].balances-cert.trace['balances'][n*end:],axis=0))
    return FundingBudget('full-refill-Recover-terminal',now,snapshot_signature(snapshot),*debit,*terminal)


def run_recovery_case(seed,plan,detail,out,*,name='rejoin',recontact=None,low_funding=False):
    if seed.power_observer.ledger.config.controller_accounting!='actuator_work':
        raise ValueError('legacy recovery fixture supports actuator_work only; use the Stage11 supported runner for gravity_settled')
    out=Path(out);out.mkdir(parents=True,exist_ok=False);started=perf_counter()
    paid=copy.deepcopy(seed.power_observer.paid);paid.events=[]
    budget=None
    if low_funding:
        budget=LedgerConfig(1.01,1.,seed.power_observer.ledger.state.B_H,None,.1)
    sim=fork(seed,paid=paid,budget=budget);obs=sim.power_observer;hand=obs.known_hand
    initial=current(sim);t0=float(sim.data.time)
    HybridSnapshot.capture(sim,initial.E_c,initial.previous,np.zeros(sim.model.nv)).save(out/'initial.npz',
        B_H=initial.B_H,E_min=initial.E_min)
    if low_funding:cert=fixed_yield_route(sim)
    else:cert=plan
    if not cert.feasible:raise RuntimeError('initial route failed:'+str(cert.first_failure))
    payload=Cursor(cert);manager=RecoverySupervisor(SupervisorConfig(eta_H_J=.00005,yield_power_tolerance_W=1e-7),event_prefix=name)
    checked=initial;coverage_cache={}
    def coverage_at(c,snapshot):
        key=(c.cert._coverage_nonce,c.index,snapshot_signature(snapshot))
        token=coverage_cache.get(key)
        if token is None:token=c.cert.check_boundary(c.index,snapshot,c.cert.identity)
        else:token=c.cert.check_after_coverage(c.index,snapshot,c.cert.identity,token)
        if token.valid:coverage_cache[key]=token
        return token
    def verify(ref,now,signature):
        c=ref.payload
        valid=signature==snapshot_signature(checked) and coverage_at(c,checked).valid
        strict=all(p=='Yield' for p in c.cert.phases[c.index:])
        positive=float(max(0.,c.cert.trace['pH'][4*c.index:].max())) if strict else 0.
        return RecoveryContinuationVerification(valid,signature,now,now+(len(c.cert.commands)-c.index)*.001,
            valid,valid,valid,c.cert.commands[c.index:] if valid else None,
            '' if valid else 'exact_current_augmented_route_not_covered',
            strict_fixed_yield=strict,slew_checked=valid,max_positive_p_H_W=positive)
    def ref_at(now):
        return ContinuationRef(name+f'-route-{len(manager.events)}',snapshot_signature(current(sim)),now,payload)
    ref=ref_at(t0);R=cert.remaining_reserves(0)
    manager.initialize(t0,ReserveMessage(0,t0,t0,t0,*R,ref.identifier),ref,snapshot_signature(initial),verify)
    initial_yield_steps=len(cert.commands) if low_funding else detail['wait_steps']
    manager.resume_audited_yield(t0,seed._source_yield_entry_s,YieldEntryVerification(snapshot_signature(initial),t0,
        manager.config.fixed_yield_policy_id,True,True,True,True,0.,.001*initial_yield_steps))
    manager.note_slow_sample(t0)
    rows=[];transfers=[];funding_audits=[];send_order=0;global_step=0;recontacted=False;failure=None
    last=None;gate_since=None;physical_handoff=None;qp_count=0;qp_interventions=0
    timings=dict(rebase_s=0.,qp_check_s=0.,dispatch_s=0.,fresh_recontact_plan_s=0.)
    last_transfer=None;filled=False;whole_verified=False;terminal_steps=0
    predictor=FastReplay(sim,hand=hand,normal_time_scale=1.05,limits=cert._prefix_replay.limits)
    incoming_at=(t0+.1 if recontact=='fill' else detail['reference']['t0']+.4 if recontact=='connector' else None)
    for tick in range(15000):
        now=float(sim.data.time);s=current(sim);checked=s
        if incoming_at is not None and not recontacted and now>=incoming_at-1e-9:
            d,point,_,_=payload.cert._common._evaluate(s)
            incoming=SmoothHandAnchor(QuinticAnchor(point+[0,0,.005],point+[0,0,.007],incoming_at+.3,.2),
                40.,5.,start=incoming_at,ramp=.15,hold=.45)
            obs.known_hand=incoming;obs.human.force_fn=incoming;hand=incoming
            recontacted=True
            before=perf_counter();fresh=common_route(sim,hand,duration=1.,reference='fresh-known-recontact-Brake')
            timings['fresh_recontact_plan_s']+=perf_counter()-before
            if not fresh.feasible:failure=dict(stage='recontact_fallback',detail=fresh.first_failure);break
            payload=Cursor(fresh);ref=ref_at(now)
            manager.recontact(now,snapshot_signature(s),True,ref,verify)
            if manager.mode==Mode.HALTED:failure=manager.failure;break
        contact=obs.sample_contact(now)
        if manager.slow_due(now):
            send_order+=1;R=payload.cert.remaining_reserves(payload.index)
            delay=.002+.001*(send_order%2)
            manager.schedule_reserve(ReserveMessage(send_order,now,now,now+delay,*R,ref.identifier),now)
            manager.note_slow_sample(now)
        row=dict(t_s=now,mode=manager.mode.value,contact_active=contact.contact_active,
            no_contact_duration_s=contact.no_contact_duration_s,actual_balances_J=s.balances,
            phase=float(sim.controller.circle_phase))
        # Contact first: a positive contact bit blocks even a zero-power transfer.
        if contact.contact_active:
            td=paid.step(now,manager.mode,manager.terminal_latched,obs.ledger,snapshot_signature(s))
            row['transfer_reason']=td.reason
        elif manager.mode==Mode.YIELD and not recontacted:
            if low_funding:
                # Necessary whole-funding test uses the independently verified
                # same-physical-state adequate-budget route's physical debits.
                base=funding_budget(plan,0,plan.snapshots[0],now)
                funding=replace(base,state_signature=snapshot_signature(s),sampled_at=now)
            else:funding=funding_budget(payload.cert,payload.index,s,now)
            def verify_transfer(proposal):
                stamp=perf_counter()
                post=replace(s,E_c=s.E_c-proposal.delta_J,B_H=s.B_H+proposal.delta_J)
                rebased=rebase_certificate(payload.cert,payload.index,post)
                full=replace(s,E_c=s.E_c-proposal.full_remaining_refill_J,
                    B_H=s.B_H+proposal.full_remaining_refill_J)
                all_paid=rebase_certificate(payload.cert,payload.index,full)
                if not rebased.feasible or not all_paid.feasible:
                    timings['rebase_s']+=perf_counter()-stamp
                    return TransferVerification(False,proposal.state_signature,now,proposal.post_b_E_J,proposal.post_B_H_J,
                        funding.plan_id,False,False,False,False,'rejected-post-paid-route',None,
                        repr(rebased.first_failure or all_paid.first_failure))
                # All future human force is identically zero in this conditional
                # nominal route. Check zero-slack nominal rate bounds even after
                # the ENTIRE remaining transfer, independently of current delta.
                balances=all_paid.trace['balances']
                max_future_R=np.max(np.maximum.accumulate(np.vstack((all_paid.snapshots[0].balances,balances)),axis=0)
                    -np.vstack((all_paid.snapshots[0].balances,balances)),axis=0)
                pending_E=[message.R_E_J+manager.config.eta_E_J for *_,message in manager._queue]
                pending_H=[message.R_H_J+manager.config.eta_H_J for *_,message in manager._queue]
                raw_current=np.zeros(2) if manager.theta_sw is None else manager.theta_sw
                thetaE=max(.1,float(manager.theta_qp[0]),float(raw_current[0]),
                    float(max_future_R[0])+manager.config.eta_E_J,*pending_E)
                thetaH=max(float(manager.theta_qp[1]),float(raw_current[1]),
                    float(max_future_R[1])+manager.config.eta_H_J,*pending_H)
                controller_margin=float(5.*(all_paid.trace['balances'][:,0].min()-thetaE)-all_paid.trace['Pa'].max())
                from .human_activity import human_branch_status
                prefix_start=float(all_paid.snapshots[0].state[0]);native_dt=float(all_paid.metadata['native_step_s'])
                inactive=all(human_branch_status(all_paid._common.hand,prefix_start+j*native_dt)['definitely_inactive']
                    for j in range(4*all_paid.prefix_steps+1))
                raw_H_bound=max(float(raw_current[1]),float(max_future_R[1])+manager.config.eta_H_J,*pending_H)
                human_margin=float(all_paid.trace['balances'][:,1].min()-raw_H_bound)
                policy_ok=inactive and not np.any(all_paid.trace['human_force']) and controller_margin>=0 and human_margin>=0
                valid=policy_ok and model_signature(sim.model)==rebased.identity.model_sha256
                funding_audits.append(dict(time_s=now,delta_J=proposal.delta_J,full_remaining_refill_J=proposal.full_remaining_refill_J,
                    budget=asdict(funding),post_route_minimum_J=rebased.trace['balances'].min(axis=0),
                    all_paid_upfront_minimum_J=balances.min(axis=0),theta_upper_bound_J=[thetaE,thetaH],
                    controller_nominal_row_margin_W=controller_margin,human_raw_guard_margin_J=human_margin,
                    human_nominal_margin_J=human_margin,human_soft_row_disabled=inactive,
                    joint_post_certificate=valid,model_sha256=rebased.identity.model_sha256,
                    exact_route_revision=asdict(rebased.identity)))
                timings['rebase_s']+=perf_counter()-stamp
                return TransferVerification(valid,proposal.state_signature,now,proposal.post_b_E_J,proposal.post_B_H_J,
                    funding.plan_id,valid,valid,valid,valid,'post-paid-exact-joint-route',rebased,
                    '' if valid else 'whole-funding or nominal-QP policy check failed')
            td=paid.step(now,manager.mode,manager.terminal_latched,obs.ledger,snapshot_signature(s),funding,verify_transfer)
            row['transfer_reason']=td.reason
            if td.full_funding_insufficient:
                row['funding_rejection']=dict(actual_b_E_J=s.balances[0],full_gap_J=max(0.,paid.config.target_B_H_J-s.B_H),
                    budget=asdict(funding),eta_E_J=paid.config.eta_E_J)
                manager.terminal_funding_failure(now,snapshot_signature(s),ref,verify,direct_yield=True)
                if manager.mode==Mode.HALTED:failure=manager.failure;rows.append(row);break
            elif td.amount_J or td.recover_ready:
                before=s;payload=Cursor(td.verification.continuation);s=current(sim);checked=s;ref=ref_at(now)
                if not manager.install_continuation(ref,now,snapshot_signature(s),verify):failure='post-transfer installation failed';break
                transfers.append(dict(time_s=now,delta_J=td.amount_J,before_J=before.balances,
                    after_J=s.balances,sum_error_J=float(s.balances.sum()-before.balances.sum()),
                    closure_J=td.closure_error_J,contact_active=contact.contact_active,event_id=td.event_id,
                    funding_audit_index=len(funding_audits)-1))
                last_transfer=td;filled=td.recover_ready;whole_verified=td.full_funding_verified
        elif manager.mode in (Mode.TRACK,Mode.RECOVER,Mode.TERMINAL_YIELD):
            td=paid.step(now,manager.mode,manager.terminal_latched,obs.ledger,snapshot_signature(s))
            row['transfer_reason']=td.reason
        # Guard the ACTUAL post-transfer settled balances at this same time.
        # A pre-paid signature is never used to admit Recover after the jump.
        s=current(sim);checked=s
        maxp=0. if last is None else float(last.trace['pH'].max())
        decision=manager.fast_tick(now,SettledBalances(now,*s.balances,maxp),snapshot_signature(s),verify)
        row.update(raw_theta_J=decision.theta_sw_J,qp_theta_J=decision.theta_qp_J,reserve_age_s=decision.reserve_age_s,
            actual_balances_J=s.balances)
        if decision.failure:failure=decision.failure;rows.append(row);break
        if manager.mode==Mode.RECOVER and rows and rows[-1].get('handoff_window_ready'):
            manager.complete_recover(now,snapshot_signature(s),True,ref,verify)
            if manager.mode!=Mode.TRACK:failure='measured handoff was not admitted';break
            physical_handoff=now
        if manager.mode==Mode.YIELD and not recontacted and not low_funding and global_step>=detail['wait_steps']:
            manager.begin_recover(now,snapshot_signature(s),contact,contact.dwell_ready,filled,whole_verified,ref,verify)
            if manager.mode!=Mode.RECOVER:failure='actual target/dwell/funding did not admit Recover';break
            d,*_=payload.cert._common._evaluate(s)
            sim.controller=RecoverCircularForceController.from_controller(sim.controller,d,
                config=ReferenceConfig(connector_duration_s=1.2,force_ramp_s=1.2))
        cert=payload.cert;cursor=payload.index
        controller=None
        if manager.mode in (Mode.RECOVER,Mode.TRACK):
            wanted,controller=physical_nominal(sim,s,cert._common)
            processed=apply_torque_limits(wanted,s.previous,sim.arm.torque_limit,np.array(cert._common.config.limits.slew_Nm_s),.001)
            if not np.allclose(processed,cert.commands[cursor],atol=1e-10,rtol=0):
                failure='actual reference/actuator command left exact covered route';break
            stamp=perf_counter()
            predicted=predictor.replay(s,processed)
            _,upper,_=predictor.local_power_rows(s,processed,manager.theta_qp)
            qp_count+=1
            track_force_ok=(manager.mode!=Mode.TRACK or min(predicted.trace['Fn'].min(),predicted.trace['Fn_end'].min())>=5.-1e-7)
            if not predicted.accepted or not track_force_ok or np.any(upper<-1e-8):
                failure=dict(stage='nominal_QP_not_zero_optimum',time_s=now,reasons=predicted.reasons,soft_upper=upper);break
            timings['qp_check_s']+=perf_counter()-stamp
            row.update(qp_status='solved_nominal',qp_delta_peak_Nm=0.,reference_status=controller.recovery_status,
                requested_Nm=wanted,actuator_processing_peak_Nm=float(abs(processed-wanted).max()))
        elif manager.mode in (Mode.YIELD,Mode.TERMINAL_YIELD) and not recontacted:
            d,*_=cert._common._evaluate(s)
            expected=apply_torque_limits(requested_yield_torque(sim.model,d,sim.arm),s.previous,
                sim.arm.torque_limit,np.array(cert._common.config.limits.slew_Nm_s),.001)
            if not np.allclose(expected,cert.commands[cursor],atol=1e-10,rtol=0):failure='fixed piY changed';break
        if manager.mode==Mode.BRAKE and cert.phases[cursor]=='Yield':
            future=cert.trace['pH'][4*cursor:]
            manager.finish_brake(now,snapshot_signature(s),YieldEntryVerification(snapshot_signature(s),now,
                manager.config.fixed_yield_policy_id,True,True,True,True,float(max(0.,future.max())),(len(cert.commands)-cursor)*.001))
            if manager.mode==Mode.HALTED:failure=manager.failure;break
        if manager.mode==Mode.TRACK:
            future=cert.trace
            if min(future['Fn'][4*cursor:4*cursor+4].min(),future['Fn_end'][4*cursor:4*cursor+4].min())<5.-1e-7:
                failure=dict(stage='Track_force_lower',time_s=now);break
        stamp=perf_counter();last=apply_cached(sim,cert,cursor,controller=controller,coverage=coverage_at(payload,s))
        timings['dispatch_s']+=perf_counter()-stamp
        row['mode']=manager.mode.value;row['physical_phase']=cert.phases[cursor];row['applied']=True
        rows.append(row);payload.index+=1;global_step+=1
        if global_step%500==0:
            print('PROGRESS',name,global_step,float(sim.data.time),manager.mode.value,obs.ledger.refill,flush=True)
        if manager.mode in (Mode.RECOVER,Mode.TRACK):
            d,*_=cert._common._evaluate(current(sim));kin=tcp_kinematics(sim.model,d,sim.controller.tcp)
            if sim.controller.recovery_reference is not None:
                refsample=sim.controller.recovery_reference.sample(float(sim.data.time))
                fn=float(cert._common.replay.task.sample(d)['F'][2])
                errors=np.array([np.linalg.norm((kin[0]-refsample.position)[:2]),np.linalg.norm(kin[1]-refsample.velocity),
                    np.linalg.norm(kin[2]-refsample.acceleration),abs(fn-sim.controller._force_desired(float(sim.data.time)))])
                row.update(actual_x=kin[0],actual_v=kin[1],actual_a=kin[2],reference_x=refsample.position,
                    reference_v=refsample.velocity,reference_a=refsample.acceleration,actual_Fn_N=fn,handoff_errors=errors)
                good=sim.controller.recovery_status=='Track' and np.all(errors<=np.array([HANDOFF[k] for k in ['position_m','velocity_m_s','acceleration_m_s2','force_N']]))
                gate_since=(float(sim.data.time) if gate_since is None else gate_since) if good else None
                # Transition on next same-time fast guard, never on predicted time alone.
                row['handoff_window_ready']=gate_since is not None and float(sim.data.time)-gate_since>=HANDOFF['dwell_s']-1e-10
        if payload.index==len(cert.commands):break
        checked=current(sim);ref=ref_at(float(sim.data.time))
        if not manager.install_continuation(ref,float(sim.data.time),snapshot_signature(checked),verify):failure='successor exact route lost';break
        if not recontacted and not low_funding and global_step>=detail['planned_steps']:break
        # Measured connector capture completed on last step. Next fast guard and
        # transition are handled at the beginning of the next loop.
    arrays=obs.arrays()
    if not len(obs.rows):
        summary=dict(name=name,completed=False,first_failure=failure or manager.failure or 'no applied prefix',
            initial_balances_J=initial.balances,terminal_latched=manager.terminal_latched,
            component_only_initial_budget=low_funding,wall_seconds=perf_counter()-started)
        write(out/'events.json',manager.events);write(out/'ticks.json',rows);write(out/'summary.json',summary)
        return summary
    np.savez_compressed(out/'physical_log.npz',**arrays)
    write(out/'ticks.json',rows);write(out/'transfer_jumps.json',transfers)
    write(out/'funding_audits.json',funding_audits)
    write(out/'events.json',manager.events);write(out/'contact_events.json',paid.events)
    modes=np.repeat(np.array([r['mode'] for r in rows if r.get('applied')]),4)
    yi=np.isin(modes,['Yield','TerminalYield'])
    summary=dict(name=name,completed=failure is None,first_failure=failure,
        component_only_initial_budget=low_funding,initial_balances_J=initial.balances,
        final_balances_J=current(sim).balances,minimum_balances_J=[float(min(initial.balances[0],arrays['b_E'].min())),float(min(initial.B_H,arrays['B_H'].min()))],
        terminal_latched=manager.terminal_latched,latch_time_s=manager.terminal_latch_time,
        final_mode=manager.mode.value,transfers=len(transfers),paid_total_J=obs.ledger.refill,
        maximum_transfer_J=max([r['delta_J'] for r in transfers],default=0.),target_B_H_J=paid.config.target_B_H_J,
        no_transfer_in_contact=all(not r['contact_active'] for r in transfers),
        maximum_jump_conservation_error_J=max([abs(r['sum_error_J']) for r in transfers],default=0.),
        ledger_closure_max_J=float(abs(arrays['ledger_error']).max()),
        max_positive_p_H_Yield_W=float(max(0.,arrays['p_H'][yi].max())) if yi.any() else None,
        positive_human_work_Yield_J=float(np.maximum(arrays['p_H'][yi],0).sum()*.00025),
        signed_human_work_J=obs.ledger.work_h,qp_steps=qp_count,qp_intervention_steps=qp_interventions,
        physical_handoff_s=physical_handoff,handoff_tolerances=HANDOFF,recontact_time_s=incoming_at if recontacted else None,
        duration_s=float(sim.data.time)-t0,wall_seconds=perf_counter()-started,performance=timings,
        no_in_run_resets=True,scope='finite exact deterministic route; conditional no-human recovery, fresh verification on observed recontact')
    summary['terminal_resume_transfer_denied']=[]
    if manager.terminal_latched:
        for fn in (manager.request_resume,manager.request_transfer):
            try:fn();summary['terminal_resume_transfer_denied'].append(False)
            except PermissionError:summary['terminal_resume_transfer_denied'].append(True)
    fast_tau=arrays['tau_a'][::4]
    rate=abs(np.diff(np.vstack((initial.previous,fast_tau)),axis=0))/.001
    track_mask=np.repeat(np.array([r['mode']=='Track' for r in rows if r.get('applied')]),4)
    summary['checks']=dict(nonnegative_actual_accounts=min(summary['minimum_balances_J'])>=0,
        jump_conservation=summary['maximum_jump_conservation_error_J']<=1e-12,
        physical_work_closure=summary['ledger_closure_max_J']<=1e-10,
        no_contact_transfer=summary['no_transfer_in_contact'],
        transfer_rate=summary['maximum_transfer_J']<=paid.config.transfer_rate_J_s*paid.config.slow_period_s+1e-14,
        strict_yield_power=summary['max_positive_p_H_Yield_W'] is not None and summary['max_positive_p_H_Yield_W']<=1e-7,
        strict_yield_work=summary['positive_human_work_Yield_J']<=1e-10,
        actual_torque_magnitude=bool(np.all(abs(arrays['tau_a'])<=sim.arm.torque_limit+1e-7)),
        actual_torque_slew=bool(np.all(rate<=np.array(cert._common.config.limits.slew_Nm_s)+1e-7)),
        no_unexpected_contact=not np.any(arrays['n_unexpected']),
        actual_force_envelope=bool(np.all(arrays['task_force'][:,2]>=-1e-7) and np.all(arrays['task_force'][:,2]<=15.+1e-7)),
        Track_force_lower=not track_mask.any() or float(arrays['task_force'][track_mask,2].min())>=5.-1e-7)
    if low_funding:
        summary['checks']['required_outcome']=manager.terminal_latched and manager.mode==Mode.TERMINAL_YIELD and not transfers and all(summary['terminal_resume_transfer_denied'])
    elif recontact is not None:
        summary['checks']['required_outcome']=recontacted and manager.mode==Mode.YIELD and any(e['kind']=='recontact_verified_brake' for e in manager.events)
        summary['checks']['no_transfer_after_recontact']=not any(r['time_s']>=incoming_at-1e-9 and r['delta_J']>0 for r in transfers)
        summary['recontact_yield_entry_s']=next((e['time'] for e in manager.events if e['kind']=='strict_fixed_yield_entry'),None)
    else:
        summary['checks']['required_outcome']=physical_handoff is not None and manager.mode==Mode.TRACK and not manager.terminal_latched and abs(obs.ledger.state.B_H-paid.config.target_B_H_J)<=1e-12
        summary['checks']['whole_paid_plan_verified']=bool(funding_audits) and all(r['joint_post_certificate'] for r in funding_audits)
    summary['completed']=summary['completed'] and all(summary['checks'].values())
    if not summary['completed'] and summary['first_failure'] is None:
        summary['first_failure']='failed_checks:'+','.join(k for k,v in summary['checks'].items() if not v)
    write(out/'summary.json',summary)
    return summary


def main(argv=None):
    p=argparse.ArgumentParser(description=__doc__);p.add_argument('--out',type=Path,required=True)
    p.add_argument('--probe',action='store_true');p.add_argument('--seed',type=Path)
    p.add_argument('--case',choices=['all','rejoin','insufficient','recontact_fill','recontact_connector'],default='all')
    a=p.parse_args(argv);a.out.mkdir(parents=True,exist_ok=False)
    if a.seed:sim=load_seed(a.seed)
    else:sim,cert,cursor=seed_ordinary_yield(a.out/'seed')
    print('NATURAL_YIELD',float(sim.data.time),current(sim).balances.tolist(),flush=True)
    transfer_count=int(np.ceil(max(0.,.05-sim.power_observer.ledger.state.B_H)/.0004))
    wait=0 if a.probe else max(0,transfer_count-1)*10
    route,detail=plan_recovery(sim,wait_steps=wait)
    clean={k:v for k,v in detail.items() if k not in ('controller_entry','final_controller','planned_physical_log')}
    if 'planned_physical_log' in detail:np.savez_compressed(a.out/'planned_physical.npz',**detail['planned_physical_log'])
    write(a.out/'recovery_plan.json',clean)
    print('RECOVER_PLAN',route is not None and route.feasible,detail.get('first_failure'),flush=True)
    if route is None or not route.feasible:return 2
    if a.probe:return 0
    cases={};chosen=['rejoin','insufficient','recontact_fill','recontact_connector'] if a.case=='all' else [a.case]
    for name in chosen:
        print('CASE',name,flush=True)
        cases[name]=run_recovery_case(sim,route,detail,a.out/name,name=name,low_funding=name=='insufficient',
            recontact={'recontact_fill':'fill','recontact_connector':'connector'}.get(name))
        print(json.dumps({k:cases[name].get(k) for k in ['name','completed','first_failure','final_mode','paid_total_J','physical_handoff_s']}),flush=True)
    write(a.out/'summary.json',dict(cases=cases,all_completed=all(v['completed'] for v in cases.values()),
        seed=str(a.seed or a.out/'seed'),scope='independent Stage4A only, no full multi-push clip'))
    return 0 if all(v['completed'] for v in cases.values()) else 2


if __name__=='__main__':raise SystemExit(main())
