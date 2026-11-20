"""Constant-10N exact-200mm rounds; actual paid refill and independent input gates.

Legacy Stage8 runner/configuration remains separately selectable. All actual
commands reuse its original-model replay, queue/ledger and backup verifier.
"""
import argparse
import copy
from dataclasses import asdict, dataclass, replace
import hashlib
import json
from pathlib import Path
from time import perf_counter
import shutil
import subprocess

import mujoco
import numpy as np

from .continuous_demo import *
from .continuous_demo import make_episode as legacy_episode
from .continuous_demo import plan_prefix as legacy_plan_prefix
from .stage8_circle import prepare_enlarged_entry
from .stage9_rounds import TrackRefill, onset_gate
from .stage9_candidate import realized_candidate
from .dual_fast_step import force_lower_satisfied


def plan_prefix(*args, **kwargs):
    """Stage9 uses one realized actuator path; legacy planning stays selectable."""
    return legacy_plan_prefix(*args, **kwargs, candidate_fn=realized_candidate)


@dataclass(frozen=True)
class RoundsConfig(DemoConfig):
    B_H0_J: float = .008
    H_cap_J: float = .008
    B_target_J: float = .008
    b_E_cap_J: float = 8.
    circle_scale: float = 5.
    recovery_policy: str = 'verified_capture'
    brake_strategy: str = 'yield_damping'
    brake_durations_s: tuple = (.08,.12,.16,.24,.32)
    weak_start_s: float = 30.
    medium_start_s: float = 34.
    strong_start_s: float = 38.
    maximum_s: float = 150.
    force_amplitude_N: float = 0.
    episode_names: tuple = ('weak','medium','strong')
    entry_phase_rad: float | None = None
    medium_strength_scale: float = 2.
    strong_strength_scale: float = 1.
    finish_after_rounds: bool = False
    include_yield_followup: bool = True  # historical configs lacking this field retain their input


def candidate_dispatch_mode(row):
    """Exact cheap optimum vs a verified solved candidate, independent of size.

    Reporting epsilon (.01Nm) and solver roundoff are not permission to replay
    a nonzero QP command as the unmodified nominal controller. The physical
    executor retains its original1e-10Nm equality check for nominal dispatch.
    """
    if row['qp_status']=='solved_nominal':
        if row['qp_delta_peak_Nm']!=0.:
            raise ValueError('cheap nominal witness must have exactly zero correction')
        return 'nominal'
    return 'candidate'


def initialize(config):
    source,snapshot,warm=prepare_enlarged_entry(config.circle_scale,
        target_phase_rad=config.entry_phase_rad,force_amplitude_N=config.force_amplitude_N)
    sim=snapshot.fork(source);sim.data.qfrc_actuator[:]=snapshot.previous
    sim.stage9_warmup_arrays=warm.arrays()
    sim.stage9_entry_metadata=source.stage8_circle_metadata
    program=CompositeHand(())
    paid=PaidRecovery(PaidConfig(transfer_rate_J_s=config.transfer_rate_J_s,target_B_H_J=config.B_target_J,
        no_contact_dwell_s=config.no_contact_dwell_s,max_contact_gap_s=.0003,
        eta_E_J=config.eta_E_J,eta_H_J=config.eta_H_J))
    observer=RuntimeContactLedger(sim,LedgerConfig(1.+config.b_E0_J,1.,config.B_H0_J,
        controller_energy_cap(config),config.H_cap_J,
        getattr(config,'controller_accounting','actuator_work'),getattr(config,'gravity_reference_z',-.55)),paid,program)
    sim.power_observer=observer;sim.disturbance=observer.human.apply
    return sim,program


def make_episode(sim,name,config):
    hand,record=legacy_episode(sim,name,config)
    # Install before onset and certify the pending step plus complete input.
    # The anchor is based on the measured CURRENT geometry, one ms before onset.
    start=float(sim.data.time)+sim.timing.control_period
    scale=config.medium_strength_scale if name=='medium' else config.strong_strength_scale if name=='strong' else 1.
    anchor=QuinticAnchor(hand.anchor_fn.initial,hand.anchor_fn.final,start,hand.anchor_fn.duration)
    revised=SmoothHandAnchor(anchor,hand.K0*scale,hand.D0*scale,start=start,ramp=hand.ramp,
        hold=hand.hold,body=hand.body,local=hand.local)
    record.update(time_s=start,end_s=revised.end,K=np.asarray(hand.K0*scale).tolist(),
        D=np.asarray(hand.D0*scale).tolist(),installed_s=float(sim.data.time),strength_scale=scale,
        anchor_state_sample_s=float(sim.data.time),pending_install_delay_s=sim.timing.control_period)
    return revised,record


def run(out,config=RoundsConfig(),*,stop_after_recovery=False,initialize_fn=None,episode_factory=None):
    from .demo_supervision import preflight_block,route_ref,route_verifier
    out=Path(out);out.mkdir(parents=True,exist_ok=False);started=perf_counter()
    sim,base=(initialize if initialize_fn is None else initialize_fn)(config)
    make_input=make_episode if episode_factory is None else episode_factory
    t0=float(sim.data.time);initial=state(sim);initial_phase=float(sim.controller.circle_phase)
    warm=getattr(sim,'stage9_warmup_arrays',None)
    if warm is not None:
        np.savez_compressed(out/'controlled_warmup_native.npz',**warm)
        write(out/'controlled_entry.json',dict(metadata=sim.stage9_entry_metadata,
            force_peak_N=float(warm['task_force'][:,2].max()),
            whole_tool_edge_margin_min_m=float(warm['footprint_margin_m'].min()),
            force_amplitude_N=sim.controller.circle.force_amplitude_N,
            state_resets_after_home=0,scope='controlled physical startup before the single explicit mission admission'))
        del sim.stage9_warmup_arrays
    else:
        write(out/'controlled_entry.json',dict(metadata=sim.stage9_entry_metadata,
            scope=sim.initialization_scope))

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
    write(out/'config.json',dict(config=asdict(config),source_base_commit='302770c7e50da06715c8100db4f89c4b2f1a4649',
        initial_time_s=t0,circle=asdict(sim.controller.circle),reference_origin_m=sim.controller.x_ref,
        normal_predictor_solref_s=.021,plant_solref_s=.020,initialization=getattr(sim,'initialization_scope','explicit budget at actual audited on-cycle snapshot; no in-run assignments')))
    manager=RecoverySupervisor(SupervisorConfig(eta_E_J=config.eta_E_J,eta_H_J=config.eta_H_J,
        gamma_E_J_s=config.gamma_E_J_s,gamma_H_J_s=config.gamma_H_J_s,yield_power_tolerance_W=1e-7),event_prefix='continuous')
    cache=ContinuationCache();built,failure=cache.build(sim,base,np.empty((0,7)),config)
    if failure:write(out/'first_failure.json',failure);return dict(passed=False,first_failure=failure)
    cert=built['cert'];activate_hand(sim,built['program']);cursor=0
    R=cert.remaining_reserves(0);ref=route_ref(cert,0,t0,'initial')
    manager.initialize(t0,ReserveMessage(0,t0,t0,t0,*R,ref.identifier),ref,snapshot_signature(initial),route_verifier)
    manager.note_slow_sample(t0)
    rows=[];blocks=[];inputs=[];attempts=[];episode_index=0;last=None;recoveries=0;paid_jumps=[];failure=None;last_checkpoint=t0
    round_records=[];track_refills=[];track_payer=TrackRefill();armed_round=None;round_wait_events=[];nominal_queue=None
    recovery=None;funding_audits=[];last_rec_row=None;short_contact_programs=set();yield_entries={}
    schedule=[(name,t0+getattr(config,name+'_start_s')) for name in config.episode_names]
    try:
        while float(sim.data.time)-t0<config.maximum_s:
            now=float(sim.data.time);s=state(sim);obs=sim.power_observer
            # Delivery precedes payment/onset eligibility and the actual raw guards.
            manager.deliver_due(now)
            obs.sample_contact(now)
            if armed_round is not None and now>=armed_round['time_s']-1e-9:
                # No force is omitted: the immutable input was installed/certified
                # before this onset. Check actual banks, mode and exact coverage.
                coverage=cert.check_boundary(cursor,s,cert.identity)
                ok=(manager.mode==Mode.TRACK and not manager.terminal_latched and coverage.valid
                    and abs(s.B_H-config.H_cap_J)<=obs.paid.config.balance_tolerance_J
                    and np.all(s.balances>manager.theta_sw))
                armed_round.update(actual_gate_pass=bool(ok),actual_B_H_J=s.B_H,
                    actual_b_E_J=float(s.balances[0]),actual_onset_checked_s=now,
                    actual_continuation_verified=bool(coverage.valid),actual_onset_snapshot_sha256=snapshot_signature(s))
                round_records.append(armed_round)
                if not ok:
                    failure=dict(stage='actual_onset_gate',record=armed_round);break
                print('ROUND_ONSET',armed_round['name'],now,s.balances.tolist(),flush=True)
                armed_round=None
            # A Track payment rebases the complete exact suffix before either
            # bank changes. An outstanding task prefix is retained ONLY under
            # the explicit same-command zero-optimum proof below; other task
            # commands are freshly planned from the settled paid state.
            if recovery is None and manager.mode==Mode.TRACK:
                def nominal_payment_admission(entire,partial):
                    # The exact same physical commands are still certified. Bind
                    # remaining zero-optimum records, and prove all inactive
                    # soft rows/raw guards under BOTH proposed account states.
                    from .demo_recovery import _rate_admission
                    if nominal_queue is None:return False,dict(reason='no_bound_nominal_queue')
                    rr=nominal_queue['rows']
                    if len(rr)!=entire.prefix_steps or any(r['qp_delta_peak_Nm']>1e-10 or r['qp_status']!='solved_nominal' for r in rr):
                        return False,dict(reason='not_an_exact_zero_optimum_prefix')
                    expected=np.asarray([r['qp']['torque_Nm'] for r in rr])
                    if not np.array_equal(expected,entire.commands[:entire.prefix_steps]):
                        return False,dict(reason='nominal_command_binding_changed')
                    proofs=[]
                    for route in (entire,partial):
                        ok,info=_rate_admission(route,manager,config);proofs.append(info)
                        if not ok or info.get('method')!='global_theta_envelope':
                            return False,dict(reason='full_prefix_zero_optimum_or_guard_bound_failed',proofs=proofs)
                    return True,dict(method='exact_cached_nominal_plus_both_account_theta_envelopes',proofs=proofs)
                td=track_payer.step(sim,manager,cert,cursor,config,
                    nominal_prefix_admission=nominal_payment_admission if nominal_queue is not None else None)
                if td.get('paid'):
                    cert=td['cert'];cursor=0;s=state(sim)
                    ref=route_ref(cert,0,now,'post-paid-Track-continuation')
                    if not manager.install_continuation(ref,now,snapshot_signature(s),route_verifier):
                        failure='post_paid_Track_install';break
                    entry={k:v for k,v in td.items() if k!='cert'}
                    entry.update(time_s=now,delta_J=td['amount_J'],mode='Track',
                        sum_error_J=float(np.sum(entry['after_J'])-np.sum(entry['before_J'])),
                        no_contact_duration_s=obs.paid.contact.no_contact_duration_s,
                        no_contact_since_s=obs.paid.contact.no_contact_since_s,contact_active=False,continuation_verified=True)
                    paid_jumps.append(entry);track_refills.append(entry)
                    if abs(s.B_H-config.H_cap_J)<=obs.paid.config.balance_tolerance_J:
                        print('TRACK_REFILL_FULL',now,s.balances.tolist(),flush=True)
            if recovery is None and armed_round is None and manager.mode==Mode.TRACK and episode_index<len(schedule) and now>=schedule[episode_index][1]-1e-9:
                previous_end=max([e.end for e in base.episodes],default=t0)
                coverage=cert.check_boundary(cursor,s,cert.identity)
                gate=onset_gate(s,obs.paid.contact,manager.mode,manager.terminal_latched,
                    config.H_cap_J,coverage.valid,previous_end,now,capture_ready=True)
                if gate['ready'] and np.all(s.balances>manager.theta_sw):
                    hand,record=make_input(sim,schedule[episode_index][0],config)
                    revised_base=base.with_episode(hand)
                    fresh,error=cache.build(sim,revised_base,np.empty((0,7)),config)
                    if error:
                        failure=dict(stage='next_input_certification',detail=error);break
                    proposed=fresh['cert']
                    new_coverage=proposed.check_boundary(0,s,proposed.identity)
                    gate=onset_gate(s,obs.paid.contact,manager.mode,manager.terminal_latched,
                        config.H_cap_J,new_coverage.valid,previous_end,now,capture_ready=True)
                    if not gate['ready']:
                        failure=dict(stage='new_input_onset_admission',gate=gate);break
                    proposed_ref=route_ref(proposed,0,now,'gated-input-revision')
                    if not manager.install_continuation(proposed_ref,now,snapshot_signature(s),route_verifier):
                        failure='gated_input_continuation_install';break
                    cert=proposed;cursor=0;ref=proposed_ref;base=revised_base;nominal_queue=None
                    activate_hand(sim,fresh['program']);inputs.append(record);episode_index+=1
                    armed_round=dict(gate,**record,ready=True,actual_gate_pass=False,
                        gate_time_s=now,B_H_J=s.B_H,b_E_J=float(s.balances[0]),
                        no_contact_since_s=obs.paid.contact.no_contact_since_s,
                        no_contact_duration_s=obs.paid.contact.no_contact_duration_s,
                        contact_active=False,continuation_verified=True,capture_ready=True,
                        program_sha256=fresh['program'].fingerprint(),
                        certified_install_snapshot_sha256=snapshot_signature(s))
                elif not round_wait_events or round_wait_events[-1]['reasons']!=gate['reasons']:
                    round_wait_events.append(dict(gate,time_s=now,name=schedule[episode_index][0]))
            if (config.finish_after_rounds and episode_index==len(schedule) and armed_round is None
                and recovery is None and manager.mode==Mode.TRACK and obs.paid.contact.dwell_ready
                and abs(s.B_H-config.H_cap_J)<=obs.paid.config.balance_tolerance_J
                and (track_payer.last_payment_s is None or now>track_payer.last_payment_s+1e-9)):
                break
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
                            contact_active=obs.paid.contact.contact_active,no_contact_duration_s=obs.paid.contact.no_contact_duration_s,
                            no_contact_since_s=obs.paid.contact.no_contact_since_s,continuation_verified=True,
                            sum_error_J=float(s.balances.sum()-before.balances.sum()),mode=manager.mode.value))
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
                        write(out/'rounds.json',round_records);write(out/'track_refills.json',track_refills)
                        write(out/'checkpoint.json',dict(time_s=float(sim.data.time),mode=manager.mode.value,
                            balances_J=state(sim).balances,accepted_blocks=len(blocks),status='running_verified_recovery_prefix'))
                        last_checkpoint=float(sim.data.time)
                    continue
            if manager.mode==Mode.TRACK and nominal_queue is not None:
                if len(nominal_queue['rows'])!=cert.prefix_steps-cursor or not nominal_queue['rows']:
                    failure=dict(stage='nominal_payment_queue_binding',time_s=now);break
                N=min(10,len(nominal_queue['rows']),cert.prefix_steps-cursor)
                pre=preflight_block(manager,cert,cursor,N,first_tick_done=True)
                require_preflight(pre,N)
                predictor=Predictor(sim,hand=obs.known_hand,normal_time_scale=1.05,
                    limits=cert._prefix_replay.limits,config=config)
                valid=True
                for k in range(N):
                    sp=cert.snapshots[cursor+k];tau=cert.commands[cursor+k]
                    pred=predictor.replay(sp,tau)
                    _,upper,_=predictor.local_power_rows(sp,tau,np.asarray(pre.rows[k]['theta_qp_J']))
                    if not pred.accepted or np.any(upper<-1e-8) or pre.first_guard_index is not None:
                        valid=False;break
                if valid:
                    result=batch_commit(sim,cert,cursor,N,policy_modes=['nominal']*N,
                        pending_commands=cert.commands[cursor:cursor+N])
                    for k,r in enumerate(nominal_queue['rows'][:N]):
                        r=dict(r);r.update(pre.rows[k]);r.update(force_target_current_N=10.,force_control_active=True)
                        rows.append(r)
                    nominal_queue['rows']=nominal_queue['rows'][N:]
                    blocks.append(dict(start_s=now,steps=N,kind='exact_nominal_payment_prefix',runtime=result.seconds))
                    manager=pre.manager;cursor+=N
                    last=cert.step(cursor-1,cert.snapshots[cursor-1],cert.identity)
                    ref=route_ref(cert,cursor,float(sim.data.time),'nominal-payment-successor')
                    manager.install_continuation(ref,float(sim.data.time),snapshot_signature(state(sim)),route_verifier)
                    if not nominal_queue['rows']:nominal_queue=None
                    write(out/'checkpoint.json',dict(time_s=float(sim.data.time),mode=manager.mode.value,
                        balances_J=state(sim).balances,accepted_blocks=len(blocks),raw_saved_through_s=last_checkpoint,
                        status='running_exact_nominal_payment_prefix'))
                    if float(sim.data.time)-last_checkpoint>=config.raw_checkpoint_period_s-1e-9:
                        np.savez_compressed(out/'physical_log.npz',**sim.power_observer.arrays())
                        for name,value in [('ticks',rows),('events',manager.events),('attempts',attempts),('inputs',inputs),
                            ('transfers',paid_jumps),('rounds',round_records),('track_refills',track_refills)]:write(out/(name+'.json'),value)
                        last_checkpoint=float(sim.data.time)
                    continue
                # An account/raw change may invalidate nominal optimality. No
                # cached command is applied: retain the valid paired backup and
                # compute a new current-state candidate below.
                nominal_queue=None
            elif manager.mode!=Mode.TRACK:
                nominal_queue=None
            if manager.mode in (Mode.TRACK,Mode.RECOVER):
                active=base.contact_active(now)
                contact_key=base.fingerprint()
                N=config.active_block_steps if active and contact_key in short_contact_programs else config.nominal_block_steps
                if active:
                    end=min(ep.end for ep in base.episodes if ep.start-1e-9<=now<=ep.end+1e-9)
                    N=min(N,max(1,round((end-now)/.001)))
                if not active and episode_index<len(schedule) and schedule[episode_index][1]>now+1e-9:
                    N=min(N,max(1,round((schedule[episode_index][1]-now)/.001)))
                future_starts=[ep.start for ep in base.episodes if ep.start>now+1e-9]
                if future_starts:N=min(N,max(1,round((min(future_starts)-now)/.001)))
                if not active and s.B_H<config.H_cap_J-obs.paid.config.balance_tolerance_J:
                    if obs.paid.contact.dwell_ready:
                        # Actual 10ms payment opportunities, never catch-up deposits.
                        N=min(N,config.nominal_block_steps)
                    elif obs.paid.contact.no_contact_since_s is not None:
                        due=obs.paid.contact.no_contact_since_s+config.no_contact_dwell_s
                        N=min(N,max(1,int(np.ceil((due-now)/.001-1e-8))))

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
                            if candidate_dispatch_mode(planned['rows'][k])=='candidate' and np.max(abs(old-new))>1e-10:
                                mismatch=True;break
                    if N>config.active_block_steps and (pre.first_guard_index is not None or mismatch):
                        attempts.append(dict(time_s=now,N=N,reason='shorten_before_queue_commit'));N=100 if N>100 else config.active_block_steps;continue
                    if mismatch:failure=dict(stage='queued_QP_shape_inconsistency',time_s=now);break
                    # Recheck exact zero-optimum rows with the ACTUAL preflight theta.
                    predictor=Predictor(sim,hand=built['program'],normal_time_scale=1.05,config=config,limits=proposed._prefix_replay.limits)
                    for k,r in enumerate(planned['rows']):
                        if candidate_dispatch_mode(r)=='candidate' or pre.policy_modes[k]=='pending':continue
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
                modes=[candidate_dispatch_mode(r) for r in planned['rows']]
                if pre.first_guard_index is not None:
                    modes[pre.first_guard_index:]=['pending']*(N-pre.first_guard_index)
                if (manager.mode==Mode.TRACK and not active and obs.paid.contact.dwell_ready
                    and s.B_H<config.H_cap_J-obs.paid.config.balance_tolerance_J and N>10
                    and all(r['qp_delta_peak_Nm']<=1e-10 and r['qp_status']=='solved_nominal' for r in planned['rows'])
                    and pre.first_guard_index is None):
                    nominal_queue=dict(rows=planned['rows'][10:])
                    N=10
                    pre=preflight_block(manager,cert,0,N,first_tick_done=True)
                    require_preflight(pre,N);modes=modes[:N]
                    planned['rows']=planned['rows'][:N]
                result=batch_commit(sim,cert,0,N,policy_modes=modes,pending_commands=cert.commands[:N])
                blocks.append(dict(start_s=now,steps=N,planning_s=planned['seconds'],tail_s=built['seconds'],runtime=result.seconds))
                manager=pre.manager;cursor=N;last=cert.step(N-1,cert.snapshots[N-1],cert.identity)
                for k,r in enumerate(planned['rows']):
                    r.update(pre.rows[k]);r['force_target_current_N']=10. if r['mode']=='Track' else None
                    r['force_control_active']=r['mode']=='Track';r['pending_command']=modes[k]=='pending'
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
                print('BLOCK',len(blocks),float(sim.data.time)-t0,manager.mode.value,state(sim).balances.tolist(),
                    'QP_last_peak',max([r.get('qp_delta_peak_Nm',0.) for r in rows[-100:]],default=0.),flush=True)
            write(out/'checkpoint.json',dict(time_s=float(sim.data.time),mode=manager.mode.value,
                balances_J=state(sim).balances,accepted_blocks=len(blocks),raw_saved_through_s=last_checkpoint,
                status='running_verified_prefix; full native checkpoint every 5 simulated seconds'))
            if float(sim.data.time)-last_checkpoint>=config.raw_checkpoint_period_s-1e-9:
                np.savez_compressed(out/'physical_log.npz',**sim.power_observer.arrays())
                write(out/'ticks.json',rows);write(out/'events.json',manager.events)
                write(out/'attempts.json',attempts);write(out/'inputs.json',inputs);write(out/'transfers.json',paid_jumps)
                write(out/'rounds.json',round_records);write(out/'track_refills.json',track_refills)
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
    write(out/'rounds.json',round_records);write(out/'track_refills.json',track_refills)
    write(out/'round_waits.json',round_wait_events)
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
        source_base_commit='302770c7e50da06715c8100db4f89c4b2f1a4649',initial_time_s=t0,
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
        Track_force_hard_band=bool(not track.any() or (force_lower_satisfied(arrays['task_force'][track,2],config.Track_force_low_N) and
            (getattr(config,'native_force_upper_advisory',False) or np.all(arrays['task_force'][track,2]<=15.+1e-7)))),
        no_unverified_dissipation_credits=not np.any(arrays['c_T']) and not np.any(arrays['c_R']),
        no_paid_transfer_in_contact=all(not p['contact_active'] and p['mode'] in ('Track','Yield') and p.get('no_contact_duration_s',0.)>=config.no_contact_dwell_s-1e-9 for p in paid_jumps),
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
    if getattr(config,'native_force_upper_advisory',False):
        checks['native_advisory_diagnostics_complete']=all(np.isfinite(arrays[k]).all() for k in
            ('native_Fn_margin_N','native_Fn_end_N','native_Fn_end_margin_N','contact_booked_credit_W'))
        summary['native_force_policy']=dict(upper_target_N=15.,native_upper_advisory=True,
            affine_upper_retained=True,actual_Fn_max_N=float(arrays['task_force'][:,2].max()),
            actual_endpoint_max_N=float(arrays['native_Fn_end_N'].max()),
            actual_over_15_native_steps=int(np.sum(arrays['task_force'][:,2]>15.)),
            task_credit_J=float(np.sum(arrays['c_T'])*.00025),
            contact_reference_events=getattr(sim.controller,'contact_policy_events',[]))
    guards=[e for e in manager.events if e['kind']=='human_guard_brake']
    strong=episodes.get('strong');human_guard=next((e for e in guards if strong and strong['start_s']<=e['time']<=strong['end_s']+.2),None)
    summary['strong_human_guard_time_s']=None if human_guard is None else human_guard['time']
    if human_guard:
        summary['strong_pre_guard_correction_steps']=sum(r['mode']=='Track' and r.get('qp_delta_peak_Nm',0.)>config.intervention_epsilon_Nm and strong['start_s']<=r['t_s']<human_guard['time'] for r in rows)
    full=dict(one_actual_nominal_turn=measured_turns>=.98,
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
        if not config.include_yield_followup:
            dt=float(entry_cert.metadata['native_step_s']);n=entry_cert._prefix_replay.timing.control_interval
            count=round(horizon/dt);expected=slice(entry_cursor*n,entry_cursor*n+count)
            indices=np.flatnonzero((arrays['t']>=begin-1e-9)&(arrays['t']<begin+horizon-1e-9))
            matched=(len(indices)==count and count>0 and all(np.array_equal(arrays[a][indices],entry_cert.trace[b][expected])
                for a,b in [('t','t'),('human_point','human_point'),('human_force','human_force'),('tau_a','tau_a'),('p_H','pH')]))
            points=arrays['human_point'][indices];power=arrays['p_H'][indices]
            compliance[kind]=dict(verified=bool(matched),actual_strict_yield_coverage_verified=bool(matched),
                horizon_s=horizon,native_samples=count,entry_time_s=begin,
                actual_deflection_peak_m=float(np.linalg.norm(points-points[0],axis=1).max()) if len(points) else None,
                actual_max_positive_p_H_W=float(max(0.,power.max())) if len(power) else None,
                actual_positive_human_work_J=float(np.maximum(power,0).sum()*dt),
                actual_signed_human_work_J=float(power.sum()*dt),
                actual_minimum_E_c_J=float(arrays['E_c'][indices].min()) if len(indices) else None,
                actual_minimum_B_H_J=float(arrays['B_H'][indices].min()) if len(indices) else None,
                scope='actual finite fixed-piY observation only; displacement includes coast; no new input or counterfactual',
                active_terminal_backdrive_trial=False if kind=='TerminalYield' else None)
            continue
        comparison='same entry without added secondary window'
        try:
            metrics,counter=compare_yield_without_secondary(sim,entry_cert,entry_cursor,without,arrays,
                horizon_s=horizon,return_trace=True)
            metrics['comparison_scope']=comparison
            np.savez_compressed(out/('counterfactual_'+kind+'.npz'),**counter)
            compliance[kind]=metrics
        except (ValueError,RuntimeError) as exc:
            compliance[kind]=dict(verified=False,first_failure=str(exc),horizon_s=horizon)
    write(out/'yield_compliance.json',compliance)
    summary['yield_compliance']=compliance
    # Declare a one-millimetre extra-displacement threshold, distinct from coast.
    motion=dict(ordinary=compliance.get('Yield',{}).get('actual_minus_without_secondary_peak_m',0.),
        terminal=compliance.get('TerminalYield',{}).get('actual_minus_without_secondary_peak_m',0.))
    if config.include_yield_followup:
        full['ordinary_Yield_movable']=motion['ordinary']>=.001
        full['terminal_Yield_movable']=motion['terminal']>=.001
    else:
        # A new post-latch touch would violate the requested all-onsets-full-
        # Track gate. Preserve piY and its physical/power checks; active motion
        # coverage remains an explicitly reported comparison, not a new input.
        full['fixed_Yield_dispatch_retained']=bool(yi.any() and all(
            r['policy_mode']=='fixed_yield' for r in rows if r['mode'] in ('Yield','TerminalYield'))
            and all(v.get('verified',False) for v in compliance.values()))
        full['only_gated_primary_input_windows']=all(
            any(abs(ep.start-i['time_s'])<=1e-9 and abs(ep.end-i['end_s'])<=1e-9 for i in inputs)
            for ep in sim.power_observer.known_hand.episodes)
        summary['Yield_motion_scope']=dict(secondary_windows_added=False,
            actual_deflection_peak_m={k:v.get('actual_deflection_peak_m') for k,v in compliance.items()},no_counterfactual=True,
            terminal_scope='quiet finite observation; previous Stage8 active compliance evidence retained; same piY')
    full['all_actual_rounds_full_and_dwelled']=(len(round_records)==len(schedule) and all(r['actual_gate_pass'] and r['no_contact_duration_s']>=config.no_contact_dwell_s-1e-9 for r in round_records))
    summary['rounds']=round_records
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



def configured_rounds(*,brake_duration_profile='extended',include_yield_followup=False,**kwargs):
    c=replace(RoundsConfig(**kwargs),include_yield_followup=bool(include_yield_followup))
    if brake_duration_profile=='extended':
        return replace(c,brake_durations_s=(.08,.12,.16,.24,.32,.40,.48,.64))
    if brake_duration_profile=='legacy':return c
    raise ValueError('declared legacy or extended fixed-law duration family required')


def main(argv=None):
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('--out',required=True,type=Path)
    p.add_argument('--probe-medium',action='store_true')
    p.add_argument('--medium-strength-scale',type=float,default=2.)
    p.add_argument('--strong-strength-scale',type=float,default=1.)
    p.add_argument('--maximum-s',type=float,default=150.)
    p.add_argument('--brake-duration-profile',choices=('legacy','extended'),default='extended')
    p.add_argument('--yield-followup',action='store_true',help='legacy diagnostic only: add un-gated fixed-Yield compliance touches')
    a=p.parse_args(argv)
    c=configured_rounds(brake_duration_profile=a.brake_duration_profile,include_yield_followup=a.yield_followup,medium_strength_scale=a.medium_strength_scale,strong_strength_scale=a.strong_strength_scale,maximum_s=a.maximum_s)
    if a.probe_medium:
        c=replace(c,episode_names=('medium',),medium_start_s=.301,entry_phase_rad=3.7,
            finish_after_rounds=True,maximum_s=min(a.maximum_s,6.))
    sources=a.out.with_name(a.out.name+'_sources');sources.mkdir(parents=True,exist_ok=False)
    hashes={}
    for path in Path(__file__).parent.glob('*.py'):
        shutil.copyfile(path,sources/path.name);hashes[path.name]=hashlib.sha256(path.read_bytes()).hexdigest()
    write(a.out.with_name(a.out.name+'_invocation.json'),dict(config=asdict(c),
        source_head=subprocess.check_output(['git','rev-parse','HEAD'],text=True).strip(),
        source_sha256=hashes,executed_sources=str(sources),
        reproduction='python -m kuka_table_sim.stage9_study '+ ' '.join(__import__('sys').argv[1:]),
        scope='component-only independent medium fixture' if a.probe_medium else 'single continuous actual native mission'))
    result=run(a.out,c)
    return 0 if result.get('passed') or a.probe_medium and result.get('prefix_verified') else 2


if __name__=='__main__':raise SystemExit(main())
