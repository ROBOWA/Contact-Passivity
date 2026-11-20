"""Isolated paid-refill/Recover proposal helpers for the continuous demo.

No actual simulator, ledger, controller or supervisor is advanced here. The
owner executes admitted waiting/Recover commands, guards post-transfer actual
balances and checks measured handoff; these helpers never create acceptance.
"""
from dataclasses import replace, asdict
import math
from time import perf_counter

import numpy as np

from .common_brake import BrakeConfig,CommonBrakeRollout
from .compliant_yield import apply_torque_limits,requested_yield_torque
from .demo_runtime import controller_state_hash
from .demo_supervision import clone_supervisor,preflight_block,route_ref,route_verifier
from .dual_fast_step import FastReplay,snapshot_signature,configured_fast_limits
from .dual_supervisor import Mode
from .human_activity import human_branch_status
from .paid_recovery import TransferVerification
from .recover_reference import RecoverCircularForceController,RecoveryConfig,tcp_kinematics
from .recovery_certificate import ExactRecoveryCertificate,rebase_certificate
from .recovery_study import HANDOFF,funding_budget


def refill_wait_steps(gap_J,rate_J_s,slow_period_s=.01,fast_period_s=.001):
    if not all(math.isfinite(x) for x in (gap_J,rate_J_s,slow_period_s,fast_period_s)) or gap_J<0:
        raise ValueError('finite nonnegative refill gap required')
    if min(rate_J_s,slow_period_s,fast_period_s)<=0:
        raise ValueError('positive refill rate and simulation periods required')
    ratio=slow_period_s/fast_period_s
    if abs(ratio-round(ratio))>1e-9:raise ValueError('slow period must align with fast steps')
    payments=math.ceil(gap_J/(rate_J_s*slow_period_s))
    return max(0,payments-1)*round(ratio)


def _certify_fixed_yield_wait(cert,wait_steps,verified_commands,power_tolerance_W):
    """Bind genuine piY wait labels to a new immutable certificate.

The private native planner produced these actual processed piY commands;
the exact certificate independently replayed the same commands. Actual
runtime dispatch still verifies the current fixed policy and input graph.
"""
    if not isinstance(wait_steps,(int,np.integer)) or not 0<=wait_steps<=cert.prefix_steps:
        raise ValueError('fixed-Yield wait must fit the verified prefix')
    if not wait_steps:return cert
    if not np.array_equal(cert.commands[:wait_steps],np.asarray(verified_commands)[:wait_steps]):
        raise ValueError('fixed-Yield wait differs from verified native piY commands')
    n=cert._prefix_replay.timing.control_interval
    if np.max(cert.trace['pH'][:n*wait_steps])>power_tolerance_W:
        raise ValueError('fixed-Yield waiting prefix has positive human power')
    phases=('Yield',)*wait_steps+cert.phases[wait_steps:]
    trace=dict(cert.trace)
    phase=np.asarray(trace.get('phase',np.repeat(cert.phases,n))).copy()
    phase[:n*wait_steps]='Yield';phase.flags.writeable=False;trace['phase']=phase
    metadata=dict(cert.metadata,fixed_yield_wait_steps=int(wait_steps),
        fixed_yield_wait_scope='verified continuing piY, not a new Yield entry')
    return ExactRecoveryCertificate(cert.feasible,cert.first_failure,cert.identity,cert.snapshots,
        cert.commands,cert.requested_commands,phases,trace,cert.prefix_steps,cert.terminal,
        cert.immediate_brakes,cert.seconds,metadata,cert.boundary_state_ids,cert._common,cert._prefix_replay,cert.objective_records)


def _prepare_recovery_candidate(sim,base,manager,config,cache,reference_config):
    """Return ({cert,program,detail}, None), or (None, first_failure)."""
    from .continuous_demo import private_clone,state,physical_nominal,advance_private,Predictor
    started=perf_counter();now=float(sim.data.time)
    if manager.terminal_latched or manager.mode!=Mode.YIELD:
        return None,dict(stage='recovery_prepare',reason='ordinary nonterminal Yield required')
    if base.contact_active(now):
        return None,dict(stage='recovery_prepare',reason='known contact remains active')
    pending=[dict(start_s=e.start,end_s=e.end) for e in base.episodes if e.end>now+1e-9]
    if pending:
        return None,dict(stage='recovery_prepare_pending_known_contact',
            reason='conditional no-human recovery must wait for committed future contact and actual dwell',
            pending_windows=pending,
            earliest_planned_clearance_s=max(e['end_s'] for e in pending)+config.no_contact_dwell_s)
    gap=max(0.,config.B_target_J-sim.power_observer.ledger.state.B_H)
    wait=refill_wait_steps(gap,config.transfer_rate_J_s)+getattr(config,'first_payment_delay_steps',0)
    branch=private_clone(sim,base)
    common=CommonBrakeRollout(branch,hand=base,config=BrakeConfig(yield_duration_s=config.yield_s,
        limits=configured_fast_limits(config)))
    truth=FastReplay(branch,hand=base,sim_truth=True,limits=common.config.limits)
    predictor=Predictor(branch,hand=base,normal_time_scale=1.05,
                        limits=common.config.limits,config=config)
    commands=[];rows=[];hashes=[controller_state_hash(branch.controller)]
    recovery_start=None;track_start=None;gate=None
    tolerances=np.array([HANDOFF[k] for k in ('position_m','velocity_m_s','acceleration_m_s2','force_N')])
    for k in range(wait+6000):
        s=state(branch);t=float(branch.data.time);ctrl=None
        if k<wait:
            d,*_=common._evaluate(s)
            request=requested_yield_torque(branch.model,d,branch.arm);status='RefillWait'
        else:
            if recovery_start is None:
                d,*_=common._evaluate(s)
                branch.controller=RecoverCircularForceController.from_controller(branch.controller,d,
                    config=reference_config)
                hashes[-1]=controller_state_hash(branch.controller)
                recovery_start=t
            request,ctrl=physical_nominal(branch,s,common);status=ctrl.recovery_status
        tau=apply_torque_limits(request,s.previous,branch.arm.torque_limit,
                               np.asarray(common.config.limits.slew_Nm_s),.001)
        true=truth.replay(s,tau);pred=predictor.replay(s,tau)
        if not true.accepted or not pred.accepted:
            failure=dict(stage='recovery_native_prefix',time_s=t,status=status,
                truth_reasons=true.reasons,predictor_reasons=pred.reasons,
                sample_snapshot_sha256=snapshot_signature(s))
            # Diagnosis only: preserve the exact rejection and original limits.
            for label,checker,result in (('truth',truth,true),('predictor',predictor,pred)):
                if not result.trace:continue
                residual,names,tolerances,raw=checker.hard_values(s,result.trace)
                j=int(np.argmax(residual))
                failure[label+'_limiting_row']=dict(name=names[j],raw_residual=float(raw[j]),
                    tolerance=float(tolerances[j]),violation_after_tolerance=float(residual[j]))
                failure[label+'_force_range_N']=[float(result.trace['Fn'].min()),float(result.trace['Fn'].max())]
                failure[label+'_endpoint_force_range_N']=[float(result.trace['Fn_end'].min()),float(result.trace['Fn_end'].max())]
            return None,failure
        if np.any(true.trace['human_force']):
            return None,dict(stage='recovery_native_prefix',time_s=t,reason='conditional no-human prefix violated')
        if ctrl is not None:
            ctrl.filter_intervened=bool(np.max(abs(tau-request))>1e-10)
        advance_private(branch,tau,true,ctrl)
        commands.append(tau);hashes.append(controller_state_hash(branch.controller))
        row=dict(t_s=t,status=status,requested_Nm=request,applied_Nm=tau,
            phase=float(branch.controller.circle_phase),native_prefix_valid=True,
            predictor_hard_valid=True,model_prefix_debit_error_J=float(abs(pred.trace['debit']-true.trace['debit']).max()))
        if ctrl is not None:
            d,*_=common._evaluate(state(branch));kin=tcp_kinematics(branch.model,d,branch.controller.tcp)
            force=float(common.replay.task.sample(d)['F'][2]);target=float(branch.controller._force_desired(float(branch.data.time)))
            row.update(actual_x=kin[0],actual_v=kin[1],actual_a=kin[2],actual_force_N=force,
                       target_force_N=target,force_target_N=target)
            reference=branch.controller.recovery_reference
            if reference is None:
                gate=None;row.update(handoff_sample_pass=False,handoff_window_ready=False)
            else:
                ref=reference.sample(float(branch.data.time))
                errors=np.array([np.linalg.norm((kin[0]-ref.position)[:2]),np.linalg.norm(kin[1]-ref.velocity),
                                 np.linalg.norm(kin[2]-ref.acceleration),abs(force-target)])
                good=status=='Track' and bool(np.all(errors<=tolerances))
                gate=(float(branch.data.time) if gate is None else gate) if good else None
                if gate is not None and float(branch.data.time)-gate>=HANDOFF['dwell_s']-1e-9 and track_start is None:
                    track_start=float(branch.data.time)
                row.update(reference_x=ref.position,reference_v=ref.velocity,reference_a=ref.acceleration,
                    handoff_errors=errors,handoff_sample_pass=good,
                    handoff_window_ready=gate is not None and float(branch.data.time)-gate>=HANDOFF['dwell_s']-1e-9)
        rows.append(row)
        if track_start is not None and float(branch.data.time)-track_start>=.2-1e-9:break
    if track_start is None:
        return None,dict(stage='recovery_capture',reason='no measured Track handoff within finite 6 s connector horizon',last_rows=rows[-2:])
    built,failure=cache.build(sim,base,np.asarray(commands),config,reference='Recover')
    if failure:return None,dict(stage='recovery_joint_tail',detail=failure)
    try:
        certificate=_certify_fixed_yield_wait(built['cert'],wait,np.asarray(commands),
                                             manager.config.yield_power_tolerance_W)
    except ValueError as exc:
        return None,dict(stage='recovery_wait_policy_binding',reason=str(exc))
    detail=dict(wait_steps=wait,waitSteps=wait,recovery_start_s=recovery_start,recoveryStart=recovery_start,
        track_start_s=track_start,trackStart=track_start,
        rows=rows,controller_hashes=hashes,controllerHash=hashes[-1],planned_steps=len(commands),
        planned_native_log=branch.power_observer.arrays(),handoff_tolerances=HANDOFF,
        initial_gap_J=gap,whole_prefix_no_human=True,reference_config=asdict(reference_config),seconds=perf_counter()-started,
        scope='isolated original-model nominal prefix; independent mismatched predictor hard gate; no actual transitions')
    return dict(cert=certificate,program=built['program'],detail=detail),None



def prepare_recovery(sim,base,manager,config,cache):
    """Transactional whole-path search; rejected private trials cannot pay/move.

    The legacy setting preserves the archived Stage 7 reference exactly. The
    explicitly selected Stage 8 policy first captures orientation/posture C2,
    then approaches slowly, with every trial independently replayed against the
    unchanged original plant, actuator and hard prefix/successor gates.
    """
    policy=getattr(config,'recovery_policy','legacy')
    if policy=='legacy':
        return _prepare_recovery_candidate(sim,base,manager,config,cache,
            RecoveryConfig(connector_duration_s=1.2,force_ramp_s=1.2))
    elif policy=='verified_capture':
        candidates=tuple(RecoveryConfig(connector_duration_s=1.2,force_ramp_s=1.2,
            pose_capture_s=capture,approach_speed_scale=scale)
            for capture,scale in ((.6,.4),(1.,.4),(1.,.2)))
    else:
        return None,dict(stage='recovery_policy',reason='unknown recovery policy '+str(policy))
    trials=[]
    for candidate_config in candidates:
        result,failure=_prepare_recovery_candidate(sim,base,manager,config,cache,candidate_config)
        trials.append(dict(reference_config=asdict(candidate_config),accepted=result is not None,
                           first_failure=failure))
        if result is not None:
            result['detail']['candidate_trials']=trials
            result['detail']['recovery_policy']=policy
            return result,None
    return None,dict(stage='recovery_candidate_search_exhausted',recovery_policy=policy,
                     candidate_trials=trials,first_failure=trials[0]['first_failure'],
                     reason='all fully isolated reference candidates rejected; actual state and accounts unchanged')

def _rate_admission(cert,manager,config):
    """Conservative scalar envelope first, then exact hypothetical theta stream."""
    n=cert._prefix_replay.timing.control_interval;count=cert.prefix_steps
    if not count:return True,dict(method='empty_recover_prefix')
    fast=np.array([s.balances for s in cert.snapshots[:count]])
    Pa=np.asarray(cert.trace['Pa'][::n][:count])
    if cert.snapshots[0].controller_accounting=='gravity_settled':
        if 'P_g_instantaneous' not in cert.trace:
            return False,dict(method='gravity_rate_trace_missing')
        Pa=Pa-np.asarray(cert.trace['P_g_instantaneous'][::n][:count])
        # Match the sampled soft row's frozen instantaneous overflow branch.
        # Native discrete cap/spill remains independently checked in cert.
        cap=np.array([s.E_cap is not None and s.E_c>=s.E_cap-1e-12
                      for s in cert.snapshots[:count]])
        Pa=np.where(cap&(Pa<0.),0.,Pa)
    elif 'spill' in cert.trace:
        Pa=Pa+cert.trace['spill'][::n,0][:count]/float(cert.metadata['native_step_s'])
    if np.any(cert.trace['human_force'][:n*count]):
        return False,dict(method='no_human_contract_failed')
    common=getattr(cert,'_common',None)
    branch_bound=common is not None and hasattr(common,'hand')
    dt=float(cert.metadata['native_step_s']);start=float(cert.snapshots[0].state[0])
    branch_times=(np.r_[cert.trace['t'][:n*count],cert.snapshots[count].state[0]]
                  if 't' in cert.trace else start+np.arange(n*count+1)*dt)
    inactive=branch_bound and all(human_branch_status(common.hand,t)['definitely_inactive'] for t in branch_times)
    if not inactive:
        # This helper certifies a conditional NO-CONTACT nominal recovery;
        # a zero force/power sample does not establish that contract.
        return False,dict(method='no_human_branch_contract_failed',
            reason='structured current-time inactive branch required; active/unknown port needs its full human row')
    native=cert.trace['balances'];suffix_min=np.minimum.accumulate(native[::-1],axis=0)[::-1]
    reserve_bounds=np.maximum(0.,fast-suffix_min[::n][:count]).max(axis=0)
    etas=np.array([config.eta_E_J,config.eta_H_J])
    bounds=[reserve_bounds+etas,np.asarray(manager.theta_qp)]
    if manager.theta_sw is not None:bounds.append(np.asarray(manager.theta_sw))
    bounds.extend(np.array([item[3].R_E_J,item[3].R_H_J])+etas for item in manager._queue)
    upper=np.vstack(bounds).max(axis=0)
    Emargin=config.lambda_E*(fast[:,0]-upper[0])-Pa
    Hmargin=np.zeros(count)  # inactive human slack/row is omitted, exactly
    guard_upper=upper.copy()
    raw_H=[reserve_bounds[1]+etas[1]]
    if manager.theta_sw is not None:raw_H.append(float(manager.theta_sw[1]))
    raw_H.extend(item[3].R_H_J+etas[1] for item in manager._queue)
    guard_upper[1]=max(raw_H)  # raw H guard is retained, not shaped H slack
    if np.all(fast>guard_upper) and np.all(Emargin>=-1e-8):
        return True,dict(method='global_theta_envelope',theta_bound_J=upper,
            E_margin_min=float(Emargin.min()),H_margin_min=0.,human_soft_row_disabled=True,
            guard_bound_J=guard_upper,hypothetical=True)
    hypothetical=clone_supervisor(manager);hypothetical.mode=Mode.RECOVER
    # This object is a forecast only. No actual mode event or balance is edited.
    first=cert.snapshots[0];now=float(first.state[0])
    ref=route_ref(cert,0,now,'hypothetical-all-paid-Recover')
    hypothetical.continuation=ref
    if hypothetical._last_tick is not None and abs(hypothetical._last_tick-now)<1e-9:
        # An actual pre-transfer tick cannot certify this hypothetical paid
        # state. Rewind ONLY this shadow clock one fast step and re-evaluate.
        hypothetical._last_tick=now-hypothetical.config.fast_period_s
    try:forecast=preflight_block(hypothetical,cert,0,count)
    except (ValueError,RuntimeError) as exc:
        return False,dict(method='pointwise_hypothetical',reason=str(exc),hypothetical=True)
    if forecast.count!=count or forecast.first_guard_index is not None or forecast.manager.failure:
        return False,dict(method='pointwise_hypothetical',guard_index=forecast.first_guard_index,
            reason=forecast.manager.failure or 'hypothetical raw guard fires',hypothetical=True)
    theta=np.asarray([r['theta_qp_J'] for r in forecast.rows])
    Emargin=config.lambda_E*(fast[:,0]-theta[:,0])-Pa
    qp_active=np.array([r.get('qp_allowed',True) for r in forecast.rows],dtype=bool)
    Emargin=np.where(qp_active,Emargin,0.)
    Hmargin=np.zeros(count)
    valid=bool(np.all(Emargin>=-1e-8))
    return valid,dict(method='pointwise_hypothetical',E_margin_min=float(Emargin.min()),
        H_margin_min=0.,human_soft_row_disabled=True,hypothetical=True,global_bound_failed=True)


def transfer_admission(proposal,cert,cursor,manager,config,*,diagnostics=None):
    """Read-only PaidRecovery callback; return admitted post-delta certificate."""
    snapshot=cert.snapshots[cursor];reason='';rebased=None;valid=False;info={}
    try:
        if manager.terminal_latched or manager.mode!=Mode.YIELD:
            raise ValueError('paid admission requires ordinary nonterminal Yield')
        if (proposal.delta_J<0 or proposal.full_remaining_refill_J<proposal.delta_J
            or abs(float(snapshot.state[0])-proposal.time_s)>1e-8):
            raise ValueError('invalid paid amount or proposal time')
        if (snapshot_signature(snapshot)!=proposal.state_signature
            or snapshot.balances[0]!=proposal.before_b_E_J or snapshot.B_H!=proposal.before_B_H_J):
            raise ValueError('transfer proposal does not match exact covered boundary')
        post=replace(snapshot,E_c=snapshot.E_c-proposal.delta_J,B_H=snapshot.B_H+proposal.delta_J)
        full=replace(snapshot,E_c=snapshot.E_c-proposal.full_remaining_refill_J,
                     B_H=snapshot.B_H+proposal.full_remaining_refill_J)
        if snapshot.H_cap is not None and full.B_H>snapshot.H_cap:
            raise ValueError('whole refill exceeds actual human cap')
        rebased=rebase_certificate(cert,cursor,post);all_paid=rebase_certificate(cert,cursor,full)
        if not rebased.feasible or not all_paid.feasible:
            raise ValueError('whole account/joint continuation failed: '+str(rebased.first_failure or all_paid.first_failure))
        valid,info=_rate_admission(all_paid,manager,config)
        if not valid:reason='whole-prefix nominal QP admission failed: '+str(info)
        if (post.balances[0],post.B_H)!=(proposal.post_b_E_J,proposal.post_B_H_J):
            valid=False;reason='projected account arithmetic mismatch'
    except (ValueError,RuntimeError) as exc:reason=str(exc);valid=False
    if diagnostics is not None:
        diagnostics.append(dict(time_s=proposal.time_s,delta_J=proposal.delta_J,valid=valid,
                                first_failure=reason,admission=info))
    return TransferVerification(valid,proposal.state_signature,proposal.time_s,
        proposal.post_b_E_J,proposal.post_B_H_J,proposal.funding.plan_id,
        valid,valid,valid,valid,'post-paid-full-recover-route' if valid else '',
        rebased if valid else None,reason)
