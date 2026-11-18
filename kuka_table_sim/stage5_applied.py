"""Independent short applied Stage5 boundary fixtures; accepted demo unchanged.

Each fixture starts from an actual on-cycle snapshot with explicit initial
budgets. Direct forces are not spring/damper contacts. A command is applied
only after original-model prefix AND successor common-tail admission. Failed
proposals use the still-valid current suffix; unsupported inputs halt a fixture.
"""
from dataclasses import asdict,dataclass,replace
from pathlib import Path
from time import perf_counter
import argparse,copy,hashlib,json,subprocess

import mujoco
import numpy as np

from .common_brake import AugmentedBrakeState,BrakeConfig
from .compliant_yield import apply_torque_limits,requested_yield_torque
from .continuous_demo import DemoConfig,write,shape_schedule
from .demo_qp import candidate
from .dual_candidate_qp import tracking_hessian
from .stage5_feasibility import HardProblem,diagnose_hard_rows,save_problem
from .compliant_yield import replay_fixed_yield
from .demo_runtime import controller_state_hash
from .demo_supervision import preflight_block,route_ref,route_verifier
from .dual_fast_step import FastSnapshot,FastLimits,snapshot_signature,model_signature
from .dual_ledger import DualLedgerObserver,LedgerConfig
from .dual_supervisor import SupervisorConfig,ReserveMessage,SettledBalances,Mode
from .energy_state import HybridSnapshot,controller_bytes,controller_from_bytes
from .oracle_physics import integration_state,restore_state,HumanPort
from .recovery_certificate import RouteIdentity,certify_route
from .recovery_supervisor import RecoverySupervisor
from .stage3_supervised_study import prepare_entry
from .stage5_wrench import DirectSmoothWrench,DirectFastReplay,DirectCommonBrakeRollout,DirectKnownHumanForce

BASE='e2cce534871ed9eff351373757255886e32cd224'

@dataclass(frozen=True)
class AppliedCase:
    case_id:str
    body:str='link5'
    local_m:tuple=(0.,.04,.12)
    direction_world:tuple=(0.,1.,0.)
    magnitude_N:float=.2
    phase_offset_s:float=0.
    ramp_s:float=.05
    hold_s:float=.1
    track_s:float=.24
    predictor_scale:float=1.05
    force_calibration:float=1.
    budget_variant:str='nominal'
    fault:str|None=None
    packet_latency_s:float|None=None
    slow_period_s:float=.01
    expected:str='finite applied or explicit unsupported halt; no uniform envelope'

class PacketSupervisor(RecoverySupervisor):
    """Test transport only. Guard/shaping/state-policy methods remain inherited."""
    def __init__(self,*a,packet_latency_s=None,**kw):
        super().__init__(*a,**kw);self.packet_latency_s=packet_latency_s
    def schedule_reserve(self,message,now):
        if self.packet_latency_s is not None:
            message=replace(message,available_at=message.sent_at+self.packet_latency_s)
        return super().schedule_reserve(message,now)

class Predictor(DirectFastReplay):
    def local_power_rows(self,snapshot,nominal,theta_qp,*args,**kw):
        return super().local_power_rows(snapshot,nominal,theta_qp,(4.,4.),200.)

def state(sim):return FastSnapshot.capture(sim,sim.power_observer.ledger)

def observer(sim,cfg,hand,ledger=None):
    old=sim.data.qfrc_applied.copy();sim.data.qfrc_applied[:]=0
    channel=DirectKnownHumanForce(sim,force_fn=hand)
    sim.data.qfrc_applied[:]=old
    ob=DualLedgerObserver(sim,cfg,human=channel,predictor_normal_time_scale=1.05)
    if ledger is not None:ob.ledger=copy.deepcopy(ledger)
    sim.power_observer=ob;sim.disturbance=channel.apply
    return ob

def clone(sim,hand):
    snapshot=HybridSnapshot.capture(sim,sim.power_observer.ledger.state.E_c,sim.data.qfrc_actuator,np.zeros(7))
    branch=snapshot.fork(sim);branch.data.qfrc_actuator[:]=snapshot.previous
    observer(branch,sim.power_observer.ledger.config,hand,sim.power_observer.ledger)
    return branch

def nominal(sim,current,common):
    d,*_=common._evaluate(current)
    controller=controller_from_bytes(controller_bytes(sim.controller),sim.model)
    requested=controller.compute(d)
    return requested,controller

def held_advance(sim,tau,original=None):
    original=sim.controller if original is None else original
    class Held:
        tau_cmd=np.asarray(tau).copy()
        def compute(self,data):return np.asarray(tau).copy()
        def __getattr__(self,name):return getattr(original,name)
    sim.controller=Held()
    try:sim.advance(sim.timing.control_interval)
    finally:sim.controller=original

def plan_prefix(sim,hand,count,thetas,case,config,*,zero_only=False,fault=None,diagnostics_dir=None,raw_thresholds=None):
    b=clone(sim,hand);bc=BrakeConfig(yield_duration_s=config.yield_s)
    common=DirectCommonBrakeRollout(b,hand=hand,config=bc)
    limits=replace(bc.limits,force_low_N=config.Track_force_low_N)
    truth=DirectFastReplay(b,hand=hand,sim_truth=True,limits=limits)
    phand=replace(hand,magnitude_N=hand.magnitude_N*case.force_calibration)
    predictor=Predictor(b,hand=phand,normal_time_scale=case.predictor_scale,limits=limits)
    commands=[];rows=[];stop=None
    if raw_thresholds is not None and len(raw_thresholds)!=count:raise ValueError('raw guard schedule must cover proposal')
    for k in range(count):
        current=state(b);now=float(b.data.time)
        if raw_thresholds is not None:
            raw=np.asarray(raw_thresholds[k],float)
            guard='controller' if current.balances[0]<=raw[0] else 'human' if current.B_H<=raw[1] else None
            if guard is not None:
                stop=dict(time_s=now,index=k,guard=guard,provisional_settled_balances_J=current.balances,
                    raw_theta_J=raw,scope='known queued packet before prospective QP')
                break
        request,ctrl=nominal(b,current,common)
        base=apply_torque_limits(request,current.previous,b.arm.torque_limit,np.array(bc.limits.slew_Nm_s),.001)
        if zero_only:
            center=predictor.replay(current,base);_,upper,_=predictor.local_power_rows(current,base,thetas[k])
            if not center.accepted or np.any(upper<-1e-8):return None,dict(stage='shorten_zero_only',future_tick_s=now)
        result,qp,reason=candidate(b,current,base,hand,thetas[k],predictor,truth,fault=fault if k==0 else None)
        row=dict(t_s=now,qp=qp,qp_delta_peak_Nm=qp.get('delta_peak_Nm',0.),qp_status=qp['status'],requested_Nm=request,
            force_target_N=float(ctrl._force_desired(now)),reference_x=ctrl.x_d.copy(),phase=float(ctrl.circle_phase))
        if reason:
            diagnostic_path=None
            if diagnostics_dir is not None and fault!='qp_hard_infeasible':
                linear=predictor.linearize(current,base);soft_A,soft_upper,soft_info=predictor.local_power_rows(current,base,thetas[k])
                H=tracking_hessian(np.diag(1./b.arm.torque_limit**2),linear['Jlin'],linear['Jang'],linear['L'],10.*np.eye(3),.1)
                problem=HardProblem(base,current.previous,b.arm.torque_limit,np.array(limits.slew_Nm_s),.001,
                    linear['hard_A'],linear['hard_upper'],tuple(linear['hard_names']),linear['hard_tolerances'])
                folder=Path(diagnostics_dir)/('candidate_'+str(round(now*1000)))
                save_problem(folder,problem,qp_data=dict(soft_A=soft_A,soft_upper=soft_upper,normalizers=np.ones(2),slack_weights=np.ones(2),H=H,soft_tolerances=np.ones(2)*1e-8,soft_enabled=np.asarray(soft_info.get('soft_enabled',[True,True]),dtype=bool)),
                    metadata=dict(source_sha=BASE,fault_injection=fault,input=hand.to_dict(),snapshot_sha256=snapshot_signature(current),scope='analysis only; failed candidate is never applied'))
                write(folder/'diagnostic.json',diagnose_hard_rows(problem));diagnostic_path=str(folder.resolve())
                np.savez_compressed(folder/'state.npz',state=current.state,previous=current.previous,balances=current.balances)
            return None,dict(stage='candidate',reason=reason,time_s=now,qp=qp,diagnostic_path=diagnostic_path)
        tau=np.asarray(qp['torque_Nm']);ctrl.filter_intervened=bool(np.max(abs(tau-request))>1e-10)
        held_advance(b,tau,ctrl)
        if not np.array_equal(integration_state(b.model,b.data),result.final_state):raise RuntimeError('private proposal differs from original native verifier')
        rows.append(row);commands.append(tau)
    return dict(commands=np.asarray(commands).reshape(-1,7),rows=rows,stop_before_raw_guard=stop),None

def certificate(sim,hand,commands,config):
    common=DirectCommonBrakeRollout(sim,hand=hand,config=BrakeConfig(yield_duration_s=config.yield_s))
    replay=DirectFastReplay(sim,hand=hand,sim_truth=True,limits=replace(common.config.limits,force_low_N=config.Track_force_low_N))
    digest=hashlib.sha256(np.asarray(commands,float).reshape(-1,7).tobytes()).hexdigest()
    identity=RouteIdentity.capture(common,hand_trace_id=hand.fingerprint(),reference_id=controller_state_hash(sim.controller),pending_id=digest,prefix_replay=replay)
    return certify_route(common,state(sim),np.asarray(commands,float).reshape(-1,7),identity=identity,prefix_phase='Track',prefix_replay=replay)

def commit_native(sim,cert,cursor,count,modes):
    """Actual fixture dynamics, pre-admitted; mismatches HALT, never restore/clamp."""
    if len(modes)!=count:raise RuntimeError('unadmitted supervisor block')
    if model_signature(sim.model)!=cert.identity.model_sha256:raise RuntimeError('changed actual model')
    if snapshot_signature(state(sim))!=snapshot_signature(cert.snapshots[cursor]):raise RuntimeError('uncovered actual source')
    original=sim.controller;common=cert._common;n=sim.timing.control_interval;start=sim.n_steps
    class Queue:
        tau_cmd=cert.commands[cursor].copy()
        def compute(self,data):
            k=(sim.n_steps-start)//n;mode=modes[k];wanted=cert.commands[cursor+k]
            if mode in ('nominal','candidate','fixed_yield'):
                d,*_=common._evaluate(state(sim))
                req=requested_yield_torque(sim.model,d,sim.arm) if mode=='fixed_yield' else original.compute(d)
                actual=apply_torque_limits(req,cert.snapshots[cursor+k].previous,sim.arm.torque_limit,np.array(common.config.limits.slew_Nm_s),.001)
                if mode!='candidate' and not np.allclose(actual,wanted,rtol=0,atol=1e-10):raise RuntimeError('causal policy left admitted route')
                if mode in ('nominal','candidate'):original.filter_intervened=bool(np.max(abs(wanted-req))>1e-10)
            self.tau_cmd=wanted.copy();return wanted.copy()
        def observe(self,m,d,t):original.observe(m,d,t)
        def __getattr__(self,name):return getattr(original,name)
    sim.controller=Queue()
    try:
        for j in range(count*n):
            sim.step();i=cursor*n+j;r=sim.power_observer.rows[-1];a=cert.trace
            pairs=[(sim.data.qpos,a['q'][i]),(sim.data.qvel,a['v'][i]),(r['tau_a'],a['tau_a'][i]),
                (r['human_force'],a['human_force'][i]),(r['human_point'],a['human_point'][i]),
                (r['human_velocity'],a['human_v'][i]),([r['b_E'],r['B_H']],a['balances'][i]),
                (r['P_a'],a['Pa'][i]),(r['p_H'],a['pH'][i]),(r['task_force'][2],a['Fn'][i])]
            if any(not np.array_equal(x,y) for x,y in pairs):raise RuntimeError('actual native prefix differs from pre-admitted trace')
            r['verified_tool_position']=a['tool'][i].copy();r['verified_tool_velocity']=a['tool_v'][i].copy();r['verified_endpoint_Fn_N']=float(a['Fn_end'][i])
            if (j+1)%n==0 and snapshot_signature(state(sim))!=snapshot_signature(cert.snapshots[cursor+(j+1)//n]):raise RuntimeError('actual successor differs from pre-admitted boundary')
    finally:sim.controller=original

def case_list():
    tool=dict(body='sphere_tool',local_m=(0.,0.,.137));mid=dict(body='link3',local_m=(0.,.045,.2155))
    return [AppliedCase('nominal_tool',magnitude_N=0.,track_s=.03,**tool),
        AppliedCase('weak_opposing_forearm',magnitude_N=.02),AppliedCase('medium_opposing_forearm'),
        AppliedCase('same_world_tool',**tool),AppliedCase('same_world_intermediate',**mid),
        AppliedCase('assist_forearm',direction_world=(0.,-1.,0.)),AppliedCase('transverse_forearm',direction_world=(1.,0.,0.)),
        AppliedCase('strong_opposing_forearm',magnitude_N=2.),
        AppliedCase('H_above',magnitude_N=0.,track_s=.01,budget_variant='H_above'),AppliedCase('H_below',magnitude_N=0.,budget_variant='H_below'),
        AppliedCase('E_above',magnitude_N=0.,track_s=.02,budget_variant='E_above'),AppliedCase('both_below',magnitude_N=0.,budget_variant='both_below'),
        AppliedCase('hard_injected',magnitude_N=0.,fault='qp_hard_infeasible'),AppliedCase('timeout_injected',magnitude_N=0.,fault='qp_timeout'),
        AppliedCase('verifier_reject_injected',magnitude_N=0.,fault='qp_solved_rejected'),
        AppliedCase('stale_packets',magnitude_N=.02,packet_latency_s=.06,track_s=.08),
        AppliedCase('fast_packets',magnitude_N=.02,packet_latency_s=.001,slow_period_s=.005,track_s=.08),
        AppliedCase('calibration_mismatch',predictor_scale=1.10,force_calibration=.95)]

def run_case(source,entry,out,case,config=DemoConfig()):
    out=Path(out);out.mkdir(parents=True,exist_ok=False);started=perf_counter();sim=entry.fork(source);sim.data.qfrc_actuator[:]=entry.previous
    t0=float(sim.data.time);hand=DirectSmoothWrench(case.body,case.local_m,case.direction_world,case.magnitude_N,t0,case.ramp_s,case.hold_s)
    cfg=LedgerConfig(1+config.b_E0_J,1,config.B_H0_J,1+config.b_E0_J,config.H_cap_J);observer(sim,cfg,hand)
    initial_probe=certificate(sim,hand,[],config);reserve=initial_probe.remaining_reserves(0) if initial_probe.feasible else np.zeros(2)
    if case.budget_variant!='nominal':
        be,bh=config.b_E0_J,config.B_H0_J
        if case.budget_variant.startswith('H_'):bh=reserve[1]+config.eta_H_J+(1e-6 if case.budget_variant=='H_above' else -1e-6)
        if case.budget_variant=='E_above':be=reserve[0]+config.eta_E_J+1e-5
        if case.budget_variant=='both_below':be=reserve[0]+config.eta_E_J-1e-5;bh=reserve[1]+config.eta_H_J-1e-6
        observer(sim,replace(cfg,E_c0=1+be,B_H0=bh),hand)
    initial=state(sim);HybridSnapshot.capture(sim,initial.E_c,initial.previous,np.zeros(7)).save(out/'initial.npz',B_H=initial.B_H)
    d=mujoco.MjData(sim.model);restore_state(sim.model,d,initial.state);mujoco.mj_step1(sim.model,d)
    port=HumanPort(sim.model,case.body,case.local_m);point,velocity,unit_map,_,_=port.sample(d,np.asarray(case.direction_world))
    metadata=dict(initial_world_point_m=point,initial_point_velocity_m_s=velocity,generalized_unit_wrench_Nm_per_N=unit_map,
        onset_power_direction='assisting' if np.dot(case.direction_world,velocity)>1e-10 else 'opposing' if np.dot(case.direction_world,velocity)<-1e-10 else 'instantaneously_transverse',case_id=case.case_id,evidence_kind='applied_supervisor',source_sha=BASE,accepted_config=asdict(config),case=asdict(case),
        input_kind='direct_smooth',body=case.body,local_m=case.local_m,direction_world=case.direction_world,magnitude_N=case.magnitude_N,
        phase_rad=float(sim.controller.circle_phase),starting_state_sha256=snapshot_signature(initial),actual_start_s=t0,
        force_profile=hand.to_dict(),ledger_initial=asdict(sim.power_observer.ledger.config),independent_original_model_gate=True,
        no_lower_floor_clipping=True,initial_budget_assignment_only=True)
    write(out/'config.json',dict(metadata,config=asdict(config),circle=asdict(sim.controller.circle),reference_origin_m=sim.controller.x_ref))
    cert=certificate(sim,hand,[],config);cursor=0;rows=[];attempts=[];failure=None;manager=None;last=None;fault_sent=False;yield_snapshot=None;yield_start=None
    if not cert.feasible:failure=dict(stage='initial_common_backup',detail=cert.first_failure,meaning='fixture halted before first force step; real external force cannot be rejected')
    else:
        manager=PacketSupervisor(SupervisorConfig(slow_period_s=case.slow_period_s,eta_E_J=config.eta_E_J,eta_H_J=config.eta_H_J,
            gamma_E_J_s=config.gamma_E_J_s,gamma_H_J_s=config.gamma_H_J_s,yield_power_tolerance_W=1e-7),packet_latency_s=case.packet_latency_s,event_prefix=case.case_id)
        ref=route_ref(cert,0,t0,'initial');manager.initialize(t0,ReserveMessage(0,t0,t0,t0,*cert.remaining_reserves(0),ref.identifier),ref,snapshot_signature(initial),route_verifier);manager.note_slow_sample(t0)
    try:
        while failure is None:
            success=False
            now=float(sim.data.time);current=state(sim)
            if manager.slow_due(now):
                order=manager.reserve.order+1+len(manager._queue);R=cert.remaining_reserves(cursor)
                manager.schedule_reserve(ReserveMessage(order,now,now,now+.002+.001*(order%2),*R,ref.identifier),now);manager.note_slow_sample(now)
            maxp=0. if last is None else float(last.trace['pH'].max());gross=0. if last is None else float(np.maximum(last.trace['pH'],0).sum()*.00025)
            decision=manager.fast_tick(now,SettledBalances(now,*current.balances,maxp,gross),snapshot_signature(current),route_verifier)
            if decision.failure:failure=dict(stage='actual_guard',reason=decision.failure);break
            if manager.mode==Mode.TRACK:
                remaining=max(0,round((t0+case.track_s-now)/.001))
                if remaining==0:break
                N=min(100,remaining);success=False
                for retry in range(3):
                    if N<=10:
                        period=round(case.slow_period_s/.001);N=min(N,period-round((now-t0)/.001)%period)
                    theta,raw_schedule=shape_schedule(manager,now,N,config,with_raw=True)
                    inject=case.fault if case.fault and not fault_sent else None
                    planned,error=plan_prefix(sim,hand,N,theta,case,config,zero_only=N>10 and inject is None,fault=inject,diagnostics_dir=out/'QP_analysis',raw_thresholds=raw_schedule)
                    if error and error['stage']=='shorten_zero_only':N=10;continue
                    if inject is not None:fault_sent=True
                    if error:error['actual_admission_s']=now;attempts.append(error);break
                    if planned.get('stop_before_raw_guard') is not None:
                        stop=planned['stop_before_raw_guard'];actual_count=len(planned['commands'])
                        attempts.append(dict(time_s=now,N=N,accepted_uncommitted_steps=actual_count,
                            reason='stop_uncommitted_before_raw_guard',detail=stop))
                        if not actual_count:
                            error=dict(stage='source_raw_guard_not_dispatched',detail=stop);break
                        N=actual_count;theta=theta[:N]
                    proposed=certificate(sim,hand,planned['commands'],config)
                    if not proposed.feasible:
                        error=dict(stage='candidate_successor_common',detail=proposed.first_failure)
                        if N>10:N=10;continue
                        attempts.append(error);break
                    pre=preflight_block(manager,proposed,0,N,first_tick_done=True)
                    if pre.count!=N or pre.manager.failure:raise RuntimeError('supervisor forecast failed:'+str(pre.manager.failure))
                    if N>10 and pre.first_guard_index is not None:N=10;continue
                    mismatch=any(not r['qp'].get('cheap_nominal',False) and np.max(abs(theta[k]-np.array(pre.rows[k]['theta_qp_J'])))>1e-10 for k,r in enumerate(planned['rows']) if pre.policy_modes[k]!='pending')
                    if mismatch:raise RuntimeError('corrected queue threshold schedule changed')
                    if any(r['qp'].get('cheap_nominal',False) for r in planned['rows']):
                        pred=Predictor(sim,hand=replace(hand,magnitude_N=hand.magnitude_N*case.force_calibration),normal_time_scale=case.predictor_scale,limits=proposed._prefix_replay.limits)
                        bad_zero=any(np.any(pred.local_power_rows(proposed.snapshots[k],proposed.commands[k],np.array(pre.rows[k]['theta_qp_J']))[1]<-1e-8) for k in range(N) if planned['rows'][k]['qp'].get('cheap_nominal',False) and pre.policy_modes[k]!='pending')
                        if bad_zero:
                            if N>10:N=10;continue
                            error=dict(stage='actual_zero_optimum_failed');attempts.append(error);break
                    cert=proposed;cursor=0;modes=['candidate' if r['qp_delta_peak_Nm']>1e-8 else 'nominal' for r in planned['rows']]
                    if pre.first_guard_index is not None:modes[pre.first_guard_index:]=['pending']*(N-pre.first_guard_index)
                    commit_native(sim,cert,0,N,modes)
                    for k,r in enumerate(planned['rows']):
                        r.update(pre.rows[k]);r['pending_command']=modes[k]=='pending';r['native_prefix_valid']=True
                        r['track_path_error_m']=float(np.linalg.norm(cert.trace['tool'][(k+1)*4-1,:2]-np.asarray(r['reference_x'])[:2]))
                        r['track_force_error_N']=float(cert.trace['Fn'][(k+1)*4-1]-r['force_target_N']);rows.append(r)
                    manager=pre.manager;cursor=N;success=True;break
                if not success:
                    reason=error.get('reason','qp_solved_rejected') if error else 'qp_solved_rejected'
                    manager.candidate_fault(reason if reason in manager.FAULTS else 'qp_solved_rejected',now,snapshot_signature(current),route_verifier)
                    if manager.failure:failure=dict(stage='candidate_failure_dispatch',reason=manager.failure);break
            if success:
                ref=route_ref(cert,cursor,float(sim.data.time),'actual-successor')
                last=cert.step(cursor-1,cert.snapshots[cursor-1],cert.identity)
                if not manager.install_continuation(ref,float(sim.data.time),snapshot_signature(state(sim)),route_verifier):raise RuntimeError('actual successor uncovered')
                success=False
                continue
            if manager.mode!=Mode.TRACK:
                N=min(100,len(cert.commands)-cursor)
                if N<=0:break
                pre=preflight_block(manager,cert,cursor,N,first_tick_done=True)
                # A successful Track block cannot also dispatch its suffix at
                # the old clock. Owner returns to a fresh actual fast guard.
                if pre.count!=N or pre.manager.failure:raise RuntimeError('fallback supervisor forecast failed:'+str(pre.manager.failure))
                if yield_snapshot is None:
                    first=next((r for r in pre.rows if r['mode'] in ('Yield','TerminalYield') and cert.phases[r['index']]=='Yield'),None)
                    if first is not None:
                        yield_snapshot=cert.snapshots[first['index']];yield_start=float(yield_snapshot.state[0])
                        np.savez_compressed(out/'yield_entry.npz',state=yield_snapshot.state,previous=yield_snapshot.previous,balances=yield_snapshot.balances)
                commit_native(sim,cert,cursor,N,pre.policy_modes)
                for r in pre.rows:r.update(qp_delta_peak_Nm=0.,qp_status='not_run',native_prefix_valid=True,reference_x=None,force_target_N=None,phase=float(sim.controller.circle_phase));rows.append(r)
                manager=pre.manager;cursor+=N
            ref=route_ref(cert,cursor,float(sim.data.time),'actual-successor') if cursor<len(cert.commands) else None
            last=cert.step(cursor-1,cert.snapshots[cursor-1],cert.identity)
            if ref is None:break
            if not manager.install_continuation(ref,float(sim.data.time),snapshot_signature(state(sim)),route_verifier):raise RuntimeError('actual successor uncovered')
            if manager.mode==Mode.TRACK and float(sim.data.time)>=t0+case.track_s-1e-9:break
    except Exception as exc:failure=dict(stage='fixture_exception',type=type(exc).__name__,reason=str(exc),time_s=float(sim.data.time))
    arrays=sim.power_observer.arrays() if sim.power_observer.rows else {};np.savez_compressed(out/'physical_log.npz',**arrays)
    write(out/'ticks.json',rows);write(out/'events.json',manager.events if manager else []);write(out/'attempts.json',attempts)
    n=len(arrays.get('t',[]));aligned=n==4*len(rows);mode=np.repeat([r['mode'] for r in rows],4) if aligned else np.full(n,'Unrecorded')
    yi=np.isin(mode,['Yield','TerminalYield']);track=mode=='Track'
    metrics=dict(min_bE_J=float(min(initial.balances[0],arrays['b_E'].min())) if n else float(initial.balances[0]),
        min_BH_J=float(min(initial.B_H,arrays['B_H'].min())) if n else float(initial.B_H),
        ledger_error_J=float(abs(arrays['ledger_error']).max()) if n else 0.,power_identity_error_W=float(abs(arrays['power_identity_error']).max()) if n else 0.,
        max_positive_Yield_pH_W=float(max(0.,arrays['p_H'][yi].max())) if yi.any() else None,
        positive_Yield_work_J=float(np.maximum(arrays['p_H'][yi],0).sum()*.00025) if yi.any() else None,
        human_net_work_J=float(arrays['p_H'].sum()*.00025) if n else 0.,human_impulse_Ns=(arrays['human_force'].sum(axis=0)*.00025).tolist() if n else [0.,0.,0.],
        human_force_peak_N=float(np.linalg.norm(arrays['human_force'],axis=1).max()) if n else 0.,
        applied_QP_steps_over_01Nm=sum(r['mode']=='Track' and r.get('qp_delta_peak_Nm',0)>.01 for r in rows),
        max_delta_tau_Nm=max([r.get('qp_delta_peak_Nm',0) for r in rows if r['mode']=='Track'],default=0.),
        physical_horizon_s=float(sim.data.time)-t0,native_rows=n,fast_rows=len(rows),raw_alignment=aligned,
        actual_torque_utilization=float(np.max(abs(arrays['tau_a'])/sim.arm.torque_limit)) if n else 0.,
        slew_peak_Nm_s=float(np.max(abs(np.diff(np.vstack((initial.previous,arrays['tau_a'][::4])),axis=0))/.001)) if n else 0.,
        packet_age_max_s=max([r.get('reserve_age_s',0) for r in rows],default=0.))
    if yi.any():
        y=arrays['human_point'][yi];yv=arrays['human_velocity'][yi]
        metrics.update(Yield_deflection_m=float(np.linalg.norm(y-y[0],axis=1).max()),Yield_final_point_speed_m_s=float(np.linalg.norm(yv[-1])),
            Yield_quiet_duration_s=max(0.,float(sim.data.time)-max(yield_start,hand.end)))
        if yield_snapshot is not None:
            counter_source=clone(sim,hand);restore_state(counter_source.model,counter_source.data,yield_snapshot.state);counter_source.data.qfrc_actuator[:]=yield_snapshot.previous
            counter_source.n_steps=round(yield_start/.00025);counter_source.n_control_updates=counter_source.n_steps//4
            cfgh=LedgerConfig(yield_snapshot.E_c,yield_snapshot.E_min,yield_snapshot.B_H,yield_snapshot.E_cap,yield_snapshot.H_cap)
            _,counter,coast=replay_fixed_yield(counter_source,cfgh,hand=replace(hand,magnitude_N=0.),horizon_s=int(yi.sum()/4)*.001)
            np.savez_compressed(out/'yield_without_force.npz',**counter)
            metrics.update(Yield_without_force_deflection_m=coast['max_material_point_deflection_m'],Yield_added_vector_deflection_m=float(np.linalg.norm(y-counter['human_point'][:len(y)],axis=1).max()),
                Yield_counterfactual_scope='same-entry fixed piY direct-force removal, not another closed-loop run')
    else:metrics.update(Yield_deflection_m=None,Yield_final_point_speed_m_s=None,Yield_quiet_duration_s=None)
    qp_applied=[r['qp'] for r in rows if r['mode']=='Track' and 'qp'in r]
    from collections import Counter
    metadata.update(solver_status_counts=dict(Counter(q['status'] for q in qp_applied)),
        activated_hard_rows=sorted(set(x for q in qp_applied for x in q.get('active_rows',[]))),
        activated_soft_rows=sorted(set(x for q in qp_applied for x in q.get('active_soft_rows',[]))),
        weighted_normalized_slack_peak=max([sum(q.get('slack') or [0.,0.]) if isinstance(q.get('slack'),list) else float(np.asarray(q.get('slack',[0.,0.])).sum()) for q in qp_applied],default=0.),
        clearance=dict(method='independent declared direct-input window; no recovery/dwell inference from pH',start_s=hand.start,end_s=hand.end),
        transfers_J=0.,recovery_scope='N/A in direct short fixtures; see exact accepted Stage4A canonical reruns')
    trackrows=[r for r in rows if r['mode']=='Track' and 'track_path_error_m'in r]
    metrics.update(model_prefix_debit_error_max_J=max([q.get('model_prefix_debit_error_J',0.) for q in qp_applied],default=0.),
        original_verifier_vs_actual_debit_error_J=0. if aligned else None,
        track_path_RMS_m=float(np.sqrt(np.mean([r['track_path_error_m']**2 for r in trackrows]))) if trackrows else None,
        track_force_RMS_N=float(np.sqrt(np.mean([r['track_force_error_N']**2 for r in trackrows]))) if trackrows else None)
    if n:
        q=np.vstack((arrays['q'],sim.data.qpos));v=np.vstack((arrays['qvel'],sim.data.qvel))
        metrics.update(joint_position_margin_min_rad=float(min((q-(sim.model.jnt_range[:,0]+.01)).min(),((sim.model.jnt_range[:,1]-.01)-q).min())),
            joint_speed_peak_rad_s=float(abs(v).max()),tool_workspace_margin_min_m=float(min((arrays['verified_tool_position']-np.array([.35,-.35,.145])).min(),(np.array([.95,.35,.35])-arrays['verified_tool_position']).min())),
            tool_speed_peak_m_s=float(np.linalg.norm(arrays['verified_tool_velocity'],axis=1).max()),
            Fn_min_N=float(arrays['task_force'][:,2].min()),Fn_max_N=float(arrays['task_force'][:,2].max()),
            slew_utilization=float(np.max(abs(np.diff(np.vstack((initial.previous,arrays['tau_a'][::4])),axis=0))/.001/np.array(BrakeConfig().limits.slew_Nm_s))))
    checks=dict(aligned=aligned,no_floor_crossing=min(metrics['min_bE_J'],metrics['min_BH_J'])>=0.,ledger_closure=metrics['ledger_error_J']<=1e-10,
        point_power=metrics['power_identity_error_W']<=1e-10,strict_yield=metrics['max_positive_Yield_pH_W'] is None or metrics['max_positive_Yield_pH_W']<=1e-7,
        torque=not n or bool(np.all(abs(arrays['tau_a'])<=sim.arm.torque_limit+1e-7)),
        slew=not n or bool(np.all(abs(np.diff(np.vstack((initial.previous,arrays['tau_a'][::4])),axis=0))/.001<=np.array(BrakeConfig().limits.slew_Nm_s)+1e-7)))
    if failure is None and not all(checks.values()):failure=dict(stage='actual_checks',failed=[k for k,v in checks.items() if not v])
    report=dict(metadata,first_unexpected_failure=(next((a for a in attempts if a.get('reason')!='stop_uncommitted_before_raw_guard'),failure) if case.fault is None else failure),outcome='pass' if failure is None else 'halted_unverified',first_failure=failure,metrics=metrics,checks=checks,
        initial_reserves_J=reserve,initial_balances_J=initial.balances,final_balances_J=state(sim).balances,
        final_mode=manager.mode.value if manager else 'NotInitialized',terminal_latched=manager.terminal_latched if manager else False,
        events=[e for e in manager.events if e['kind'] in ('human_guard_brake','controller_guard_terminal_latch','candidate_failure','strict_fixed_yield_entry','reserve_expired_brake')] if manager else [],
        wall_s=perf_counter()-started,artifact_dir=str(out.resolve()),assessment='finite applied replay only; no safety/physical impossibility/general-envelope claim')
    write(out/'summary.json',report);return report

def main(argv=None):
    p=argparse.ArgumentParser(description=__doc__);p.add_argument('--out',type=Path,required=True);p.add_argument('--case');a=p.parse_args(argv)
    a.out.mkdir(parents=True,exist_ok=False);source,entry,_=prepare_entry();reports=[]
    for case in case_list():
        if a.case and case.case_id!=a.case:continue
        print('CASE',case.case_id,flush=True);r=run_case(source,entry,a.out/case.case_id,case);reports.append(r);print(json.dumps({'case_id':case.case_id,'outcome':r['outcome'],'first_failure':r['first_failure'],'metrics':r['metrics']}),flush=True)
        (a.out/'applied_grid.jsonl').write_text(''.join(json.dumps(json.loads((a.out/c.case_id/'summary.json').read_text()))+'\n' for c in case_list() if (a.out/c.case_id/'summary.json').exists()))
    write(a.out/'summary.json',dict(source_sha=BASE,evidence_kind='applied_supervisor',cases=len(reports),passing=sum(r['outcome']=='pass' for r in reports),halting=sum(r['outcome']!='pass' for r in reports),scope='independent finite applied subset, no full uniform envelope'))
    return 0
if __name__=='__main__':raise SystemExit(main())
