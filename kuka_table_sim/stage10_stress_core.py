"""Reusable finite Stage10 direct-wrench screening and applied native fixtures.

The accepted Stage9 run remains untouched. Sources contain an exact compiled
plant and complete controller/integration state. Each case declares its own
initial ledger admission. Screening is explicitly unfiltered nominal plus a
separate hypothetical backup; applied cases use the existing supervisor,
lexicographic candidate, strict realization and original-plant joint-tail gate.
"""
from dataclasses import asdict,replace
from functools import lru_cache
import copy
import hashlib
import json
from pathlib import Path
import subprocess
from time import perf_counter

import mujoco
import numpy as np

from .common_brake import AugmentedBrakeState,BrakeConfig
from .compliant_yield import apply_torque_limits,requested_yield_torque,replay_fixed_yield
from .continuous_demo import write,shape_schedule,controller_energy_cap
from .demo_runtime import controller_state_hash
from .demo_supervision import preflight_block,route_ref,route_verifier
from .dual_candidate_qp import tracking_hessian
from .dual_fast_step import FastSnapshot,FastLimits,snapshot_signature,model_signature,configured_fast_limits
from .dual_ledger import DualLedger,DualLedgerObserver,LedgerConfig
from .dual_supervisor import SupervisorConfig,ReserveMessage,SettledBalances,Mode
from .energy_state import HybridSnapshot,controller_bytes,controller_from_bytes
from .holding import Simulation
from .oracle_physics import integration_state,restore_state,HumanPort
from .paid_recovery import PaidRecovery
from .recovery_certificate import RouteIdentity,certify_route
from .recovery_supervisor import RecoverySupervisor
from .scene import ArmIndex,TimingConfig
from .stage5_applied import PacketSupervisor,observer,clone,held_advance
from .stage5_feasibility import HardProblem,diagnose_hard_rows,save_problem
from .stage5_wrench import DirectSmoothWrench,DirectFastReplay,DirectCommonBrakeRollout
from .stage9_candidate import realized_candidate
from .stage9_study import configured_rounds,candidate_dispatch_mode
from .stage10_stress_inputs import StressCase,SITES

BASE='3d38cc1'


def sha(path):return hashlib.sha256(Path(path).read_bytes()).hexdigest()
def state(sim):return FastSnapshot.capture(sim,sim.power_observer.ledger)
def stress_config():return configured_rounds()


def save_source(sim,snapshot,folder,phase_index,metadata=None,config=None):
    folder=Path(folder);folder.mkdir(parents=True,exist_ok=True);config=config or stress_config()
    signature=model_signature(sim.model);model_path=folder/('model_'+signature[:16]+'.mjb')
    if not model_path.exists():mujoco.mj_saveModel(sim.model,str(model_path),None)
    path=folder/f'phase{phase_index}.npz'
    if path.exists():raise FileExistsError(path)
    snapshot.save(path,B_H=config.B_H0_J,E_min=1.,E_cap=controller_energy_cap(config),
        H_cap=config.H_cap_J,q_home=sim.q_home)
    record=dict(phase_index=phase_index,path=str(path.resolve()),sha256=sha(path),
        model_path=str(model_path.resolve()),model_file_sha256=sha(model_path),
        model_sha256=signature,timing=asdict(sim.timing),actual_time_s=float(sim.data.time),
        circle_phase_rad=float(sim.controller.circle_phase),circle=asdict(sim.controller.circle),
        reference_origin_m=sim.controller.x_ref.tolist(),extras=metadata or {},
        declared_initial_admission=dict(b_E_J=config.b_E0_J,B_H_J=config.B_H0_J,
            b_E_cap_J=controller_energy_cap(config)-1.,B_H_cap_J=config.H_cap_J),
        scope='actual controlled HOME-to-on-circle physical state; each independent case explicitly admits its own ledger budget')
    write(folder/f'phase{phase_index}.json',record);return record


@lru_cache(maxsize=1)
def _reference_entry_phase():
    from .stage8_circle import prepare_enlarged_entry
    base,_,_=prepare_enlarged_entry(5.,force_amplitude_N=0.)
    return float(base.controller.circle_phase)


def prepare_sources(out,config=None,offsets_s=(0.,7.5),source_builder=None):
    from .stage8_circle import prepare_enlarged_entry
    config=config or stress_config();out=Path(out);out.mkdir(parents=True,exist_ok=False)
    phase=_reference_entry_phase();omega=2*np.pi/30.;records=[]
    for index,offset in enumerate(offsets_s):
        target=phase+omega*offset
        result=(source_builder(target,index,config) if source_builder else
            prepare_enlarged_entry(5.,target_phase_rad=target,force_amplitude_N=0.))
        sim,snapshot,observed=result[:3]
        extra=result[3] if len(result)>3 else {}
        extra=dict(extra,source_nominal_offset_s=offset,requested_phase_rad=target,
            no_human_source=True,controlled_initial_entry=True)
        records.append(save_source(sim,snapshot,out,index,extra,config))
    write(out/'sources.json',dict(sources=records,config=asdict(config),base_commit=BASE,
        source_git_head=subprocess.check_output(['git','rev-parse','HEAD'],text=True).strip()))
    return records


def load_source(record):
    if sha(record['path'])!=record['sha256'] or sha(record['model_path'])!=record['model_file_sha256']:
        raise ValueError('source artifact hash mismatch')
    model=mujoco.MjModel.from_binary_path(record['model_path'])
    if model_signature(model)!=record['model_sha256']:raise ValueError('compiled plant signature mismatch')
    template=Simulation.__new__(Simulation);template.model=model
    template.timing=TimingConfig(**record['timing']);template.arm=ArmIndex.from_model(model)
    with np.load(record['path']) as z:template.q_home=z['q_home'].copy()
    saved=HybridSnapshot.load(record['path']);sim=saved.fork(template)
    sim.data.qfrc_actuator[:]=saved.previous
    return sim


class Predictor(DirectFastReplay):
    def local_power_rows(self,snapshot,nominal,theta_qp,*args,**kwargs):
        return super().local_power_rows(snapshot,nominal,theta_qp,(4.,4.),200.)


def make_predictor(sim,hand,case,config,limits,predictor_factory=None):
    phand=replace(hand,magnitude_N=hand.magnitude_N*case.force_calibration)
    predictor=(predictor_factory(sim,phand,case,config) if predictor_factory else
        Predictor(sim,hand=phand,normal_time_scale=case.predictor_scale,limits=limits))
    predictor.limits=limits
    return predictor


def nominal(sim,current,common,case=None,nominal_adapter=None):
    d,*_=common._evaluate(current)
    controller=controller_from_bytes(controller_bytes(sim.controller),sim.model)
    if nominal_adapter is not None:nominal_adapter(controller,float(d.time),case)
    return controller.compute(d),controller


def certificate(sim,hand,commands,config):
    """Same chosen realized prefix and full fixed-piY tail for both ledgers."""
    trials=[];commands=np.asarray(commands,float).reshape(-1,7)
    for duration in config.brake_durations_s:
        common=DirectCommonBrakeRollout(sim,hand=hand,config=BrakeConfig(
            yield_duration_s=config.yield_s,brake_duration_s=duration,strategy=config.brake_strategy,
            limits=configured_fast_limits(config)))
        replay=DirectFastReplay(sim,hand=hand,sim_truth=True,
            limits=replace(common.config.limits,force_low_N=config.Track_force_low_N))
        digest=hashlib.sha256(commands.tobytes()).hexdigest()
        identity=RouteIdentity.capture(common,hand_trace_id=hand.fingerprint(),
            reference_id=controller_state_hash(sim.controller),pending_id=digest,prefix_replay=replay)
        cert=certify_route(common,state(sim),commands,identity=identity,prefix_phase='Track',
            prefix_replay=replay,ledger_independent_policy=True)
        trials.append(dict(duration_s=duration,feasible=cert.feasible,first_failure=cert.first_failure))
        if cert.feasible:
            cert.metadata['stage10_brake_trials']=trials;return cert
    cert.metadata['stage10_brake_trials']=trials
    return cert


def plan_prefix(sim,hand,count,thetas,case,config,*,zero_only=False,fault=None,
                diagnostics_dir=None,raw_thresholds=None,predictor_factory=None,nominal_adapter=None):
    maximum=case.extras.get('maximum_plan_steps')
    if maximum is not None and (not isinstance(maximum,int) or isinstance(maximum,bool) or maximum<1):
        raise ValueError('positive integer maximum_plan_steps required')
    if maximum is not None and count>maximum:
        raise ValueError('causal observation fixture forbids a longer future nominal prefix')
    branch=clone(sim,hand);bc=BrakeConfig(yield_duration_s=config.yield_s,strategy=config.brake_strategy,
        limits=configured_fast_limits(config))
    common=DirectCommonBrakeRollout(branch,hand=hand,config=bc)
    limits=replace(bc.limits,force_low_N=config.Track_force_low_N)
    truth=DirectFastReplay(branch,hand=hand,sim_truth=True,limits=limits)
    predictor=make_predictor(branch,hand,case,config,limits,predictor_factory)
    commands=[];rows=[];stop=None
    for k in range(count):
        current=state(branch);now=float(branch.data.time)
        if raw_thresholds is not None:
            raw=np.asarray(raw_thresholds[k]);guard='controller' if current.balances[0]<=raw[0] else 'human' if current.B_H<=raw[1] else None
            if guard:
                stop=dict(time_s=now,index=k,guard=guard,provisional_settled_balances_J=current.balances,raw_theta_J=raw);break
        request,ctrl=nominal(branch,current,common,case,nominal_adapter)
        base=apply_torque_limits(request,current.previous,branch.arm.torque_limit,np.array(bc.limits.slew_Nm_s),.001)
        if zero_only:
            center=predictor.replay(current,base);_,upper,_=predictor.local_power_rows(current,base,thetas[k])
            if not center.accepted or np.any(upper<-1e-8):return None,dict(stage='shorten_zero_only',future_tick_s=now)
        result,qp,reason=realized_candidate(branch,current,base,hand,thetas[k],predictor,truth,fault=fault if k==0 else None)
        row=dict(t_s=now,planned_prefix_steps=count,qp=qp,qp_delta_peak_Nm=qp.get('delta_peak_Nm',0.),qp_status=qp['status'],
            requested_Nm=request,force_target_N=float(ctrl._force_desired(now)),reference_x=ctrl.x_d.copy(),phase=float(ctrl.circle_phase))
        if hasattr(ctrl,'_stage10_noise_N'):
            # Capture the causal feedback sample BEFORE native observe replaces
            # ft_latest during the proposed physical step. Truth ledgers use
            # the independently applied force and never these noisy values.
            row['nominal_sensor_injection']=dict(noise_N=float(ctrl._stage10_noise_N),
                source_time_s=float(ctrl._stage10_noise_source_time_s),
                controller_ft_corrected_N=ctrl.ft_latest.corrected.copy(),
                uncorrupted_ft_corrected_N=ctrl._stage10_noise_original.corrected.copy())
        if reason:
            diagnostic_path=None
            if diagnostics_dir is not None and fault!='qp_hard_infeasible':
                linear=predictor.linearize(current,base);soft_A,soft_upper,soft_info=predictor.local_power_rows(current,base,thetas[k])
                H=tracking_hessian(np.diag(1./branch.arm.torque_limit**2),linear['Jlin'],linear['Jang'],linear['L'],10.*np.eye(3),.1)
                problem=HardProblem(base,current.previous,branch.arm.torque_limit,np.array(limits.slew_Nm_s),.001,
                    linear['hard_A'],linear['hard_upper'],tuple(linear['hard_names']),linear['hard_tolerances'])
                folder=Path(diagnostics_dir)/('candidate_'+str(round(now*1000)))
                save_problem(folder,problem,qp_data=dict(soft_A=soft_A,soft_upper=soft_upper,
                    normalizers=np.ones(2),slack_weights=np.ones(2),H=H,soft_tolerances=np.ones(2)*1e-8,
                    soft_enabled=np.asarray(soft_info.get('soft_enabled',[True,True]),bool)),
                    metadata=dict(source_sha=BASE,fault_injection=fault,input=hand.to_dict(),
                        snapshot_sha256=snapshot_signature(current),scope='analysis only; no failed candidate is applied'))
                write(folder/'diagnostic.json',diagnose_hard_rows(problem));diagnostic_path=str(folder.resolve())
                np.savez_compressed(folder/'state.npz',state=current.state,previous=current.previous,balances=current.balances)
            return None,dict(stage='candidate',reason=reason,time_s=now,qp=qp,diagnostic_path=diagnostic_path)
        tau=np.asarray(qp['torque_Nm']);ctrl.filter_intervened=bool(np.max(abs(tau-request))>1e-10)
        held_advance(branch,tau,ctrl)
        if not np.array_equal(integration_state(branch.model,branch.data),result.final_state):
            raise RuntimeError('private proposal differs from original native verifier')
        rows.append(row);commands.append(tau)
    return dict(commands=np.asarray(commands).reshape(-1,7),rows=rows,stop_before_raw_guard=stop),None


def commit_native(sim,cert,cursor,count,modes,*,case=None,nominal_adapter=None):
    """Actual pre-admitted native execution; a mismatch halts without rollback."""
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
                if mode=='fixed_yield':req=requested_yield_torque(sim.model,d,sim.arm)
                else:
                    if nominal_adapter is not None:nominal_adapter(original,float(d.time),case)
                    req=original.compute(d)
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


def _run_applied(source,entry,out,case,config,*,predictor_factory=None,nominal_adapter=None):
    out=Path(out);out.mkdir(parents=True,exist_ok=False);started=perf_counter();sim=entry.fork(source);sim.data.qfrc_actuator[:]=entry.previous
    t0=float(sim.data.time);hand=case.wrench(t0)
    cfg=LedgerConfig(1+config.b_E0_J,1,config.B_H0_J,controller_energy_cap(config),config.H_cap_J);observer(sim,cfg,hand)
    initial_probe=certificate(sim,hand,[],config);reserve=initial_probe.remaining_reserves(0) if initial_probe.feasible else np.zeros(2)
    if case.budget_variant!='nominal':
        be,bh=config.b_E0_J,config.B_H0_J
        if case.budget_variant.startswith('H_'):bh=reserve[1]+config.eta_H_J+(1e-6 if case.budget_variant=='H_above' else -1e-6)
        if case.budget_variant in ('E_above','E_below'):be=reserve[0]+config.eta_E_J+(1e-5 if case.budget_variant=='E_above' else -1e-5)
        if case.budget_variant=='both_above':be=reserve[0]+config.eta_E_J+1e-5;bh=reserve[1]+config.eta_H_J+1e-6
        if case.budget_variant=='H_zero':bh=0.
        if case.budget_variant=='both_below':be=reserve[0]+config.eta_E_J-1e-5;bh=reserve[1]+config.eta_H_J-1e-6
        observer(sim,replace(cfg,E_c0=1+be,B_H0=bh),hand)
    initial=state(sim);HybridSnapshot.capture(sim,initial.E_c,initial.previous,np.zeros(7)).save(out/'initial.npz',B_H=initial.B_H)
    d=mujoco.MjData(sim.model);restore_state(sim.model,d,initial.state);mujoco.mj_step1(sim.model,d)
    port=HumanPort(sim.model,case.body,case.local_m)
    direction=np.asarray(case.direction,float);direction=direction/np.linalg.norm(direction)
    if case.frame=='body':direction=d.xmat[sim.model.body(case.body).id].reshape(3,3)@direction
    point,velocity,unit_map,_,_=port.sample(d,direction)
    metadata=dict(initial_world_point_m=point,initial_point_velocity_m_s=velocity,generalized_unit_wrench_Nm_per_N=unit_map,
        onset_power_direction='assisting' if np.dot(direction,velocity)>1e-10 else 'opposing' if np.dot(direction,velocity)<-1e-10 else 'instantaneously_transverse',case_id=case.case_id,evidence_kind='applied_supervisor',source_sha=BASE,accepted_config=asdict(config),case=asdict(case),
        input_kind='direct_smooth',body=case.body,local_m=case.local_m,direction_world_at_entry=direction,declared_direction=case.direction,force_frame=case.frame,magnitude_N=case.magnitude_N,
        phase_rad=float(sim.controller.circle_phase),starting_state_sha256=snapshot_signature(initial),actual_start_s=t0,
        force_profile=hand.to_dict(),ledger_initial=asdict(sim.power_observer.ledger.config),independent_original_model_gate=True,
        no_lower_floor_clipping=True,initial_budget_assignment_only=True)
    write(out/'config.json',dict(metadata,config=asdict(config),circle=asdict(sim.controller.circle),reference_origin_m=sim.controller.x_ref))
    cert=(initial_probe if case.budget_variant=='nominal' else certificate(sim,hand,[],config));cursor=0;rows=[];attempts=[];failure=None;manager=None;last=None;fault_sent=False;yield_snapshot=None;yield_start=None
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
                if case.extras.get('maximum_plan_steps') is not None:
                    N=min(N,int(case.extras['maximum_plan_steps']))
                for retry in range(3):
                    if N<=10:
                        period=round(case.slow_period_s/.001);N=min(N,period-round((now-t0)/.001)%period)
                    theta,raw_schedule=shape_schedule(manager,now,N,config,with_raw=True)
                    inject=case.fault if case.fault and not fault_sent else None
                    planned,error=plan_prefix(sim,hand,N,theta,case,config,zero_only=N>10 and inject is None,fault=inject,diagnostics_dir=out/'QP_analysis',raw_thresholds=raw_schedule,predictor_factory=predictor_factory,nominal_adapter=nominal_adapter)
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
                        pred=make_predictor(sim,hand,case,config,proposed._prefix_replay.limits,predictor_factory)
                        bad_zero=any(np.any(pred.local_power_rows(proposed.snapshots[k],proposed.commands[k],np.array(pre.rows[k]['theta_qp_J']))[1]<-1e-8) for k in range(N) if planned['rows'][k]['qp'].get('cheap_nominal',False) and pre.policy_modes[k]!='pending')
                        if bad_zero:
                            if N>10:N=10;continue
                            error=dict(stage='actual_zero_optimum_failed');attempts.append(error);break
                    cert=proposed;cursor=0;modes=[candidate_dispatch_mode(r) for r in planned['rows']]
                    if pre.first_guard_index is not None:modes[pre.first_guard_index:]=['pending']*(N-pre.first_guard_index)
                    commit_native(sim,cert,0,N,modes,case=case,nominal_adapter=nominal_adapter)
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
                commit_native(sim,cert,cursor,N,pre.policy_modes,case=case,nominal_adapter=nominal_adapter)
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
        if yield_snapshot is not None and case.frame=='world':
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
        transfers_J=0.,recovery_scope='N/A in short direct fixtures; main independently gated recharge/Recover remains accepted Stage9')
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


def run_applied_case(record,case,out,config=None,*,predictor_factory=None,nominal_adapter=None):
    config=config or stress_config();sim=load_source(record)
    entry=HybridSnapshot.capture(sim,1.+config.b_E0_J,sim.data.qfrc_actuator,np.zeros(sim.model.nv))
    result=_run_applied(sim,entry,out,case,config,predictor_factory=predictor_factory,nominal_adapter=nominal_adapter)
    result.update(source_record=record,source_model_sha256=record["model_sha256"],base_commit=BASE,
        force_profile_derivative="dpH=-fdot_H.T vH-fH.T aH; direct prescribed force, no spring D term",
        physical_truth="native actually applied force/actuator torque; independent known simulated input, not a force estimator",
        source_git_head=subprocess.check_output(["git","rev-parse","HEAD"],text=True).strip())
    kinds=[e['kind'] for e in result['events']]
    result['track_completed']=(result['outcome']=='pass' and result['final_mode']=='Track'
        and result['metrics']['physical_horizon_s']>=case.track_s-1e-8)
    result['candidate_failure_fallback']=('candidate_failure' in kinds)
    result['regime']=('unsupported_initial_common_backup' if result['metrics']['native_rows']==0 else
        'actual_failed_fixture' if result['outcome']!='pass' else
        'verified_candidate_failure_fallback' if result['candidate_failure_fallback'] else
        'controller_guard_terminal_Yield' if result['terminal_latched'] else
        'human_guard_Brake_Yield' if 'human_guard_brake' in kinds else
        'Track_completed' if result['track_completed'] else 'finite_applied_prefix_only')
    write(Path(out)/"summary.json",result)
    return result


def screen_case(source_record,case,out,config=None,*,open_s=.24,backup_at_s=.1):
    config=config or stress_config()
    started=perf_counter();out=Path(out);out.mkdir(parents=True,exist_ok=False)
    sim=load_source(source_record);t0=float(sim.data.time)
    body,local=SITES[case.site]
    wrench=case.wrench(t0)
    limits=configured_fast_limits(config,force_low_N=config.Track_force_low_N)
    truth=DirectFastReplay(sim,hand=wrench,sim_truth=True,limits=limits)
    ledger_config=LedgerConfig(1.+config.b_E0_J,1.,config.B_H0_J,controller_energy_cap(config),config.H_cap_J)
    state=FastSnapshot(integration_state(sim.model,sim.data),ledger_config.E_c0,ledger_config.B_H0,
        ledger_config.E_min,ledger_config.E_cap,ledger_config.H_cap,sim.data.qfrc_actuator.copy())
    initial=state;controller=sim.controller;parts=[];requests=[];commands=[];first=None
    checkpoints=[state];phase_values=[float(controller.circle_phase)]
    d,p0,v0,_=truth.evaluate(initial)
    world_direction=(wrench.direction if wrench.frame=='world' else
                     d.xmat[sim.model.body(body).id].reshape(3,3)@wrench.direction)
    dot=float(world_direction@v0);speed=float(np.linalg.norm(v0))
    cosine=dot/speed if speed else 0.
    orientation=('near_transverse' if abs(cosine)<=.25 else 'assisting' if dot>0 else 'opposing')
    for k in range(round(open_s/sim.timing.control_period)):
        data,*_=truth.evaluate(state)
        ctrl=controller_from_bytes(controller_bytes(controller),truth.model)
        try:request=ctrl.compute(data)
        except RuntimeError as exc:
            first=dict(kind='nominal_reference_exception',time_s=float(data.time),detail=str(exc));break
        actual=apply_torque_limits(request,state.previous,truth.arm.torque_limit,
            np.asarray(limits.slew_Nm_s),sim.timing.control_period)
        ctrl.filter_intervened=bool(np.max(abs(actual-request))>1e-10)
        result=truth.replay(state,actual,stop_on_first_violation=True)
        if not result.trace:
            first=(getattr(result,'first_violation',None) or dict(kind=result.reasons[0] if result.reasons else 'incomplete_native_step'));break
        parts.append(result.trace);commands.append(actual.copy());requests.append(request.copy())
        if not result.accepted or len(result.trace['t'])!=sim.timing.control_interval:
            first=(getattr(result,'first_violation',None) or dict(kind=result.reasons[0] if result.reasons else 'incomplete_native_step'));break
        ctrl.observe(truth.model,truth.data,float(result.trace['t'][-1]))
        controller=ctrl
        state=FastSnapshot(result.final_state.copy(),float(result.trace['E_c'][-1]),float(result.trace['balances'][-1,1]),
            state.E_min,state.E_cap,state.H_cap,result.trace['tau_a'][-1].copy())
        checkpoints.append(state);phase_values.append(float(ctrl.circle_phase))
    if not parts:
        raise RuntimeError('screen has no actual native prefix: '+repr(first))
    trace={key:np.concatenate([part[key] for part in parts]) for key in parts[0]}
    trace['debit']=initial.balances-trace['balances']
    # Independent same-quadrature settlement audit over ALL actual open samples.
    audit=DualLedger(ledger_config);settlement_error=0.
    for j in range(len(trace['t'])):
        audit.settle(sim.model.opt.timestep,P_a=float(trace['Pa'][j]),p_H=float(trace['pH'][j]))
        settlement_error=max(settlement_error,float(abs(np.array([audit.state.b_E,audit.state.B_H])-trace['balances'][j]).max()))
    backup_index=min(round(backup_at_s/sim.timing.control_period),len(checkpoints)-1)
    backup_source=checkpoints[backup_index]
    backup_trials=[]
    for duration in config.brake_durations_s:
        backup=DirectCommonBrakeRollout(sim,hand=wrench,config=BrakeConfig(yield_duration_s=config.yield_s,
            brake_duration_s=duration,strategy=config.brake_strategy,limits=configured_fast_limits(config)))
        bd,*_=backup._evaluate(backup_source)
        plan=backup.plan(AugmentedBrakeState(backup_source,float(bd.time),task_mode='unfiltered-screen',
                                           task_phase_rad=phase_values[backup_index]))
        backup_trials.append(dict(duration_s=duration,feasible=plan.feasible,first_failure=plan.first_failure))
        if plan.feasible:break
    np.savez_compressed(out/'open_trace.npz',**trace,requested_torque_Nm=np.asarray(requests),
                        actual_fast_torque_Nm=np.asarray(commands))
    np.savez_compressed(out/'backup_source.npz',state=backup_source.state,previous=backup_source.previous,
        E_c=backup_source.E_c,B_H=backup_source.B_H,E_min=backup_source.E_min,
        E_cap=backup_source.E_cap,H_cap=backup_source.H_cap)
    if plan.trace:
        keys=['t','t_end','Pa','pH','balances','debit','spill','human_force','human_v','Fn','phase']
        np.savez_compressed(out/'backup_accounts.npz',**{key:plan.trace[key] for key in keys})
    if first is not None:
        failed_source=checkpoints[-1]
        np.savez_compressed(out/'last_valid_fast_source.npz',state=failed_source.state,
            previous=failed_source.previous,E_c=failed_source.E_c,B_H=failed_source.B_H,
            E_min=failed_source.E_min,E_cap=failed_source.E_cap,H_cap=failed_source.H_cap,
            controller_blob=np.frombuffer(controller_bytes(controller),np.uint8))
    dt=sim.model.opt.timestep;end=float(trace['t_end'][-1])
    metadata=dict(case_id=case.case_id,case=asdict(case),wrench=wrench.to_dict(),
        source=source_record,scope='original native unfiltered nominal + independent hypothetical common backup SCREEN',
        applied_supervisor=False,known_force_prescribed=True,start_g_zero=wrench.window(t0)[0]==0.,
        initial_fixture_balances_J=initial.balances,initial_E_c_J=initial.E_c,
        initial_human_point_m=p0,initial_human_velocity_m_s=v0,initial_world_direction=world_direction,
        initial_unit_force_dot_velocity_m_s=dot,initial_direction_cosine=cosine,
        orientation_class=orientation,near_transverse_cosine_tolerance=.25,
        initial_power_sign=('input_recharge' if dot>0 else 'outgoing_drain' if dot<0 else 'zero'),
        open_complete=first is None,actual_native_prefix_s=end-t0,actual_native_samples=len(trace['t']),
        first_violation=first,minimum_balances_J=trace['balances'].min(axis=0),
        maximum_prefix_debits_J=np.maximum(0.,trace['debit'].max(axis=0)),
        final_balances_J=trace['balances'][-1],human_outgoing_work_J=audit.work_h,
        human_positive_outgoing_work_J=float(np.maximum(trace['pH'],0).sum()*dt),
        motor_work_J=audit.work_a,spill_J=trace['spill'].sum(axis=0),
        force_impulse_world_Ns=trace['human_force'].sum(axis=0)*dt,
        magnitude_impulse_Ns=float(np.linalg.norm(trace['human_force'],axis=1).sum()*dt),
        analytic_magnitude_impulse_Ns=wrench.magnitude_impulse(t0,end),
        maximum_human_force_N=float(np.linalg.norm(trace['human_force'],axis=1).max()),
        maximum_human_speed_m_s=float(np.linalg.norm(trace['human_v'],axis=1).max()),
        maximum_joint_speed_rad_s=float(abs(trace['v']).max()),
        task_force_range_N=[float(min(trace['Fn'].min(),trace['Fn_end'].min())),float(max(trace['Fn'].max(),trace['Fn_end'].max()))],
        max_power_crosscheck_error_W=float(abs(trace['power_identity_error']).max()),
        max_settlement_replay_error_J=settlement_error,ledger_closure_J=audit.closure(),
        predictor_solref_s=.021,plant_solref_s=.020,predictor_not_used_for_this_screen=True,
        zero_dissipation_credit=True,no_in_run_resets=True,
        backup=dict(scope='hypothetical independent paired trajectory, NOT applied to open run',
            checkpoint_fast_index=backup_index,time_s=float(bd.time),feasible=plan.feasible,
            first_failure=plan.first_failure,reserves_J=plan.reserves_J,metadata=plan.metadata,
            wall_seconds=plan.seconds,trials=backup_trials),wall_seconds=perf_counter()-started)
    metadata['magnitude_impulse_error_Ns']=metadata['magnitude_impulse_Ns']-metadata['analytic_magnitude_impulse_Ns']
    write(out/'summary.json',metadata)
    write(out/'artifacts.json',{p.name:dict(bytes=p.stat().st_size,sha256=sha(p)) for p in sorted(out.iterdir()) if p.is_file()})
    return metadata


def diagnose_screen_failure(record,case,screen_dir,config=None):
    """Counterfactual local hard-row analysis; never dispatches a command."""
    config=config or stress_config();folder=Path(screen_dir)
    source=folder/'last_valid_fast_source.npz'
    if not source.exists():return None
    sim=load_source(record)
    with np.load(source) as z:
        restore_state(sim.model,sim.data,z['state']);sim.data.qfrc_actuator[:]=z['previous']
        sim.controller=controller_from_bytes(z['controller_blob'].tobytes(),sim.model)
        initial=FastSnapshot(z['state'].copy(),float(z['E_c']),float(z['B_H']),float(z['E_min']),
            float(z['E_cap']),float(z['H_cap']),z['previous'].copy())
    hand=case.wrench(record['actual_time_s'])
    observer(sim,LedgerConfig(initial.E_c,initial.E_min,initial.B_H,initial.E_cap,initial.H_cap),hand)
    limits=configured_fast_limits(config,force_low_N=config.Track_force_low_N)
    predictor=make_predictor(sim,hand,case,config,limits)
    common=DirectCommonBrakeRollout(sim,hand=hand,config=BrakeConfig(strategy=config.brake_strategy,
        limits=configured_fast_limits(config)))
    request,_=nominal(sim,initial,common)
    command=apply_torque_limits(request,initial.previous,sim.arm.torque_limit,np.asarray(limits.slew_Nm_s),.001)
    linear=predictor.linearize(initial,command)
    problem=HardProblem(command,initial.previous,sim.arm.torque_limit,np.asarray(limits.slew_Nm_s),.001,
        linear['hard_A'],linear['hard_upper'],tuple(linear['hard_names']),linear['hard_tolerances'])
    out=folder/'counterfactual_hard_analysis'
    from .circular_reference import circle_phase
    phase,*_=circle_phase(max(0.,float(initial.state[0])-sim.controller.circle_start),sim.controller.circle)
    save_problem(out,problem,metadata=dict(case_id=case.case_id,source_snapshot_sha256=snapshot_signature(initial),
        last_valid_fast_boundary_s=float(initial.state[0]),reference_phase_rad=float(phase),
        scope='counterfactual affine diagnostic at last valid UNFILTERED screening state; no applied-QP claim',
        input=hand.to_dict()))
    result=diagnose_hard_rows(problem);write(out/'diagnostic.json',result)
    return dict(path=str(out.resolve()),hard_affine_feasible=result['original_hard_problem']['feasible'],
        phase_one_objective=result['phase_one'].get('objective_normalized'),
        conflict_groups=result['coarse_minimal_infeasible_group_sets'],
        constant_inconsistent_rows=result['constant_inconsistent_rows'])


def native_footprint_audit(record,log_path,q_key='q'):
    """Kinematic audit of saved actual native poses; no dynamics or rerun."""
    from .stage8_circle import tool_footprint_margin
    model=mujoco.MjModel.from_binary_path(record['model_path']);data=mujoco.MjData(model)
    with np.load(log_path) as z:q=z[q_key].copy() if q_key in z else np.empty((0,model.nq))
    minimum=float('inf')
    for pose in q:
        data.qpos[:]=pose;mujoco.mj_kinematics(model,data)
        minimum=min(minimum,float(tool_footprint_margin(model,data).min()))
    return dict(native_pose_samples=len(q),minimum_whole_tool_table_edge_margin_m=None if not len(q) else minimum,
        all_sampled_footprints_inside=not len(q) or minimum>=0,
        scope='posthoc geometry at stored native poses; no added controller row or continuous intersample guarantee')
