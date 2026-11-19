"""Exact causal replay and matrix capture for Stage8's 200 mm late QP failure.

Only recorded PAST native commands/known forces reconstruct the actual source.
Future ten-step proposals use sampled state and the independently calibrated
predictor. Immutable already-queued reserve payloads are matched by send ID.
This is a private unissued-candidate diagnostic, never a full-run reset.
"""
import argparse
from dataclasses import replace
import hashlib,json
from pathlib import Path
from time import perf_counter
from types import FunctionType
import numpy as np
from .stage7_failure_probe import history_computes_nominal

def probe_late_failure(source,out,*,baseline_solver_dir=None,capture_time_s=None):
    # Imports are lazy: the analytical Stage5 diagnostic module has no native
    # dependency or callbacks. This separate driver is explicitly opt-in.
    from .circular_reference import make_circle_sim
    from .energy_state import HybridSnapshot
    from .oracle_physics import HumanPort,integration_state
    from .dual_fast_step import FastReplay,FastSnapshot,snapshot_signature
    from .compliant_yield import apply_torque_limits
    from .common_brake import CommonBrakeRollout,BrakeConfig
    from .recover_reference import RecoverCircularForceController,RecoveryConfig
    from .continuous_demo import DemoConfig,physical_nominal,private_clone,advance_private,Predictor,state,controller_energy_cap
    from .demo_runtime import RuntimeContactLedger
    from .paid_recovery import PaidRecovery,RecoveryConfig as PaidConfig
    from .dual_ledger import LedgerConfig
    from .demo_hands import CompositeHand
    from . import demo_qp
    from .stage5_feasibility import HardProblem,save_problem,diagnose_hard_rows,load_problem
    source=Path(source);out=Path(out);out.mkdir(parents=True,exist_ok=False)
    read=lambda name:json.loads((source/name).read_text())
    config=DemoConfig(**read('config.json')['config']);rows=read('ticks.json');events=read('events.json')
    energy_cap=controller_energy_cap(config)
    (out/'executed_driver.py').write_bytes(Path(__file__).read_bytes())
    baseline_dir=None if baseline_solver_dir is None else Path(baseline_solver_dir)
    solver_demo=Path('kuka_table_sim/demo_qp.py') if baseline_dir is None else baseline_dir/'baseline_demo_qp.py'
    solver_dual=Path('kuka_table_sim/dual_candidate_qp.py') if baseline_dir is None else baseline_dir/'baseline_dual_candidate_qp.py'
    (out/'baseline_demo_qp.py').write_bytes(solver_demo.read_bytes())
    (out/'baseline_dual_candidate_qp.py').write_bytes(solver_dual.read_bytes())
    solver=demo_qp.solve_with_retry
    if baseline_dir is not None:
        import importlib.util,sys
        def frozen_module(name,path):
            spec=importlib.util.spec_from_file_location(name,path)
            module=importlib.util.module_from_spec(spec);sys.modules[name]=module;spec.loader.exec_module(module)
            return module
        frozen_dual=frozen_module('kuka_table_sim._stage8_frozen_dual_candidate',solver_dual)
        frozen_demo=frozen_module('kuka_table_sim._stage8_frozen_demo_qp',solver_demo)
        frozen_demo.solve_candidate=frozen_dual.solve_candidate
        solver=frozen_demo.solve_with_retry
    attempt=next(a for a in read('attempts.json') if a.get('reason')=='proposal_rejected_stored_fallback')
    detail=attempt.get('detail',{})
    if detail.get('stage')!='candidate' or 'qp' not in detail or 'time_s' not in detail:
        raise ValueError('this narrow late solver probe requires an archived candidate-QP rejection; other physical/recovery cases need their own causal driver')
    target=attempt['time_s'] if capture_time_s is None else float(capture_time_s);expected=detail['qp'];future=detail['time_s']
    program=CompositeHand.from_dict(read('entry_TerminalYield.json')['without_secondary'])
    with np.load(source/'physical_log.npz') as z:
        log={k:z[k].copy() for k in ('t','q','qvel','tau_a','ctrl','human_force','E_c_start','B_H_start')}
    entry=HybridSnapshot.load(source/'initial.npz');sim=entry.fork(make_circle_sim(record=False))
    sim.data.qfrc_actuator[:]=entry.previous;sim.power_observer=None
    port=HumanPort(sim.model,program.body,program.local)
    common=CommonBrakeRollout(sim,hand=program,config=BrakeConfig(yield_duration_s=config.yield_s))
    recover_at=next((e['time'] for e in events if e['kind']=='verified_recover_started'),None)
    if recover_at is not None:
        raise ValueError('this narrowly scoped 200mm nominal late fixture has no prior Recover; use its explicitly bound replay if scope changes')
    target_index=int(np.argmin(abs(log['t']-target)));cursor=0;max_request=0.;recovered=False
    class Held:
        def __init__(self,original):self.original=original;self.tau_cmd=entry.previous.copy()
        def compute(self,data):
            nonlocal max_request,recovered
            k=cursor;row=rows[k//4];now=float(data.time)
            previous=entry.previous if k==0 else log['tau_a'][k-1]
            snapshot=FastSnapshot(integration_state(sim.model,data),float(log['E_c_start'][k]),
                float(log['B_H_start'][k]),1.,energy_cap,config.H_cap_J,previous.copy())
            if recover_at is not None and not recovered and abs(now-recover_at)<1e-8:
                d,*_=common._evaluate(snapshot)
                self.original=RecoverCircularForceController.from_controller(self.original,d,
                    config=RecoveryConfig(connector_duration_s=1.2,force_ramp_s=1.2));recovered=True
            if history_computes_nominal(row):
                held=sim.controller;sim.controller=self.original
                try:request,controller=physical_nominal(sim,snapshot,common)
                finally:sim.controller=held
                self.original=controller
                if row.get('requested_Nm') is None:raise RuntimeError('missing actual causal request record')
                error=float(abs(request-np.asarray(row['requested_Nm'])).max());max_request=max(max_request,error)
                if error>1e-10:raise RuntimeError(f'causal nominal request mismatch at {now}: {error}')
                self.original.filter_intervened=bool(np.max(abs(log['tau_a'][k]-request))>1e-10)
            self.tau_cmd=log['ctrl'][k].copy();return self.tau_cmd.copy()
        def observe(self,model,data,t):
            observe=getattr(self.original,'observe',None)
            if observe is not None:observe(model,data,t)
        def __getattr__(self,name):return getattr(self.original,name)
    held=Held(sim.controller);sim.controller=held
    sim.disturbance=lambda t,d:port.apply(d,log['human_force'][cursor],np.zeros(sim.model.nv))
    started=perf_counter();failure=None
    try:
        for cursor in range(target_index):
            if not np.array_equal(sim.data.qpos,log['q'][cursor]) or not np.array_equal(sim.data.qvel,log['qvel'][cursor]):
                raise RuntimeError(f'native q/v bitwise mismatch at {sim.data.time}')
            sim.advance(1)
        if not np.array_equal(sim.data.qpos,log['q'][target_index]) or not np.array_equal(sim.data.qvel,log['qvel'][target_index]):
            raise RuntimeError('source boundary q/v bitwise mismatch')
    except Exception as exc:failure=str(exc)
    sim.controller=held.original
    record=dict(actual_source_time_s=target,prospective_failure_time_s=future,native_steps=target_index,
        q_v_bitwise_match=failure is None,requested_torque_max_error_Nm=max_request,
        requested_torque_existing_tolerance_Nm=1e-10,controller_recovery_reconstructed=recovered,
        reconstruction_seconds=perf_counter()-started,first_failure=failure,
        driver_sha256=hashlib.sha256(Path(__file__).read_bytes()).hexdigest(),
        solver_source_sha256=dict(demo_qp=hashlib.sha256(solver_demo.read_bytes()).hexdigest(),dual_candidate_qp=hashlib.sha256(solver_dual.read_bytes()).hexdigest()),
        solver_scope='current solver' if baseline_dir is None else 'isolated frozen archived solver modules; live globals unchanged',
        history='recorded actual commands/past known forces; no past QP or backup solve',
        prospective='current sampled state/candidate input/known force program; no realized future force oracle')
    if failure:
        (out/'reconstruction.json').write_text(json.dumps(record,indent=2)+'\n');return record
    snapshot=FastSnapshot(integration_state(sim.model,sim.data),float(log['E_c_start'][target_index]),
        float(log['B_H_start'][target_index]),1.,energy_cap,config.H_cap_J,log['tau_a'][target_index-1].copy())
    HybridSnapshot.capture(sim,snapshot.E_c,snapshot.previous,np.zeros(sim.model.nv)).save(
        out/'late_anchor.npz',B_H=snapshot.B_H,E_min=snapshot.E_min,E_cap=snapshot.E_cap,H_cap=snapshot.H_cap)
    (out/'forensic_known_program.json').write_text(json.dumps(program.to_dict(),indent=2)+'\n')
    if capture_time_s is not None:
        record.update(anchor_only=True,actual_source_unchanged=True,total_seconds=perf_counter()-started)
        (out/'summary.json').write_text(json.dumps(record,indent=2)+'\n')
        return record
    paid=PaidRecovery(PaidConfig(transfer_rate_J_s=config.transfer_rate_J_s,target_B_H_J=config.B_target_J,
                               eta_E_J=config.eta_E_J,eta_H_J=config.eta_H_J))
    observer=RuntimeContactLedger(sim,LedgerConfig(snapshot.E_c,1.,snapshot.B_H,snapshot.E_cap,snapshot.H_cap),paid,program,carry_previous_known=True)
    sim.power_observer=observer;sim.disturbance=observer.human.apply
    branch=private_clone(sim,program);common=CommonBrakeRollout(branch,hand=program,config=BrakeConfig(yield_duration_s=config.yield_s))
    limits=replace(common.config.limits,force_low_N=config.Track_force_low_N)
    truth=FastReplay(branch,hand=program,sim_truth=True,limits=limits)
    class CapturePredictor(Predictor):
        def linearize(self,*args,**kw):
            self.last_linear=super().linearize(*args,**kw);return self.last_linear
    predictor=CapturePredictor(branch,hand=program,normal_time_scale=1.05,limits=limits,config=config)
    count=round((future-target)/.001)+1
    source_row=rows[target_index//4]
    raw=np.asarray(source_row['raw_theta_J'],float).copy();shaped=np.asarray(source_row['theta_qp_J'],float).copy()
    queued=[]
    for event in events:
        if event['kind']!='reserve_scheduled' or event['time']>target+1e-9 or event['available_at']<=target+1e-9:continue
        receipt=next((e for e in events if e['kind']=='reserve_received' and e['order']==event['order']),None)
        if receipt is None:raise RuntimeError('missing archived payload for already queued reserve order '+str(event['order']))
        queued.append(dict(order=event['order'],sampled_at=event['sampled_at'],sent_at=event['sent_at'],available_at=event['available_at'],theta_raw_J=receipt['theta_sw_J'],payload_provenance='immutable already-queued message payload recovered from later receipt by matching send order, not a future plant rollout'))
    from .dual_candidate_qp import advance_shaping
    theta=[];raw_schedule=[]
    order=source_row['reserve_order']
    for j in range(count):
        now=target+.001*j
        for packet in sorted(queued,key=lambda x:(x['available_at'],x['order'])):
            if packet['available_at']<=now+1e-9 and packet['order']>order:raw=np.asarray(packet['theta_raw_J'],float);order=packet['order']
        if j:shaped=advance_shaping(shaped,raw,np.asarray([config.gamma_E_J_s,config.gamma_H_J_s]),.001)
        theta.append(shaped.copy());raw_schedule.append(raw.copy())
    captured=[]
    def solve_capture(*args,**kwargs):
        current=state(branch);linear=predictor.last_linear
        problem=HardProblem(args[0],args[1],args[2],args[3],args[4],args[5],args[6],
            tuple(linear['hard_names']),kwargs.get('hard_tolerances'))
        folder=out/f'problem_{len(captured):02d}'
        save_problem(folder,problem,qp_data=dict(soft_A=args[7],soft_upper=args[8],normalizers=args[9],
            slack_weights=args[10],H=args[11],soft_tolerances=kwargs.get('soft_tolerances'),soft_enabled=(np.ones(len(args[8]),dtype=bool) if kwargs.get('soft_enabled') is None else kwargs['soft_enabled'])),
            metadata=dict(source_run=str(source),causal_reconstruction=True,actual_source_time_s=target,
                prospective_time_s=float(branch.data.time),snapshot_sha256=snapshot_signature(current)),
            solver_options=dict(lex_tolerance=1e-8,solver_tolerance=1e-9))
        result,attempts=solver(*args,**kwargs);diagnostic=diagnose_hard_rows(problem)
        (folder/'diagnostic.json').write_text(json.dumps(diagnostic,indent=2)+'\n')
        captured.append(dict(folder=str(folder),time_s=float(branch.data.time),status=result.status,
            hard_feasible=diagnostic['original_hard_problem']['feasible'],timings=result.timings,
            tracking_cost=result.diagnostics.get('tracking_cost'),level1_optimum=result.level1_optimum,
            level1_objective_from_diagnostics=result.diagnostics.get('level1_optimum'),
            normalized_slack_cost=result.normalized_slack_cost,
            attempts=[dict(status=a['status'],max_iter=a['max_iter'],iterations=a['diagnostics'].get('level2_iterations'),timings=a['timings'],diagnostics=a['diagnostics']) for a in attempts]))
        return result,attempts
    globals_=dict(demo_qp.candidate.__globals__);globals_['solve_with_retry']=solve_capture
    probe=FunctionType(demo_qp.candidate.__code__,globals_,'stage5_capture_candidate',demo_qp.candidate.__defaults__)
    probe.__kwdefaults__=dict(demo_qp.candidate.__kwdefaults__)
    prospective=[]
    for j in range(count):
        current=state(branch);now=float(branch.data.time);balances=current.balances
        raw=raw_schedule[j];guard='controller' if balances[0]<=raw[0] else 'human' if balances[1]<=raw[1] else None
        request,controller=physical_nominal(branch,current,common)
        nominal=apply_torque_limits(request,current.previous,branch.arm.torque_limit,np.asarray(limits.slew_Nm_s),.001)
        checked,row,reason=probe(branch,current,nominal,program,theta[j],predictor,truth)
        prospective.append(dict(index=j,t_s=now,both_actual_private_balances_J=balances,known_raw_threshold_J=raw,shaped_threshold_J=theta[j],raw_guard_before_QP=guard,QP=row,reason=reason,original_truth_accepted=bool(checked is not None and checked.accepted)))
        if reason:
            np.savez_compressed(out/'failed_private_state.npz',state=current.state,previous=current.previous,b_E=current.balances[0],B_H=current.B_H)
            record['first_failure']=dict(index=j,unapplied_prospective_time_s=now,reason=reason,raw_guard_before_QP=guard)
            record['failed_intercept_max_error']=float(abs(np.asarray(row['soft_intercepts'])-expected['soft_intercepts']).max())
            break
        controller.filter_intervened=bool(np.max(abs(np.asarray(row['torque_Nm'])-request))>1e-10)
        advance_private(branch,row['torque_Nm'],checked,controller)
    guards=[r for r in prospective if r['raw_guard_before_QP'] is not None]
    record.update(queued_reserve_payloads=queued,prospective_records=prospective,captured_problems=captured,
        first_known_raw_guard=None if not guards else {k:guards[0][k] for k in ('t_s','both_actual_private_balances_J','known_raw_threshold_J','raw_guard_before_QP')},
        actual_source_unchanged=snapshot_signature(state(sim))==snapshot_signature(snapshot),
        hypothesis_known_guard_preempts_failed_QP=bool(guards and record.get('first_failure') and guards[0]['t_s']<=record['first_failure']['unapplied_prospective_time_s']+1e-9),
        scope='Causal actual history then replay of rejected PRIVATE proposal only. A known future raw guard is recorded before each QP. Continuing that private rejected proposal after such a guard is diagnostic reconstruction of the original planner, not legal physical dispatch.',total_seconds=perf_counter()-started)
    (out/'summary.json').write_text(json.dumps(record,indent=2,default=lambda v:v.tolist() if hasattr(v,'tolist') else str(v))+'\n');return record




def probe_repaired(anchor,out):
    """Current solver on the exact source; no anchor enters a full scenario."""
    from .circular_reference import make_circle_sim
    from .energy_state import HybridSnapshot
    from .continuous_demo import DemoConfig,plan_prefix,ContinuationCache,state,write
    from .demo_hands import CompositeHand
    from .demo_runtime import RuntimeContactLedger,controller_state_hash
    from .dual_ledger import LedgerConfig
    from .dual_fast_step import snapshot_signature
    from .paid_recovery import PaidRecovery,RecoveryConfig as PaidConfig
    from .dual_candidate_qp import advance_shaping
    anchor,out=Path(anchor),Path(out);out.mkdir(parents=True,exist_ok=False);started=perf_counter()
    (out/'executed_driver.py').write_bytes(Path(__file__).read_bytes())
    prior=json.loads((anchor/'summary.json').read_text())
    if not (prior['q_v_bitwise_match'] and prior['requested_torque_max_error_Nm']==0):
        raise ValueError('exact previously audited causal anchor required')
    source=Path(prior['captured_problems'][0]['folder']).parent
    # The original full-run source path is recorded in each saved problem.
    matrix=json.loads((anchor/'problem_04'/'problem.json').read_text())
    original=Path(matrix['metadata']['source_run'])
    cfg=DemoConfig(**json.loads((original/'config.json').read_text())['config'])
    snap=HybridSnapshot.load(anchor/'late_anchor.npz');sim=snap.fork(make_circle_sim(record=False))
    sim.data.qfrc_actuator[:]=snap.previous
    with np.load(anchor/'late_anchor.npz') as z:BH=float(z['B_H']);Emin=float(z['E_min']);Ecap=float(z['E_cap']);Hcap=float(z['H_cap'])
    program=CompositeHand.from_dict(json.loads((anchor/'forensic_known_program.json').read_text()))
    paid=PaidRecovery(PaidConfig(transfer_rate_J_s=cfg.transfer_rate_J_s,target_B_H_J=cfg.B_target_J,
        eta_E_J=cfg.eta_E_J,eta_H_J=cfg.eta_H_J))
    obs=RuntimeContactLedger(sim,LedgerConfig(float(snap.energy),Emin,BH,Ecap,Hcap),paid,program,carry_previous_known=True)
    sim.power_observer=obs;sim.disturbance=obs.human.apply
    before=(snapshot_signature(state(sim)),controller_state_hash(sim.controller),repr(vars(obs.ledger)),
        repr(vars(obs.paid)),sim.n_steps,sim.n_control_updates,len(obs.rows))
    records=prior['prospective_records'];theta=[np.asarray(r['shaped_threshold_J']) for r in records]
    raw=[np.asarray(r['known_raw_threshold_J']) for r in records]
    # Extend only to 45.711, before a new slow sample at .710 could arrive at
    # .712/.713. These are STILL the same already-queued message coefficients.
    for _ in range(2):
        theta.append(advance_shaping(theta[-1],raw[-1],np.array([cfg.gamma_E_J_s,cfg.gamma_H_J_s]),.001))
        raw.append(raw[-1].copy())
    planned,error=plan_prefix(sim,program,len(theta),theta,cfg,raw_thresholds=raw)
    count=len(records);commands=np.empty((0,7)) if planned is None else planned['commands'][:count]
    previous=np.asarray([r['QP']['torque_Nm'] for r in records[:-1]])
    parity=planned is not None and np.array_equal(commands[:len(previous)],previous)
    built=None;failure=error
    if planned is not None and error is None and len(commands)==count:
        built,failure=ContinuationCache().build(sim,program,commands,cfg)
    after=(snapshot_signature(state(sim)),controller_state_hash(sim.controller),repr(vars(obs.ledger)),
        repr(vars(obs.paid)),sim.n_steps,sim.n_control_updates,len(obs.rows))
    result=dict(passed=planned is not None and failure is None and built is not None and parity and before==after,
        causal_anchor=str(anchor),original_run=str(original),source_time_s=float(sim.data.time),
        native_history_bitwise_checked=prior['native_steps'],nominal_history_request_error_Nm=prior['requested_torque_max_error_Nm'],
        first_failure=failure,actual_source_unchanged=before==after,
        previous_nine_accepted_torques_bit_identical=parity,
        first_repaired_candidate_time_s=prior['prospective_failure_time_s'],
        repaired_prefix_commands=len(commands),known_raw_guard_stop=None if planned is None else planned.get('stop_before_raw_guard'),
        scope='isolated original causal anchor; current QP+original-model prefixes and complete joint continuation, never a full-run reset',
        unknown_packet_scope='only already queued coefficients; .711 is earlier than new .710 slow result earliest .712 arrival',
        total_seconds=perf_counter()-started)
    if planned is not None:
        write(out/'prospective_rows.json',planned['rows'])
        np.savez_compressed(out/'accepted_commands.npz',commands=commands)
        repaired=planned['rows'][count-1]
        result.update(repaired_QP_status=repaired['qp_status'],repaired_truth_accepted=repaired['native_prefix_valid'],
            repaired_QP=({k:repaired['qp'].get(k) for k in ('status','delta_peak_Nm','solver_attempts','diagnostics','soft_row_margins','active_soft_rows')}),
            all_native_prefixes_accepted=all(r['native_prefix_valid'] for r in planned['rows']))
    if built is not None:
        cert=built['cert'];y=cert.trace['phase']=='Yield'
        np.savez_compressed(out/'joint_continuation_trace.npz',**cert.trace)
        result.update(joint_continuation_feasible=True,selected_brake_duration_s=built['selected_brake_duration_s'],
            brake_candidate_trials=built['brake_candidate_trials'],minimum_banks_J=cert.trace['balances'].min(axis=0),
            paired_reserves_J=cert.remaining_reserves(0),force_peak_N=float(cert.trace['Fn'].max()),
            max_positive_fixed_Yield_pH_W=float(max(0,cert.trace['pH'][y].max())),
            ledger_closure_max_J=float(abs(cert.trace['ledger_error']).max()),
            strict_Yield_entry_s=cert.terminal.metadata['yield_entry_time_s'],
            native_rows=len(cert.trace['t']))
    result['total_seconds']=perf_counter()-started
    write(out/'summary.json',result);return result


def main(argv=None):
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('--source',default='results/stage8_200mm_20261118/continuous_r100_original_budget')
    p.add_argument('--out',required=True);p.add_argument('--baseline-solver-dir');p.add_argument('--repaired-source');p.add_argument('--capture-time',type=float);a=p.parse_args(argv)
    if a.repaired_source:
        r=probe_repaired(a.repaired_source,a.out)
        print(json.dumps({k:r.get(k) for k in ('passed','first_failure','previous_nine_accepted_torques_bit_identical','repaired_truth_accepted','joint_continuation_feasible','known_raw_guard_stop','minimum_banks_J','force_peak_N','actual_source_unchanged','total_seconds')},default=lambda v:v.tolist() if hasattr(v,'tolist') else str(v)))
        return
    r=probe_late_failure(a.source,a.out,baseline_solver_dir=a.baseline_solver_dir,capture_time_s=a.capture_time)
    print(json.dumps({k:r.get(k) for k in ('q_v_bitwise_match','requested_torque_max_error_Nm',
        'actual_source_time_s','prospective_failure_time_s','first_failure','failed_intercept_max_error',
        'actual_source_unchanged','total_seconds')},default=lambda v:v.tolist() if hasattr(v,'tolist') else str(v)))
if __name__=='__main__':main()
