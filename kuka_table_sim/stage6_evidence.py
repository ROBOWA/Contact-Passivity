"""Read-only saved-artifact audit of the original and repaired default demo.

No controller, integration, replay, tuning, or state mutation is performed.
Optional native geometry uses saved q/qvel and FK/Jacobians only. Historical
accepted runs can pass their old checks while failing the stricter E-first gate.
"""
import argparse
from collections import Counter
import hashlib,json,ast
from pathlib import Path
import numpy as np


def read(path,default=None):
    return json.loads(Path(path).read_text()) if Path(path).is_file() else default


def sha(path):
    h=hashlib.sha256()
    with Path(path).open('rb') as f:
        for block in iter(lambda:f.read(1024*1024),b''):h.update(block)
    return h.hexdigest()


def first_byte_difference(a,b):
    """First numeric-bit/string-value difference; ignore incidental Unicode width."""
    a,b=np.asarray(a),np.asarray(b)
    if a.ndim!=b.ndim or a.shape[1:]!=b.shape[1:]:return 0
    n=min(len(a),len(b))
    if not n:return 0 if len(a)!=len(b) else None
    if a.dtype.kind in ('U','S') and b.dtype.kind in ('U','S'):
        changed=np.flatnonzero(np.any((a[:n]!=b[:n]).reshape(n,-1),axis=1))
        return int(changed[0]) if len(changed) else n if len(a)!=len(b) else None
    if a.dtype!=b.dtype:return 0
    left=np.ascontiguousarray(a[:n]).view(np.uint8).reshape(n,-1)
    right=np.ascontiguousarray(b[:n]).view(np.uint8).reshape(n,-1)
    changed=np.flatnonzero(np.any(left!=right,axis=1))
    return int(changed[0]) if len(changed) else n if len(a)!=len(b) else None


def compare_native(accepted,run_arrays):
    out=[];tau=None
    with np.load(Path(accepted)/'physical_log.npz',allow_pickle=False) as z:
        oldt=z['t'];keys=sorted(set(z.files)|set(run_arrays));common=min(len(oldt),len(run_arrays['t']))
        for key in keys:
            if key not in z or key not in run_arrays:
                out.append(dict(array=key,first_difference_index=0,missing_side='accepted' if key not in z else 'run'));continue
            old=z[key];new=run_arrays[key];i=first_byte_difference(old,new)
            item=dict(array=key,accepted_shape=list(old.shape),run_shape=list(new.shape),common_prefix_bytes_equal=i is None or i>=common,
                all_bytes_equal=i is None and old.dtype==new.dtype,comparison='string values (storage width ignored)' if old.dtype.kind in ('U','S') else 'numeric bytes',first_difference_index=i,
                first_difference_time_s=None if i is None else float(run_arrays['t'][i]) if i<len(run_arrays['t']) else float(oldt[i]))
            if key=='tau_a':tau=item.copy()
            out.append(item)
    differences=[r['first_difference_index'] for r in out if r['first_difference_index'] is not None]
    first=min(differences) if differences else None
    physical_keys={'q','qvel','tau_a','P_a','p_H','human_force','human_point','human_velocity','task_force'}
    physical_first=min((r['first_difference_index'] for r in out if r['array'] in physical_keys and r['first_difference_index'] is not None),default=None)
    return dict(array_count=len(out),arrays=out,all_arrays_byte_identical=not differences and all(r.get('all_bytes_equal',False) for r in out),all_arrays_value_or_numeric_bit_identical=not differences,
        common_native_samples=common,all_array_bitwise_prefix_rows=common if first is None else min(first,common),
        prefix_comparison='numeric bits and string values; incidental Unicode storage-width change is not physical divergence',first_any_difference_index=first,first_any_difference_time_s=None if first is None else float(run_arrays['t'][first]) if first<len(run_arrays['t']) else None,
        first_physical_channel_difference_index=physical_first,first_physical_channel_difference_time_s=None if physical_first is None else float(run_arrays['t'][physical_first]) if physical_first<len(run_arrays['t']) else None,
        actuator_torque=tau,interpretation='The historical whole proposal was rejected before application; repaired successful prospective torque may therefore change applied motion before the old future failing sample.')


def qp_accounting(ticks):
    """Deduplicate repeated QP dictionaries inside a committed block, not time totals."""
    seen=set();rows=[];all_status=Counter();attempt_status=Counter()
    for tick in ticks:
        q=tick.get('qp')
        if not isinstance(q,dict):continue
        block=round(float(tick['t_s'])-.001*int(tick.get('block_offset',0)),8)
        fingerprint=hashlib.sha256(json.dumps(q,sort_keys=True,separators=(',',':')).encode()).hexdigest()
        key=(block,fingerprint)
        if key in seen:continue
        seen.add(key);all_status[str(q.get('status','unlogged'))]+=1
        attempts=q.get('solver_attempts',[])
        for a in attempts:attempt_status[str(a.get('status','unlogged'))]+=1
        repaired=[a for a in attempts if a.get('diagnostics',{}).get('eliminated_slack_variables',0)]
        if repaired:
            a=repaired[-1];d=a['diagnostics']
            rows.append(dict(t_s=tick['t_s'],block_start_s=block,final_status=q.get('status'),attempt_count=len(attempts),
                repair_status=a['status'],repair_iterations=d.get('level2_iterations'),repair_timings_s=a.get('timings'),
                all_attempt_timings_s=q.get('solver_timings_s'),tracking_J=d.get('tracking_cost'),
                level1_optimum=d.get('level1_optimum'),level1_lower_bound=d.get('level1_dual_lower_bound'),
                weighted_slack=d.get('normalized_slack_cost'),slack_cost_budget=d.get('slack_cost_budget'),
                slack_budget_error=d.get('lex_cost_error'),max_hard_violation=d.get('max_hard_violation'),
                max_soft_violation=d.get('max_soft_violation'),max_torque_violation_Nm=d.get('max_torque_violation'),
                kkt_stationarity_inf=d.get('kkt_stationarity_inf'),kkt_complementarity_inf=d.get('kkt_complementarity_inf'),
                normalized_duality_gap=d.get('normalized_duality_gap'),optimality_tolerance=d.get('optimality_tolerance')))
    times=[r['repair_timings_s']['total'] for r in rows if r['repair_timings_s']]
    return dict(unique_committed_QP_records=len(seen),status_counts=dict(all_status),attempt_status_counts=dict(attempt_status),
        numerical_recovery_count=len(rows),repaired_nodes=rows,
        repair_total_wall_s=sum(times),repair_max_wall_s=max(times) if times else None,
        deduplication='same canonical QP record at same committed block start counted once; different blocks/states retained',
        scope='committed tick records only; rejected whole-proposal planning is separately retained in attempts.json and block planning wall times')


def audit(accepted,run,*,kinematics=True):
    from .continuous_demo_visuals import applied_qp_delta
    from .continuous_demo_diagnostics import native_tick_indices,derive_tcp
    from .energy_state import HybridSnapshot
    from .scene import load_model,ArmIndex,TimingConfig
    from .common_brake import BrakeConfig
    accepted,run=Path(accepted),Path(run)
    summary=read(run/'summary.json')
    if summary is None:raise ValueError('run summary is absent: wait for completed/failed physical runner output')
    ticks=read(run/'ticks.json',[]);events=read(run/'events.json',[]);attempts=read(run/'attempts.json',[]);blocks=read(run/'blocks.json',[]);transfers=read(run/'transfers.json',[])
    config=read(run/'config.json');oldconfig=read(accepted/'config.json');cfg=config['config'];timing=TimingConfig();limits=BrakeConfig().limits
    from dataclasses import replace
    from .dual_fast_step import tool_speed_margin
    limits=replace(limits,tool_speed_m_s=cfg.get('tool_speed_m_s',.2))
    with np.load(run/'physical_log.npz',allow_pickle=False) as z:a={key:z[key].copy() for key in z.files}
    t=a['t'];tt=np.asarray([r['t_s'] for r in ticks]);modes=np.asarray([r['mode'] for r in ticks]);mapping=native_tick_indices(t,ticks);native_modes=modes[mapping]
    initial=HybridSnapshot.load(run/'initial.npz');oldinitial=HybridSnapshot.load(accepted/'initial.npz')
    initial_identity=dict(physical_controller_previous_signature_equal=initial.signature()==oldinitial.signature(),
        energy_array_equal=bool(np.array_equal(initial.energy,oldinitial.energy)),config_json_equal=config==oldconfig,
        config_parameters_equal=cfg==oldconfig['config'],initial_archive_hash_equal=sha(run/'initial.npz')==sha(accepted/'initial.npz'))
    with np.load(run/'initial.npz') as ni,np.load(accepted/'initial.npz') as oi:
        initial_identity['all_initial_npz_arrays_equal']=set(ni.files)==set(oi.files) and all(np.array_equal(ni[k],oi[k]) for k in ni.files)
    runner_old=accepted/'runner_source.py';runner_new=run/'runner_source.py'
    initial_identity['runner_source_AST_equal']=runner_old.is_file() and runner_new.is_file() and ast.dump(ast.parse(runner_old.read_text()),include_attributes=False)==ast.dump(ast.parse(runner_new.read_text()),include_attributes=False)
    initial_identity['runner_source_bytes_equal']=runner_old.is_file() and runner_new.is_file() and sha(runner_old)==sha(runner_new)
    comparison=compare_native(accepted,a)
    guard=next((e for e in events if e['kind']=='controller_guard_terminal_latch'),None);guard_detail=None
    solver_fallbacks=[e for e in events if e['kind']=='candidate_failure' and ('solver' in str(e.get('reason','')) or 'timeout' in str(e.get('reason','')))]
    if guard:
        when=float(guard['time']);gi=int(np.argmin(abs(tt-when)));tick=ticks[gi];previous=ticks[gi-1] if gi else None
        packet=next((e for e in reversed(events) if e['kind']=='reserve_received' and e.get('order')==tick.get('reserve_order') and e['time']<=when+1e-9),None)
        queued=[e for e in events if e['kind']=='reserve_scheduled' and e['time']<=when+1e-9 and e['available_at']>when+1e-9]
        block=next((b for b in blocks if b['start_s']-1e-9<=when<b['start_s']+.001*b['steps']-1e-9),None)
        native=int(np.argmin(abs(t-when)));balance=[float(a['E_c_start'][native]-1.),float(a['B_H_start'][native])]
        fast_tau=a['tau_a'][::timing.control_interval];before=[e for e in solver_fallbacks if e['time']<=when+1e-9]
        guard_detail=dict(event=guard,tick=tick,previous_actual_tick_mode=None if previous is None else previous['mode'],
            directly_from_Track=previous is not None and previous['mode']=='Track',latest_received_packet=packet,
            scheduled_not_yet_available_packets=queued,committed_block=block,
            pending_command_flag=bool(tick.get('pending_command',False)),scheduled_phase=tick.get('scheduled_phase'),
            original_initial_held_delay_steps=BrakeConfig().initial_delay_steps,
            next_realized_fast_torques_Nm=fast_tau[gi:gi+min(5,len(ticks)-gi)].tolist(),
            full_requested_actuator_queue_snapshot=None,queue_scope='Full requested queue not independently journaled; tick pending/block fields, realized commands and prefix-verification record retained.',
            independently_recorded_same_time_balances_J=balance,
            recorded_balance_max_error_J=float(abs(np.asarray(balance)-np.asarray(tick['actual_balances_J'])).max()),
            E_balance_minus_raw_threshold_J=float(tick['actual_balances_J'][0]-tick['raw_theta_J'][0]),
            E_balance_minus_shaped_threshold_J=float(tick['actual_balances_J'][0]-tick['theta_qp_J'][0]),
            raw_threshold_minus_R_eta_J=(np.asarray(tick['raw_theta_J'])-np.asarray(tick['reserves_J'])-np.asarray([cfg['eta_E_J'],cfg['eta_H_J']])).tolist(),
            solver_failure_fallbacks_before_guard=before,guard_before_any_solver_failure_fallback=not before)
    qp=qp_accounting(ticks);delta=np.array([applied_qp_delta(r) for r in ticks]);epsilon=float(cfg['intervention_epsilon_Nm']);episodes={}
    for name,episode in summary.get('episodes',{}).items():
        selection=(tt>=episode['start_s']-1e-9)&(tt<episode['end_s']-1e-9)
        episodes[name]=dict(summary=episode,observed_tick_count=int(selection.sum()),observed_modes=sorted(set(modes[selection])),
            observed_corrected_steps=int(np.sum(delta[selection]>epsilon)),observed_peak_correction_Nm=float(delta[selection].max()) if selection.any() else None)
    human_guard=next((e for e in events if e['kind']=='human_guard_brake'),None)
    strong=episodes.get('strong',{});medium=episodes.get('medium',{});weak=episodes.get('weak',{})
    strong_pre=int(np.sum((tt>=summary.get('episodes',{}).get('strong',{}).get('start_s',np.inf)-1e-9)&(tt<(human_guard['time'] if human_guard else -np.inf)-1e-9)&(delta>epsilon)))
    model=load_model();arm=ArmIndex.from_model(model);torque=arm.torque_limit;slew=np.asarray(limits.slew_Nm_s)
    fast_tau=a['tau_a'][::timing.control_interval];changes=np.diff(np.vstack([initial.previous,fast_tau]),axis=0)/timing.control_period
    joint_lo=model.jnt_range[arm.joint_ids,0]+limits.joint_margin_rad;joint_hi=model.jnt_range[arm.joint_ids,1]-limits.joint_margin_rad
    physical=dict(native_sampling='actual recorded native pre-integration channels; endpoint/intersample bounds are not reconstructed here',
        Fn_range_N=[float(a['task_force'][:,2].min()),float(a['task_force'][:,2].max())],force_upper_margin_N=float(limits.force_high_N-a['task_force'][:,2].max()),
        Track_force_lower_margin_N=float(a['task_force'][native_modes=='Track',2].min()-cfg['Track_force_low_N']) if cfg['Track_force_low_N'] is not None and np.any(native_modes=='Track') else None,
        actual_torque_peak_utilization=float((abs(a['tau_a'])/torque).max()),actual_torque_min_margin_Nm=float((torque-abs(a['tau_a'])).min()),
        actual_slew_peak_Nm_s=float(abs(changes).max()),actual_slew_peak_utilization=float((abs(changes)/slew).max()),actual_slew_min_margin_Nm_s=float((slew-abs(changes)).min()),
        joint_position_min_margin_rad=float(np.minimum(a['q']-joint_lo,joint_hi-a['q']).min()),joint_speed_max_rad_s=float(abs(a['qvel']).max()),
        joint_speed_min_margin_rad_s=float(limits.joint_speed_rad_s-abs(a['qvel']).max()),unexpected_native_samples=int(np.count_nonzero(a['n_unexpected'])),
        independent_human_power_identity_error_max_W=float(abs(a['power_identity_error']).max()),zero_dissipation_credits=bool(np.all(a['c_T']==0) and np.all(a['c_R']==0)))
    if kinematics:
        x,v,_=derive_tcp(a);physical.update(geometry_source='read-only FK/Jacobian of actual logged q/qvel, no dynamics/integration',
            tool_workspace_min_margin_m=float(np.minimum(x-np.asarray(limits.tool_low_m),np.asarray(limits.tool_high_m)-x).min()),
            tool_speed_peak_m_s=float(np.linalg.norm(v,axis=1).max()),tool_speed_margin_m_s=tool_speed_margin(np.linalg.norm(v,axis=1),limits.tool_speed_m_s))
    initial_balance=np.asarray(summary['initial_balances_J']);final=np.array([a['b_E'][-1],a['B_H'][-1]]);paid=sum(r['delta_J'] for r in transfers)
    works=np.array([np.sum((a['c_T']+a['c_R']-a['P_a'])*timing.timestep)-paid-a['spill_E_J'].sum(),-np.sum(a['p_H']*timing.timestep)+paid-a['spill_H_J'].sum()])
    ledger=dict(minimum_balances_J=[float(a['b_E'].min()),float(a['B_H'].min())],initial_balances_J=initial_balance.tolist(),final_balances_J=final.tolist(),
        ledger_closure_max_J=float(abs(a['ledger_error']).max()),independent_fixed_substep_work_jump_closure_J=(final-initial_balance-works).tolist(),
        signed_human_work_J=float(a['p_H'].sum()*timing.timestep),actual_actuator_work_J=float(a['P_a'].sum()*timing.timestep),paid_transfer_J=float(paid),
        paid_jump_max_sum_error_J=max((abs(r['sum_error_J']) for r in transfers),default=0.),transfer_count=len(transfers),
        transfer_in_contact_count=sum(bool(r['contact_active']) for r in transfers),transfer_nonordinary_Yield_count=sum(r['mode']!='Yield' for r in transfers))
    yields={}
    for mode in ('Yield','TerminalYield'):
        select=native_modes==mode;tickselect=modes==mode;phase=np.array([r.get('phase',np.nan) if r.get('phase') is not None else np.nan for r in ticks])[tickselect]
        phase=phase[np.isfinite(phase)];raw=a['p_H'][select]
        yields[mode]=dict(native_samples=int(select.sum()),max_positive_pH_W=float(max(0.,raw.max())) if len(raw) else None,
            positive_human_work_J=float(np.maximum(raw,0).sum()*timing.timestep),signed_human_work_J=float(raw.sum()*timing.timestep),
            recorded_phase_range_rad=float(np.ptp(phase)) if len(phase) else None,
            QP_allowed_ticks=sum(bool(r.get('qp_allowed')) for r in ticks if r['mode']==mode),
            fixed_policy_entry_events=[e for e in events if e['kind']=='strict_fixed_yield_entry' and e['mode']==mode],
            compliance_counterfactual=summary.get('yield_compliance',{}).get(mode),scope='actual native pointwise samples and same-entry counterfactual; not indefinite/arbitrary-direction certification')
    after=np.array([False]*len(ticks)) if guard is None else tt>=guard['time']-1e-9
    checks=dict(runner_passed=summary.get('passed') is True,complete_uninterrupted_run=summary.get('complete_continuous_pass') is True,
        initial_and_config_unchanged=initial_identity['physical_controller_previous_signature_equal'] and initial_identity['all_initial_npz_arrays_equal'] and initial_identity['config_parameters_equal'],
        actual_native_fast_alignment=len(t)==timing.control_interval*len(ticks) and bool(np.all(abs(t[::timing.control_interval]-tt)<=1e-9)),
        both_zero_floors_observed=min(ledger['minimum_balances_J'])>=0.,ledger_closure=ledger['ledger_closure_max_J']<=1e-10,
        E_raw_guard_directly_from_Track=guard_detail is not None and guard_detail['directly_from_Track'],
        E_raw_guard_before_solver_fallback=guard_detail is not None and guard_detail['guard_before_any_solver_failure_fallback'],
        weak_no_meaningful_correction=weak.get('observed_peak_correction_Nm',np.inf)<=epsilon,
        medium_corrected_but_Track=medium.get('observed_corrected_steps',0)>0 and medium.get('observed_modes')==['Track'],
        strong_corrected_then_H_guard=human_guard is not None and strong_pre>0,
        paid_recovery_and_Track_rejoin=paid>0 and any(e['kind']=='verified_recover_handoff_track' for e in events),
        no_transfer_in_contact=ledger['transfer_in_contact_count']==0,no_transfer_outside_ordinary_Yield=ledger['transfer_nonordinary_Yield_count']==0,
        no_post_latch_transfer=guard is not None and all(r['time_s']<guard['time']-1e-9 for r in transfers),
        no_post_latch_restart=guard is not None and not np.any(np.isin(modes[after],['Track','Recover'])),
        permanent_terminal_latch=guard is not None and all(r['terminal_latched'] for r,m in zip(ticks,after) if m),
        same_fixed_policy=all(e['policy_id']=='fixed-compliant-yield-v1' for y in yields.values() for e in y['fixed_policy_entry_events']),
        both_Yield_positive_power_within_existing_tolerance=all(y['max_positive_pH_W'] is not None and y['max_positive_pH_W']<=1e-7 for y in yields.values()),
        both_Yield_compliance_counterfactuals=all(y['compliance_counterfactual'] and y['compliance_counterfactual'].get('actual_strict_yield_coverage_verified') and y['compliance_counterfactual']['actual_minus_without_secondary_peak_m']>=.001 for y in yields.values()),
        no_in_run_account_assignments=summary.get('no_in_run_assignments') is True,zero_unverified_credits=physical['zero_dissipation_credits'],
        E_raw_guard_crossed=guard_detail is not None and guard_detail['E_balance_minus_raw_threshold_J']<=0.,
        E_guard_packet_matches_latest_row=guard_detail is not None and guard_detail['latest_received_packet'] is not None and guard_detail['latest_received_packet']['order']==guard_detail['tick']['reserve_order'],
        observed_native_physical_margins=physical['force_upper_margin_N']>=-limits.geometry_tolerance and physical['Track_force_lower_margin_N']>=-limits.geometry_tolerance and physical['joint_position_min_margin_rad']>=-limits.geometry_tolerance and physical['joint_speed_min_margin_rad_s']>=-limits.geometry_tolerance and physical['actual_torque_min_margin_Nm']>=-limits.torque_tolerance_Nm and physical['actual_slew_min_margin_Nm_s']>=-limits.torque_tolerance_Nm/timing.control_period and physical['unexpected_native_samples']==0,
        read_only_native_geometry_recomputed=kinematics,
        observed_native_tool_margins=kinematics and physical['tool_workspace_min_margin_m']>=-limits.geometry_tolerance and physical['tool_speed_margin_m_s']>=-limits.geometry_tolerance,
        source_prefix_and_joint_successor_gate_recorded=summary.get('prefix_verified') is True,
        E_guard_same_time_banks_match=guard_detail is not None and guard_detail['recorded_balance_max_error_J']<=1e-10,
        E_guard_raw_reserve_and_margin_match=guard_detail is not None and max(abs(np.asarray(guard_detail['raw_threshold_minus_R_eta_J'])))<=1e-12,
        frozen_main_runner_AST_unchanged=initial_identity['runner_source_AST_equal'])
    checks={key:bool(value) for key,value in checks.items()}
    artifacts={p.name:dict(path=str(p.resolve()),bytes=p.stat().st_size,sha256=sha(p)) for p in [run/x for x in ['config.json','initial.npz','physical_log.npz','summary.json','ticks.json','events.json','transfers.json']]}
    return dict(schema='stage6-saved-evidence-v1',scope='Read-only finite native-sample evidence; no new simulation, original-plant replay or formal intersample/robust/realtime certificate.',
        accepted_path=str(accepted.resolve()),run_path=str(run.resolve()),checks=checks,passed_all_stage6_demo_gates=all(checks.values()),
        first_failed_check=next((k for k,v in checks.items() if not v),None),runner_first_failure=summary.get('first_failure'),
        initial_and_configuration=initial_identity,comparison=comparison,E_raw_guard=guard_detail,
        episodes=episodes,strong_pre_H_guard_corrected_steps=strong_pre,ledger=ledger,physical=physical,Yield=yields,
        numerical_QP=qp,actual_solver_failure_fallback_events=solver_fallbacks,
        actual_rejected_proposals=[r for r in attempts if r.get('reason')=='proposal_rejected_stored_fallback'],
        performance=dict(runner_wall_seconds=summary.get('wall_seconds'),committed_block_planning_s=sum(b.get('planning_s',0.) for b in blocks),
            committed_tail_planning_s=sum(b.get('tail_s',0.) for b in blocks),block_count=len(blocks),timing_scope='offline measured durations; no external deadline'),
        artifacts=artifacts,known_input_scope='Declared deterministic spring-damper program and original frozen config; later reactive force may change with changed robot state. Force-array differences are exposed, not mislabeled as retuning.')


def main(argv=None):
    p=argparse.ArgumentParser(description=__doc__);p.add_argument('--accepted',type=Path,default=Path('results/stage4b-continuous-attempt6-20261118'));p.add_argument('--run',type=Path,required=True);p.add_argument('--out',type=Path,required=True);p.add_argument('--skip-kinematics',action='store_true');a=p.parse_args(argv)
    if a.out.exists():raise FileExistsError('choose a new audit output path')
    result=audit(a.accepted,a.run,kinematics=not a.skip_kinematics);a.out.parent.mkdir(parents=True,exist_ok=True);a.out.write_text(json.dumps(result,indent=2,allow_nan=False)+'\n')
    print(json.dumps(dict(passed_all_stage6_demo_gates=result['passed_all_stage6_demo_gates'],first_failed_check=result['first_failed_check'],checks=len(result['checks']),numerical_recoveries=result['numerical_QP']['numerical_recovery_count'],out=str(a.out))))
    return 0

if __name__=='__main__':raise SystemExit(main())
