"""Read-only evidence for the exact 200mm circle, with distinct scope statuses.

Nominal geometry with a large uncapped measurement ledger, a finite original-
budget terminal trajectory, and the desired multi-interaction sequence are
three different claims. Missing ordinary Yield/recovery is never accepted as
coverage merely because the observed TerminalYield is valid. No dynamics,
candidate replay, account settlement or source mutation is performed here.
"""
import argparse
import hashlib
import json
from pathlib import Path

import numpy as np

from .stage6_evidence import audit as native_audit,read
from .stage7_evidence import conformance
from .stage8_evidence import whole_tool_margin


CONTROL_SOURCES=('continuous_demo.py','stage8_circle.py','recover_reference.py',
    'demo_recovery.py','demo_runtime.py','dual_supervisor.py','recovery_supervisor.py',
    'dual_fast_step.py','dual_candidate_qp.py','human_activity.py','demo_qp.py',
    'common_brake.py','verified_brake_candidates.py','recovery_certificate.py',
    'demo_supervision.py','paid_recovery.py','compliant_yield.py','dual_ledger.py')


def sha(path):
    return hashlib.sha256(Path(path).read_bytes()).hexdigest()


def scope_statuses(nominal,finite,desired):
    """Never turn a passing finite prefix into full-sequence acceptance."""
    groups=dict(nominal_geometry_pass=nominal,
        finite_continuous_physical_ledger_terminal_pass=finite,
        desired_full_sequence_pass=desired)
    return {name:dict(passed=bool(checks) and all(checks.values()),
        failed_checks=[k for k,v in checks.items() if not v],
        checks={k:bool(v) for k,v in checks.items()}) for name,checks in groups.items()}


def observed_yield_checks(item,*,minimum_horizon_s=2.5):
    """Nonvacuous actual samples and same-entry compliance are mandatory."""
    c=item.get('compliance_counterfactual') or {}
    horizon=c.get('horizon_s',0.)
    return dict(actual_native_samples=item.get('native_samples',0)>0,
        actual_pointwise_power=item.get('max_positive_pH_W') is not None and
            item['max_positive_pH_W']<=1e-7,
        positive_part_work_reported=item.get('positive_human_work_J') is not None,
        actual_QP_suspended=item.get('QP_allowed_ticks',-1)==0,
        fixed_policy_entry_observed=bool(item.get('fixed_policy_entry_events')),
        same_entry_actual_coverage=c.get('actual_strict_yield_coverage_verified') is True,
        finite_horizon_complete=horizon>=minimum_horizon_s-1e-9,
        extra_displacement_at_least_1mm=c.get('actual_minus_without_secondary_peak_m',0.)>=.001)


def brake_history_checks(records,durations):
    allowed=tuple(float(v) for v in durations);failures=[];selections=[]
    for i,r in enumerate(records):
        trials=r.get('trials',[]);selected=r.get('selected_duration_s')
        sequence=tuple(float(t['brake_duration_s']) for t in trials)
        if sequence!=allowed[:len(sequence)]:failures.append(dict(index=i,reason='candidate_order_or_duration_changed'))
        accepted=[j for j,t in enumerate(trials) if t.get('accepted')]
        if selected is None:
            if accepted:failures.append(dict(index=i,reason='failed_search_contains_accepted_trial'))
        elif not trials or accepted!=[len(trials)-1] or float(selected)!=sequence[-1]:
            failures.append(dict(index=i,reason='selected_candidate_not_first_fully_accepted'))
        else:selections.append(float(selected))
    return dict(passed=bool(records) and bool(selections) and not failures,
        records=len(records),accepted_searches=len(selections),
        exhausted_searches=sum(r.get('selected_duration_s') is None for r in records),
        selected_durations_s=sorted(set(selections)),failures=failures,
        scope='recorded entire original-plant prefix+Brake+fixed-piY gates; no new replay or proof for untested durations')


def source_checks(run,invocation):
    directory=Path(invocation.get('executed_sources',run.with_name(run.name+'_sources')))
    expected=invocation.get('source_sha256',{})
    copied=[]
    for name,digest in expected.items():
        p=directory/name
        copied.append(dict(name=name,exists=p.is_file(),matches=p.is_file() and sha(p)==digest))
    control=[]
    for name in CONTROL_SOURCES:
        p=directory/name;live=Path(__file__).parent/name
        control.append(dict(name=name,recorded=name in expected,
            copy_matches=name in expected and p.is_file() and sha(p)==expected[name],
            live_matches_frozen=name in expected and live.is_file() and sha(live)==expected[name]))
    runner=run/'runner_source.py';frozen=directory/'continuous_demo.py'
    return dict(all_declared_copies_present_and_match=bool(copied) and all(r['matches'] for r in copied),
        all_control_sources_recorded_and_match=all(r['recorded'] and r['copy_matches'] for r in control),
        live_control_sources_match_executed_copies=all(r['live_matches_frozen'] for r in control),
        runner_matches_executed_source=runner.is_file() and frozen.is_file() and sha(runner)==sha(frozen),
        frozen_directory=str(directory),declared_source_count=len(copied),controls=control,
        interpretation='copied execution source provenance; current reader source is separately hashed and need not predate execution')


def event_positions(events,ticks,arrays):
    import mujoco
    from .scene import load_model,ArmIndex
    model=load_model();data=mujoco.MjData(model);arm=ArmIndex.from_model(model)
    site=model.site('tcp').id;t=arrays['t'];tt=np.asarray([r['t_s'] for r in ticks])
    kinds={'human_guard_brake','controller_guard_terminal_latch','strict_fixed_yield_entry',
        'verified_recover_started','verified_recover_handoff_track','candidate_failure'}
    rows=[]
    for e in events:
        if e.get('kind') not in kinds:continue
        i=int(np.argmin(abs(t-e['time'])));j=int(np.argmin(abs(tt-e['time'])))
        data.qpos[arm.qpos_adr]=arrays['q'][i];mujoco.mj_kinematics(model,data)
        rows.append(dict(kind=e['kind'],event_time_s=e['time'],mode=e['mode'],
            event_reason=e.get('reason'),native_sample_time_s=float(t[i]),
            sampling_offset_s=float(t[i]-e['time']),tcp_world_m=data.site_xpos[site].tolist(),
            actual_reference_phase_rad=ticks[j].get('phase'),
            actual_balances_J=e.get('actual_balances_J',ticks[j].get('actual_balances_J'))))
    return rows


def audit(run,nominal,*,accepted=Path('results/stage6_solver_20261118/continuous_default_repaired')):
    run,nominal,accepted=Path(run),Path(nominal),Path(accepted)
    summary=read(run/'summary.json')
    if summary is None:raise ValueError('completed/failed physical summary is required; running checkpoint is not acceptance')
    native=native_audit(accepted,run,kinematics=True)
    cfg=read(run/'config.json');parameters=cfg['config']
    ticks=read(run/'ticks.json',[]);events=read(run/'events.json',[])
    transfers=read(run/'transfers.json',[])
    invocation=read(run.with_name(run.name+'_invocation.json'),{})
    nominal_summary=read(nominal/'summary.json')
    with np.load(run/'physical_log.npz') as z:a={k:z[k].copy() for k in z.files}
    with np.load(run/'initial.npz') as z:
        initial_absolute=float(z['energy']);initial_human=float(z['B_H'])
    conformance7=conformance(ticks,events,parameters,a)
    sources=source_checks(run,invocation)
    histories=read(run/'brake_search.json',[])
    brakes=brake_history_checks(histories,parameters.get('brake_durations_s',(.08,)))
    footprint=whole_tool_margin(a['q'])
    physical=native['physical'];ledger=native['ledger'];base_checks=native['checks']
    before_weak=float(cfg['initial_time_s'])+float(parameters['weak_start_s'])
    tt=np.asarray([r['t_s'] for r in ticks]);modes=np.asarray([r['mode'] for r in ticks])
    pre=(tt<before_weak-1e-9)&(modes=='Track')
    phases=np.asarray([r.get('phase',np.nan) if r.get('phase') is not None else np.nan for r in ticks],float)
    valid_phase=pre&np.isfinite(phases)
    measured_phase_turns=float((phases[valid_phase][-1]-phases[valid_phase][0])/(2*np.pi)) if valid_phase.any() else 0.
    nominal_group={k:bool(v) for k,v in nominal_summary.get('checks',{}).items()}
    nominal_group.update(exact_100mm_command_radius=nominal_summary.get('commanded_radius_mm')==100.,
        exact_200mm_command_diameter=nominal_summary.get('commanded_diameter_mm')==200.,
        uncapped_measurement_account=nominal_summary.get('E_c_initial_J')==20. and nominal_summary.get('upper_spill_E_J')==0.,
        actual_30s_lap=abs(nominal_summary.get('duration_s',0.)-30.)<1e-8)
    allowed={'circle_scale','recovery_policy','brake_durations_s','maximum_s',
        'weak_start_s','medium_start_s','strong_start_s'}
    base_cfg=read(accepted/'config.json')['config']
    unexpected={k:[base_cfg.get(k),v] for k,v in parameters.items() if k not in allowed and base_cfg.get(k)!=v}
    terminal=observed_yield_checks(native['Yield']['TerminalYield'],minimum_horizon_s=parameters['yield_s'])
    ordinary=observed_yield_checks(native['Yield']['Yield'],minimum_horizon_s=parameters['yield_s'])
    initial_and_cap=(parameters['b_E0_J']==3. and parameters['B_H0_J']==.0042 and
        parameters['H_cap_J']==.006 and initial_absolute==4. and initial_human==.0042 and
        np.array_equal(np.asarray(summary['initial_balances_J']),[3.,.0042]) and
        float(a['E_c_start'][0])==4. and float(a['B_H_start'][0])==.0042 and
        a['E_c'].max()<=4.+1e-12 and a['B_H'].max()<=.006+1e-12)
    spillE=a['spill_E_J']>0;spillH=a['spill_H_J']>0
    caps_valid=(np.all(abs(a['E_c'][spillE]-4.)<=1e-12) and
                np.all(abs(a['B_H'][spillH]-.006)<=1e-12))
    finite=dict(nonempty_actual_native_trajectory=len(a['t'])>0,
        no_runner_physical_or_dispatch_failure=summary.get('first_failure') is None,
        actual_prefix_joint_gate_recorded=summary.get('prefix_verified') is True,
        actual_native_fast_alignment=base_checks['actual_native_fast_alignment'],
        original_initial_banks_and_caps=initial_and_cap,
        upper_spill_only_at_actual_cap=caps_valid,
        unchanged_nonreference_configuration=not unexpected,
        exact_100mm_radius_30s_period=cfg['circle']['radius_m']==.1 and cfg['circle']['period_s']==30.,
        unchanged_linear_reference_speed=abs(cfg['circle']['radius_m']*2*np.pi/cfg['circle']['period_s']-.02*2*np.pi/6.)<1e-15,
        actual_physical_channels_finite=summary.get('checks',{}).get('physical_channels_finite') is True,
        both_zero_floors=base_checks['both_zero_floors_observed'],
        ledger_closure=base_checks['ledger_closure'],
        independent_signed_work_closure=max(abs(np.asarray(ledger['independent_fixed_substep_work_jump_closure_J'])))<=1e-10,
        native_actuator_force_joint_constraints=base_checks['observed_native_physical_margins'],
        native_tool_workspace_speed=base_checks['observed_native_tool_margins'],
        native_whole_tool_footprint=footprint['minimum_margin_m']>=0.,
        zero_unverified_credits=base_checks['zero_unverified_credits'],
        same_time_E_packet_guard=base_checks['E_guard_same_time_banks_match'] and base_checks['E_guard_packet_matches_latest_row'] and base_checks['E_guard_raw_reserve_and_margin_match'],
        genuine_settled_E_guard_crossing=base_checks['E_raw_guard_crossed'],
        final_permanent_TerminalYield=summary.get('final_mode')=='TerminalYield' and summary.get('terminal_latched') is True and base_checks['permanent_terminal_latch'],
        no_post_latch_refill_or_restart=base_checks['no_post_latch_transfer'] and base_checks['no_post_latch_restart'],
        transfer_contact_mode_and_jump_checks=base_checks['no_transfer_in_contact'] and
            base_checks['no_transfer_outside_ordinary_Yield'] and ledger['paid_jump_max_sum_error_J']<=1e-12,
        same_fixed_Yield_policy=base_checks['same_fixed_policy'],
        observed_terminal_Yield=all(terminal.values()),
        source_copies_and_controller_hashes=sources['all_declared_copies_present_and_match'] and sources['all_control_sources_recorded_and_match'] and sources['runner_matches_executed_source'],
        bounded_first_verified_brake_choice=brakes['passed'],
        observed_Stage7_guard_shaping_activity_semantics=not conformance7['violations'] and
            all(v for k,v in conformance7['checks'].items() if k not in
                ('Recover_to_Track_retains_filter','active_zero_power_rows_retained')))
    desired={k:bool(v) for k,v in base_checks.items() if k not in
        ('initial_and_config_unchanged','frozen_main_runner_AST_unchanged','runner_passed','complete_uninterrupted_run')}
    desired.update(one_complete_nominal_turn_before_weak=summary.get('pre_contact_measured_turns',0.)>=.98,
        actual_weak_medium_strong_all_observed=all(k in summary.get('episodes',{}) for k in ('weak','medium','strong')),
        ordinary_Yield_covered=all(ordinary.values()),
        Recover_to_Track_filter_covered=conformance7['checks']['Recover_to_Track_retains_filter'],
        finite_physical_and_terminal_gates=all(finite.values()))
    statuses=scope_statuses(nominal_group,finite,desired)
    guard=native.get('E_raw_guard');guard_time=None if guard is None else guard['event']['time']
    faults=[e for e in events if e.get('kind')=='candidate_failure']
    first_fault=faults[0] if faults else None
    blockers=[]
    if first_fault is not None and (guard_time is None or first_fault['time']<guard_time):
        blockers.append('actual '+first_fault['reason']+' dispatched verified Brake before the later E guard')
    if guard_time is not None and guard_time<before_weak:
        blockers.append('E guard precedes first scheduled weak push')
    return dict(schema='stage8-200mm-evidence-v1',statuses=statuses,
        nominal_geometry_source=str(nominal),run_source=str(run),
        ordinary_Yield=dict(observed=bool(native['Yield']['Yield']['native_samples']),checks=ordinary,
            status='covered' if all(ordinary.values()) else 'uncovered_or_failed'),
        TerminalYield=dict(observed=bool(native['Yield']['TerminalYield']['native_samples']),checks=terminal),
        desired_sequence_blockers=blockers,
        first_actual_candidate_failure=first_fault,
        first_unapplied_proposal_failure=next(iter(native['actual_rejected_proposals']),None),
        fresh_E_guard_directly_from_Track=base_checks['E_raw_guard_directly_from_Track'],
        E_guard_before_solver_failure=base_checks['E_raw_guard_before_solver_fallback'],
        planned_first_push_time_s=before_weak,actual_E_guard_time_s=guard_time,
        actual_pre_push_reference_turns=measured_phase_turns,
        actual_pre_push_measured_XY_turns=summary.get('pre_contact_measured_turns'),
        actual_summary_demo_checks_preserved=summary.get('demo_checks',{}),
        legacy_full_demo_checks_preserved=base_checks,
        legacy_equality_scope='Stage6 exact initial/config/source equality is reported but is not applicable to explicitly authorized reference/Brake-family changes; all desired interaction coverage checks remain visible.',
        comparison_context='All native physical channels differ from the smaller accepted Stage6 circle starting at the newly controlled enlarged initialization. This is an authorized geometry/reference change, not a new solver-repair parity claim.',
        unexpected_config_changes=unexpected,source_provenance=sources,brake_family=brakes,
        brake_candidate_records=histories,
        footprint=footprint,event_positions=event_positions(events,ticks,a),
        native=native,stage7_conformance=conformance7,nominal_geometry_summary=nominal_summary,
        reader_sha256=sha(__file__),scope='Three distinct finite simulation evidence scopes; no dynamics rerun, uniform/intersample/async/realtime/hardware theorem. Ordinary Yield/recovery absence remains uncovered.')


def main(argv=None):
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('--run',type=Path,required=True)
    p.add_argument('--nominal',type=Path,default=Path('results/stage8_200mm_20261118/lap_r100_center_original'))
    p.add_argument('--out',type=Path,required=True);a=p.parse_args(argv)
    if a.out.exists():raise FileExistsError(a.out)
    result=audit(a.run,a.nominal)
    a.out.parent.mkdir(parents=True,exist_ok=True)
    # Native booleans may originate from NumPy predicates; normalize recursive
    # scalar values without altering any evidence arrays or numeric precision.
    a.out.write_text(json.dumps(result,indent=2,allow_nan=False,
        default=lambda v:v.item() if isinstance(v,np.generic) else v.tolist() if isinstance(v,np.ndarray) else str(v))+'\n')
    print(json.dumps({k:dict(passed=v['passed'],failed_checks=v['failed_checks']) for k,v in result['statuses'].items()}))


if __name__=='__main__':main()
