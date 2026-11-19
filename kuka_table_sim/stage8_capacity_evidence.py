"""Read-only audit of the separately authorized C8 upper-capacity experiment.

Initial bE=3 J / Ec=4 J and BH=4.2mJ remain fixed. Only the controller upper
capacity is 8 J (absolute cap9 J). Original C3 evidence is neither overwritten
nor reclassified. Desired interaction/recovery/E-first coverage is mandatory
for the new full-sequence status; a valid finite terminal prefix is distinct.
"""
import argparse
from dataclasses import asdict
import hashlib
import json
from pathlib import Path

import numpy as np

from .stage6_evidence import read
from .stage8_200mm_evidence import audit as geometry_audit,scope_statuses
from .stage8_capacity_sizing import analyse_arrays,profile_summary


def admission_checks(record,parameters,initial):
    """Bind the actual initial snapshot to capacity, never to a new deposit."""
    from .dual_fast_step import FastSnapshot,snapshot_signature
    snapshot=FastSnapshot(initial['plant'],float(initial['energy']),float(initial['B_H']),
        1.,9.,.006,initial['previous'])
    return dict(initial_config_bE3_BH4p2mJ=parameters.get('b_E0_J')==3. and parameters.get('B_H0_J')==.0042,
        only_upper_capacity8=parameters.get('b_E_cap_J')==8.,
        unchanged_human_cap=parameters.get('H_cap_J')==.006,
        actual_initial_snapshot_Ec4_BH4p2mJ=float(initial['energy'])==4. and float(initial['B_H'])==.0042,
        recorded_actual_initial_energy=record.get('initial_b_E_J')==3. and record.get('E_c_J')==4. and record.get('initial_B_H_J')==.0042,
        recorded_actual_cap_and_floor=record.get('available_controller_capacity_J')==8. and record.get('E_cap_J')==9. and record.get('E_min_J')==1. and record.get('H_cap_J')==.006,
        admission_explicitly_not_capacity_deposit=record.get('initial_energy_not_capacity') is True,
        admission_signature_matches_actual_snapshot=record.get('initial_snapshot_sha256')==snapshot_signature(snapshot))


def brake_configuration_sha(parameters,duration):
    """Recompute the recorded identity payload without constructing a plant."""
    from .common_brake import BrakeConfig
    from .compliant_yield import FixedYieldConfig
    from .scene import TimingConfig
    config=BrakeConfig(brake_duration_s=float(duration),
        yield_duration_s=parameters['yield_s'],strategy=parameters.get('brake_strategy','joint_quintic'))
    timing=TimingConfig()
    payload=dict(brake=asdict(config),fixed_yield=asdict(FixedYieldConfig()),
        prefix_limits=asdict(config.limits),native_step_s=timing.timestep,
        fast_step_s=timing.control_period,control_interval=timing.control_interval,
        prefix_truth=True,terminal_truth=True,prefix_model_scale=1.,terminal_model_scale=1.)
    return hashlib.sha256(json.dumps(payload,sort_keys=True,separators=(',',':'),allow_nan=False).encode()).hexdigest()


def strategy_provenance(parameters,records):
    """The named damping strategy is an explicit exception, never arbitrary."""
    strategy=parameters.get('brake_strategy','joint_quintic')
    allowed=strategy in ('joint_quintic','yield_damping')
    damping=strategy=='yield_damping';violations=[];accepted=0
    for i,record in enumerate(records):
        actual=record.get('brake_strategy','joint_quintic' if not damping else None)
        if actual!=strategy:violations.append(dict(index=i,reason='strategy_record_mismatch'))
        for j,trial in enumerate(record.get('trials',[])):
            if trial.get('brake_strategy','joint_quintic' if not damping else None)!=strategy:
                violations.append(dict(index=i,trial=j,reason='candidate_strategy_mismatch'))
        duration=record.get('selected_duration_s')
        if duration is not None:
            accepted+=1
            if damping or record.get('configuration_sha256') is not None:
                expected=brake_configuration_sha(parameters,duration)
                if record.get('configuration_sha256')!=expected:
                    violations.append(dict(index=i,reason='configuration_hash_does_not_bind_strategy_limits_and_fixed_Yield'))
    return dict(passed=allowed and bool(records) and accepted>0 and not violations,
        selected_strategy=strategy,explicit_optional_strategy_exception=damping,
        declared_duration_family_s=parameters.get('brake_durations_s'),
        unchanged_five_duration_family=tuple(parameters.get('brake_durations_s',()))==(.08,.12,.16,.24,.32),
        accepted_records=accepted,violations=violations,
        law='exact existing requested_yield_torque = bias -20 M v during Brake, then same fixed piY' if damping else 'preserved joint-quintic inverse-dynamics Brake',
        scope='Damping requires explicit per-candidate strategy and independently recomputed RouteIdentity configuration hash. Historical joint-quintic records remain identified as legacy, not rewritten.')


def audit_prefix_accounts(run):
    """Audit only the coherently saved executed prefix during a live run.

No terminal/interaction coverage or future command acceptance follows from
this result. An active writer can temporarily produce a mismatched snapshot;
that condition rejects the read rather than inventing missing rows.
"""
    from .scene import TimingConfig
    from .stage8_200mm_evidence import source_checks
    run=Path(run);cfg=read(run/'config.json')['config'];ticks=read(run/'ticks.json',[])
    events=read(run/'events.json',[]);transfers=read(run/'transfers.json',[])
    admission=read(run/'admission_energy.json',{})
    with np.load(run/'initial.npz') as z:initial={k:z[k].copy() for k in ('plant','energy','B_H','previous')}
    with np.load(run/'physical_log.npz') as z:a={k:z[k].copy() for k in z.files}
    dt=TimingConfig().timestep;interval=TimingConfig().control_interval
    tt=np.array([r['t_s'] for r in ticks]);aligned=len(a['t'])==interval*len(tt)
    if not aligned or np.any(abs(a['t'][::interval]-tt)>1e-9):
        raise ValueError('active writer snapshot is not aligned; retry after next completed checkpoint')
    paid=[p for p in transfers if p['time_s']<=float(a['t_end'][-1])+1e-9]
    reconstructed=analyse_arrays(a,available_capacity_J=8.,transfers=paid,native_step_s=dt)
    native=reconstructed['nodes']['native_index']>=0
    order=reconstructed['nodes']['native_index'][native]
    errorE=float(abs(reconstructed['E']['balance'][1:][native]-(a['E_c'][order]-1.)).max(initial=0.))
    errorH=float(abs(reconstructed['H']['balance'][1:][native]-a['B_H'][order]).max(initial=0.))
    rows=np.array([r['actual_balances_J'] for r in ticks]);raw=np.array([r['raw_theta_J'] for r in ticks])
    logged_start=np.c_[a['E_c_start'][::interval]-1.,a['B_H_start'][::interval]]
    expected=np.where(rows[:,0]<=raw[:,0],'controller',np.where(rows[:,1]<=raw[:,1],'human','none'))
    observed=np.array(['none' if r.get('guard') is None else r['guard'] for r in ticks])
    modes=np.repeat(np.array([r['mode'] for r in ticks]),interval)
    yield_mask=np.isin(modes,['Yield','TerminalYield']);ph=a['p_H'][yield_mask]
    human_ticks=[r for r in ticks if r.get('guard')=='human']
    faults=[e for e in events if e.get('kind')=='candidate_failure' and e['time']<=a['t_end'][-1]+1e-9]
    invocation=read(run.with_name(run.name+'_invocation.json'),{})
    sources=source_checks(run,invocation)
    checks=dict(actual_admission_without_initial_deposit=all(admission_checks(admission,cfg,initial).values()),
        actual_native_fast_rows_aligned=aligned,
        both_actual_zero_floors=bool(a['b_E'].min()>=0 and a['B_H'].min()>=0),
        physical_channels_finite=all(np.isfinite(a[k]).all() for k in ('P_a','p_H','tau_a','b_E','B_H')),
        recorded_signed_work_closure=float(abs(a['ledger_error']).max())<=1e-10,
        independent_all_native_bank_reconstruction=errorE<=1e-10 and errorH<=1e-10,
        paid_jumps_conserved=reconstructed['transfer_jump_conservation'],
        no_paid_transfer_in_contact_or_other_mode=all(not p['contact_active'] and p['mode']=='Yield' for p in paid),
        actual_same_time_guard_balances=float(abs(rows-logged_start).max())<=1e-10,
        raw_E_first_guard_classification=np.array_equal(expected,observed),
        no_unverified_dissipation_credit=not np.any(a['c_T']) and not np.any(a['c_R']),
        physical_normal_force_cap=float(a['task_force'][:,2].max())<=15.+1e-7,
        unchanged_human_power_identity=float(abs(a['power_identity_error']).max())<=1e-10,
        observed_Yield_pointwise_power=not len(ph) or float(ph.max())<=1e-7,
        execution_source_copies_match=sources['all_declared_copies_present_and_match'] and
            sources['all_control_sources_recorded_and_match'] and sources['runner_matches_executed_source'])
    return dict(schema='stage8-C8-readonly-executed-prefix-v1',
        passed_observed_account_checks=all(checks.values()),checks={k:bool(v) for k,v in checks.items()},
        actual_saved_interval_s=[float(a['t'][0]),float(a['t_end'][-1])],
        actual_saved_native_rows=len(a['t']),actual_saved_fast_ticks=len(ticks),
        actual_minimum_balances_J=[float(a['b_E'].min()),float(a['B_H'].min())],
        actual_final_balances_J=[float(a['b_E'][-1]),float(a['B_H'][-1])],
        actual_E_c_max_J=float(a['E_c'].max()),actual_upper_spill_J=float(a['spill_E_J'].sum()),
        actual_signed_human_work_J=float(a['p_H'].sum()*dt),
        observed_Yield_max_positive_power_W=None if not len(ph) else float(max(0.,ph.max())),
        observed_Yield_positive_part_work_J=float(np.maximum(ph,0).sum()*dt),
        first_actual_candidate_failure=None if not faults else faults[0],
        first_actual_human_raw_guard_tick=None if not human_ticks else human_ticks[0],
        actual_human_guard_Brake_events=[e for e in events if e.get('kind')=='human_guard_brake'],
        paid_transfer_J=sum(p['delta_J'] for p in paid),
        independent_E_reconstruction_max_error_J=errorE,independent_H_reconstruction_max_error_J=errorH,
        source_provenance=sources,
        scope='Executed saved prefix only. Candidate failure is a rejected proposal with actual verified fallback, not a raw H guard. No future, complete sequence, terminal, coast-subtracted compliance or new dynamics claim.')


def audit(run,nominal,*,accepted=Path('results/stage6_solver_20261118/continuous_default_repaired'),
          original=Path('results/stage8_200mm_20261118/continuous_r100_original_budget')):
    run,nominal=Path(run),Path(nominal)
    base=geometry_audit(run,nominal,accepted=accepted)
    summary=read(run/'summary.json');cfg=read(run/'config.json');parameters=cfg['config']
    admission=read(run/'admission_energy.json',{})
    with np.load(run/'initial.npz') as z:initial={k:z[k].copy() for k in ('plant','energy','B_H','previous')}
    with np.load(run/'physical_log.npz') as z:a={k:z[k].copy() for k in z.files}
    events=read(run/'events.json',[]);transfers=read(run/'transfers.json',[])
    actual_admission=admission_checks(admission,parameters,initial)
    original_cfg=read(Path(original)/'config.json')
    scenario_changes={k:[original_cfg['config'].get(k),v] for k,v in parameters.items()
        if original_cfg['config'].get(k)!=v}
    unexpected_scenario_changes={k:v for k,v in scenario_changes.items() if k not in
        ('b_E_cap_J','maximum_s','brake_strategy')}
    with np.load(Path(original)/'initial.npz') as z:
        same_original_plant=np.array_equal(z['plant'],initial['plant'])
        same_original_previous=np.array_equal(z['previous'],initial['previous'])
        old_controller=z['controller_blob'].tobytes()
    with np.load(run/'initial.npz') as z:new_controller=z['controller_blob'].tobytes()
    from .demo_runtime import controller_state_hash
    same_original_controller=controller_state_hash(old_controller)==controller_state_hash(new_controller)
    same_original_reference=cfg['circle']==original_cfg['circle'] and cfg['reference_origin_m']==original_cfg['reference_origin_m']
    from .scene import TimingConfig
    reconstructed=analyse_arrays(a,available_capacity_J=8.,transfers=transfers,
        native_step_s=TimingConfig().timestep)
    mask=reconstructed['nodes']['native_index']>=0
    order=reconstructed['nodes']['native_index'][mask]
    E=reconstructed['E']['balance'][1:][mask];H=reconstructed['H']['balance'][1:][mask]
    actualE=a['E_c'][order]-1.;actualH=a['B_H'][order]
    errorE=float(abs(E-actualE).max(initial=0.));errorH=float(abs(H-actualH).max(initial=0.))
    spillE=a['spill_E_J']>0;spillH=a['spill_H_J']>0
    cap_check=bool(np.all(abs(a['E_c'][spillE]-9.)<=1e-12) and
        np.all(abs(a['B_H'][spillH]-.006)<=1e-12) and a['E_c'].max()<=9.+1e-12 and
        a['B_H'].max()<=.006+1e-12)
    changed={k:v for k,v in base['unexpected_config_changes'].items() if k not in ('b_E_cap_J','brake_strategy')}
    original_finite=base['statuses']['finite_continuous_physical_ledger_terminal_pass']['checks']
    finite=dict(original_finite)
    old_cap_gates={k:finite.pop(k) for k in
        ('original_initial_banks_and_caps','upper_spill_only_at_actual_cap','unchanged_nonreference_configuration')}
    strategy=strategy_provenance(parameters,base['brake_candidate_records'])
    original_sources=Path(original).with_name(Path(original).name+'_sources')
    new_sources=Path(base['source_provenance']['frozen_directory'])
    fixed_source_parity={name:(new_sources/name).is_file() and (original_sources/name).is_file() and
        (new_sources/name).read_bytes()==(original_sources/name).read_bytes()
        for name in ('compliant_yield.py','dual_fast_step.py','dual_ledger.py')}
    finite.update(capacity8_admitted_without_new_initial_energy=all(actual_admission.values()),
        upper_spill_only_at_actual_C8_cap=cap_check,
        only_explicit_capacity_and_named_strategy_exceptions=not changed,
        no_other_C3_scenario_retuning=not unexpected_scenario_changes and same_original_reference,
        explicit_Brake_strategy_provenance=strategy['passed'],
        unchanged_five_Brake_durations=strategy['unchanged_five_duration_family'],
        unchanged_fixed_Yield_gains_hard_limits_and_ledger_code=all(fixed_source_parity.values()),
        unchanged_actual_controlled_initial_state=same_original_plant and same_original_previous and same_original_controller,
        native_initial_energy_unchanged=float(a['E_c_start'][0])==4. and float(a['B_H_start'][0])==.0042,
        all_native_banks_match_frozen_chronological_formula=errorE<=1e-10 and errorH<=1e-10,
        reconstructed_both_actual_zero_floors=reconstructed['controller_floor_pass'] and reconstructed['human_floor_pass'],
        all_paid_jumps_conserved=reconstructed['transfer_jump_conservation'])
    desired=dict(base['statuses']['desired_full_sequence_pass']['checks'])
    guard=base['actual_E_guard_time_s']
    prior_faults=[e for e in events if e.get('kind')=='candidate_failure' and
        (guard is None or e['time']<=guard+1e-9)]
    desired.update(finite_physical_and_terminal_gates=all(finite.values()),
        capacity_and_named_strategy_actual_admission=all(actual_admission.values()) and not changed and strategy['passed'],
        no_actual_candidate_fallback_before_E_guard=guard is not None and not prior_faults,
        strong_episode_QP_then_raw_H_guard=summary.get('demo_checks',{}).get('strong_QP_then_raw_H_guard') is True,
        medium_visible_at_least_100_corrected_ticks=summary.get('episodes',{}).get('medium',{}).get('correction_steps',0)>=100)
    statuses=scope_statuses(base['statuses']['nominal_geometry_pass']['checks'],finite,desired)
    return dict(schema='stage8-C8-separate-experiment-evidence-v1',statuses=statuses,
        authorized_change='upper controller available capacity3->8J (absolute cap4->9J); initial available3J/Ec4J and human4.2mJ unchanged; optional explicitly named fixed yield_damping Brake is separately authorized',
        actual_admission=admission,actual_admission_checks=actual_admission,
        comparison_to_original_C3=dict(source=str(original),config_changes=scenario_changes,
            allowed_changes=['b_E_cap_J','maximum_s (observation horizon only)',
                'brake_strategy=yield_damping (explicit fixed-strategy exception; no gains/limits changed)'],
            unexpected_changes=unexpected_scenario_changes,
            same_initial_native_state=same_original_plant,same_initial_actual_torque=same_original_previous,
            same_initial_controller_memory=same_original_controller,same_circle_and_reference=same_original_reference,
            scope='Read-only old source comparison; no prior C3 dynamics or diagnostic rerun.'),
        chronological_accounting=dict(formula='b(C)=min(3+x,C-(max_prefix(x)-x)), x0=0; actual work/credits and separate conserved paid jumps',
            actual_controller_error_max_J=errorE,actual_human_error_max_J=errorH,
            native_samples=len(a['t']),paid_jump_nodes=int(sum(reconstructed['nodes']['kind']=='paid_transfer')),
            ledger_quadrature_s=TimingConfig().timestep,
            reconstruction=profile_summary(reconstructed),
            interpretation='All native account endpoints are reconstructed from actual channels; upper capacity creates no initial energy or unlogged transfer.'),
        changed_noncapacity_fields=changed,first_actual_candidate_failure=base['first_actual_candidate_failure'],
        fresh_E_guard_directly_from_Track=base['fresh_E_guard_directly_from_Track'],
        E_guard_before_solver_failure=base['E_guard_before_solver_failure'],
        actual_E_guard_time_s=guard,planned_first_push_time_s=base['planned_first_push_time_s'],
        actual_pre_push_reference_turns=base['actual_pre_push_reference_turns'],
        actual_pre_push_measured_XY_turns=base['actual_pre_push_measured_XY_turns'],
        ordinary_Yield=base['ordinary_Yield'],TerminalYield=base['TerminalYield'],
        source_provenance=base['source_provenance'],brake_family=base['brake_family'],
        Brake_strategy_provenance=strategy,
        fixed_Yield_limits_ledger_source_parity=fixed_source_parity,
        brake_candidate_records=base['brake_candidate_records'],event_positions=base['event_positions'],
        footprint=base['footprint'],native=base['native'],stage7_conformance=base['stage7_conformance'],
        legacy_C3_cap_gate_values_not_applicable=old_cap_gates,
        actual_summary_demo_checks_preserved=base['actual_summary_demo_checks_preserved'],
        original_C3_experiment_unchanged='results/stage8_200mm_20261118/continuous_r100_original_budget',
        reader_sha256=hashlib.sha256(Path(__file__).read_bytes()).hexdigest(),
        scope='New C8 experiment, finite native-sample evidence only. No dynamics rerun, lower-floor relaxation, realtime/uncertainty/hardware claim, or reclassification of prior C3 diagnostics.')


def main(argv=None):
    p=argparse.ArgumentParser(description=__doc__);p.add_argument('--run',type=Path,required=True)
    p.add_argument('--nominal',type=Path,default=Path('results/stage8_200mm_20261118/lap_r100_center_original'))
    p.add_argument('--out',type=Path,required=True);p.add_argument('--prefix',action='store_true');a=p.parse_args(argv)
    if a.out.exists():raise FileExistsError(a.out)
    report=audit_prefix_accounts(a.run) if a.prefix else audit(a.run,a.nominal);a.out.parent.mkdir(parents=True,exist_ok=True)
    a.out.write_text(json.dumps(report,indent=2,allow_nan=False,
        default=lambda v:v.item() if isinstance(v,np.generic) else v.tolist() if isinstance(v,np.ndarray) else str(v))+'\n')
    print(json.dumps({k:dict(passed=v['passed'],failed_checks=v['failed_checks']) for k,v in report['statuses'].items()})
        if not a.prefix else json.dumps({k:report[k] for k in ('passed_observed_account_checks','actual_saved_interval_s',
            'actual_saved_native_rows','actual_minimum_balances_J','actual_final_balances_J',
            'first_actual_candidate_failure','paid_transfer_J','independent_E_reconstruction_max_error_J',
            'independent_H_reconstruction_max_error_J')}))


if __name__=='__main__':main()
