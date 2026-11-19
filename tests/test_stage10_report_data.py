"""Evidence categories must not turn optimizer/fallback results into task passes."""
import json

import pytest

from kuka_table_sim.stage10_report_data import (Sources,axis_for_case,axis_summary,
    classify_applied,collect_models,collect_enhanced,failure_excerpt,frozen_sources,normalize_applied,numeric_sections)


def result(**kwargs):
    return dict(metrics=dict(native_rows=400,applied_QP_steps_over_01Nm=10),track_completed=False,**kwargs)


def test_optimizer_pass_and_protected_guard_do_not_become_Track_completion():
    r=result(outcome='pass',events=[dict(kind='human_guard_brake')])
    assert classify_applied(r)=='actual_raw_guard_response'


def test_no_native_initial_admission_is_distinct_from_hard_QP_infeasible():
    r=dict(metrics=dict(native_rows=0),first_failure=dict(stage='initial_common_backup'))
    assert classify_applied(r)=='initial_admission_refusal_no_QP'
    assert classify_applied({})=='unexecuted_or_missing_case_evidence'


def test_infeasible_solver_label_requires_original_hard_reference():
    r=result(candidate_failure_fallback=True,first_unexpected_failure=dict(stage='candidate',reason='qp_hard_infeasible'))
    assert classify_applied(r)=='unconfirmed_infeasible_status_verified_fallback'
    assert classify_applied(r,dict(hard_affine_feasible=False))=='hard_affine_infeasible_verified_fallback'
    assert classify_applied(r,dict(hard_affine_feasible=True))=='unconfirmed_infeasible_status_verified_fallback'


@pytest.mark.parametrize('first,expected',[
    (dict(stage='candidate',reason='qp_solver_failure'),'numerical_or_timeout_verified_fallback'),
    (dict(stage='candidate',reason='qp_timeout'),'numerical_or_timeout_verified_fallback'),
    (dict(stage='candidate',reason='qp_solved_rejected'),'nonlinear_prefix_reject_verified_fallback'),
    (dict(stage='candidate_successor_common'),'nonlinear_successor_reject_verified_fallback')])
def test_rejection_cause_is_preserved(first,expected):
    assert classify_applied(result(candidate_failure_fallback=True,first_unexpected_failure=first))==expected


def test_Track_complete_retains_zero_vs_applied_QP_distinction():
    r=dict(metrics=dict(native_rows=400,applied_QP_steps_over_01Nm=0),track_completed=True)
    assert classify_applied(r)=='Track_complete_zero_QP'
    r['metrics']['applied_QP_steps_over_01Nm']=1
    assert classify_applied(r)=='Track_complete_QP'


def test_seven_axis_counts_do_not_mix_SCREEN_and_APPLIED():
    rows=[dict(axis='force_magnitude',evidence_kind='SCREEN',category='screen_open_and_backup',batch='a'),
        dict(axis='force_magnitude',evidence_kind='APPLIED',category='actual_raw_guard_response',batch='a',native_samples=40,native_protected_checks_pass=True,task_Track_complete=False)]
    s=axis_summary(rows)[0]
    assert s['screen_records']==1 and s['applied_records']==1 and s['requested_Track_complete']==0
    assert s['actual_native_protected_cases']==1


def test_missing_executed_manifest_never_substitutes_current_source_hash(tmp_path):
    assert frozen_sources(tmp_path,Sources())['status']=='EXECUTED_BYTE_FREEZE_GAP'


def test_partial_causal_noise_batch_stays_pending_and_legacy_noise_excluded(tmp_path):
    folder=tmp_path/'model_axes/noise_causal_final';folder.mkdir(parents=True)
    (folder/'results.json').write_text(json.dumps(dict(rows=[])))
    old=tmp_path/'model_axes/noise_v1';old.mkdir()
    (old/'SCOPE_CORRECTION.json').write_text(json.dumps(dict(scope='known future tape diagnostic')))
    rows,metadata=collect_models(tmp_path,Sources())
    noise=next(x for x in metadata['batches'] if x['name']=='noise_causal_final')
    assert noise['status']=='PARTIAL_PENDING' and not rows
    assert metadata['excluded'][0]['status']=='DIAGNOSTIC_EXCLUDED'


def test_failure_excerpt_keeps_first_physical_row_and_omits_optimizer_payload():
    f=dict(stage='candidate_successor_common',detail=dict(row='tool_speed',residual=.001,time_s=2.),qp=dict(matrix='large'))
    small=failure_excerpt(f)
    assert small['detail']['row']=='tool_speed' and 'qp' not in small


def test_body_phase_and_headroom_get_declared_primary_axis():
    assert axis_for_case(dict(case_id='phase1_tool_tcp_plusY_2N'))=='material_point_phase'
    assert axis_for_case(dict(case_id='headroom_both_below'))=='account_headroom'


def test_refused_initial_budget_has_reference_prediction_not_actual_switch_packet(tmp_path):
    r=dict(case_id='headroom_H_zero',metrics=dict(native_rows=0),initial_reserves_J=[.03,.001],
        accepted_config=dict(eta_E_J=.015,eta_H_J=.00115),initial_balances_J=[3,0],
        first_failure=dict(stage='initial_common_backup'))
    row=normalize_applied(r,'account_headroom',tmp_path,Sources())
    assert row['initial_raw_switch_J'] is None
    assert row['reference_predicted_raw_switch_J']==[.045,.00215]
    text='\n'.join(numeric_sections(dict(rows=[row])))
    assert 'not initialized' in text and 'none / initial refusal' in text


def test_completed_readout_flags_cannot_replace_missing_independent_check_files(tmp_path):
    (tmp_path/'summary.json').write_text(json.dumps(dict(complete_continuous_pass=True)))
    (tmp_path/'independent_audit_readout.json').write_text(json.dumps(dict(passed_40_checks=True,passed_native_audit=True)))
    assert collect_enhanced(tmp_path,None,Sources())['status']=='CONTINUOUS_RECORDED_PENDING_INDEPENDENT_ACCEPTANCE'
    for name in ['final_evidence.json','independent_native_audit.json']:
        (tmp_path/name).write_text(json.dumps(dict(passed=True,checks=dict(ledger=True))))
    assert collect_enhanced(tmp_path,None,Sources())['status']=='COMPLETE_FINITE_CONTINUOUS_PASS_WITH_3MM_TARGET_MISSED'
