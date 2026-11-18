import json
from kuka_table_sim.stage5_visuals import boolean,failure_category,normalize_applied

def test_screen_booleans_and_failure_categories_are_not_shared_acceptance():
    assert boolean('True') and not boolean('False')
    assert failure_category({'kind':'human_floor'})=='budget'
    assert failure_category({'kind':'brake_handoff_not_stopped'})=='Brake membership'
    assert failure_category({'kind':'yield_positive_power'})=='Yield power'
    assert failure_category({'kind':'qp_solver_failure'})=='QP/status'

def test_track_only_yield_zero_is_not_verified_yield(tmp_path):
    (tmp_path/'ticks.json').write_text(json.dumps([{'mode':'Track'}]))
    summary=dict(case_id='track',outcome='pass',metrics=dict(native_rows=4,min_bE_J=3.,max_positive_Yield_pH_W=0.,positive_Yield_work_J=0.))
    row=normalize_applied(summary,tmp_path)
    assert not row['actual_Yield_entered']
    assert row['metrics']['max_positive_Yield_pH_W']is None
    assert row['metrics']['min_bE_J']==3.
    (tmp_path/'ticks.json').write_text(json.dumps([{'mode':'Yield'}]))
    assert normalize_applied(summary,tmp_path)['metrics']['max_positive_Yield_pH_W']==0.

def test_initial_halt_physical_metrics_are_all_na(tmp_path):
    summary=dict(case_id='halt',outcome='halt',metrics=dict(native_rows=0,min_bE_J=0.,ledger_error_J=0.,max_positive_Yield_pH_W=0.))
    row=normalize_applied(summary,tmp_path)
    assert row['applied_native_rows']==0
    assert all(value is None for value in row['metrics'].values())
