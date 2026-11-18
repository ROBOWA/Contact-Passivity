"""Evidence scope separation and nonvacuous terminal/Brake observations."""
from kuka_table_sim.stage8_200mm_evidence import (
    scope_statuses,observed_yield_checks,brake_history_checks,
)


def test_finite_terminal_pass_does_not_accept_missing_interaction_sequence():
    r=scope_statuses({'full_nominal_geometry':True},{'floors_and_terminal':True},
                     {'strong_H_guard':False,'paid_recovery':False})
    assert r['nominal_geometry_pass']['passed']
    assert r['finite_continuous_physical_ledger_terminal_pass']['passed']
    assert not r['desired_full_sequence_pass']['passed']
    assert r['desired_full_sequence_pass']['failed_checks']==['strong_H_guard','paid_recovery']


def test_empty_check_group_or_absent_Yield_cannot_pass_vacuously():
    r=scope_statuses({}, {}, {})
    assert not any(x['passed'] for x in r.values())
    checks=observed_yield_checks(dict(native_samples=0,max_positive_pH_W=None,
        positive_human_work_J=0.,QP_allowed_ticks=0,fixed_policy_entry_events=[]))
    assert not checks['actual_native_samples'] and not checks['actual_pointwise_power']
    assert not checks['same_entry_actual_coverage'] and not checks['finite_horizon_complete']
    assert not checks['extra_displacement_at_least_1mm']


def test_observed_terminal_requires_power_horizon_and_coast_subtracted_deflection():
    good=dict(native_samples=10000,max_positive_pH_W=0.,positive_human_work_J=0.,
        QP_allowed_ticks=0,fixed_policy_entry_events=[{'policy_id':'fixed-compliant-yield-v1'}],
        compliance_counterfactual=dict(horizon_s=2.5,actual_strict_yield_coverage_verified=True,
            actual_minus_without_secondary_peak_m=.0011))
    assert all(observed_yield_checks(good).values())
    good['compliance_counterfactual']['actual_minus_without_secondary_peak_m']=.0009
    assert not observed_yield_checks(good)['extra_displacement_at_least_1mm']
    good['max_positive_pH_W']=1.01e-7
    assert not observed_yield_checks(good)['actual_pointwise_power']


def test_brake_choice_preserves_declared_order_and_first_full_acceptance():
    rows=[dict(selected_duration_s=.12,trials=[dict(brake_duration_s=.08,accepted=False),
        dict(brake_duration_s=.12,accepted=True)])]
    assert brake_history_checks(rows,[.08,.12,.16])['passed']
    rows[0]['trials'][0]['accepted']=True
    assert not brake_history_checks(rows,[.08,.12,.16])['passed']
    rows[0]['trials'][0]['accepted']=False
    assert not brake_history_checks(rows,[.12,.08,.16])['passed']
    assert not brake_history_checks([], [.08])['passed']
