"""Mission admission binds cap9 to initialEc4 rather than initialEc9."""
import numpy as np

from kuka_table_sim.dual_fast_step import FastSnapshot,snapshot_signature
from kuka_table_sim.stage8_capacity_evidence import admission_checks,strategy_provenance,brake_configuration_sha


def evidence():
    initial=dict(plant=np.array([23.18,0.,0.]),energy=np.array(4.),B_H=np.array(.0042),
                 previous=np.zeros(7))
    state=FastSnapshot(initial['plant'],4.,.0042,1.,9.,.006,initial['previous'])
    cfg=dict(b_E0_J=3.,B_H0_J=.0042,b_E_cap_J=8.,H_cap_J=.006)
    record=dict(initial_b_E_J=3.,initial_B_H_J=.0042,E_min_J=1.,E_c_J=4.,
        available_controller_capacity_J=8.,E_cap_J=9.,H_cap_J=.006,
        initial_snapshot_sha256=snapshot_signature(state),initial_energy_not_capacity=True)
    return initial,cfg,record


def test_actual_admission_accepts_capacity_only_with_original_initial_banks():
    initial,cfg,record=evidence()
    assert all(admission_checks(record,cfg,initial).values())


def test_initial_capacity_deposit_cannot_be_hidden_by_upper_bound_label():
    initial,cfg,record=evidence();initial['energy']=np.array(9.)
    checks=admission_checks(record,cfg,initial)
    assert not checks['actual_initial_snapshot_Ec4_BH4p2mJ']
    assert not checks['admission_signature_matches_actual_snapshot']
    cfg['b_E0_J']=8.
    assert not admission_checks(record,cfg,initial)['initial_config_bE3_BH4p2mJ']


def test_human_cap_or_account_and_changed_state_are_detected():
    initial,cfg,record=evidence();cfg['H_cap_J']=.1
    assert not admission_checks(record,cfg,initial)['unchanged_human_cap']
    initial['plant'][1]=1e-12
    assert not admission_checks(record,cfg,initial)['admission_signature_matches_actual_snapshot']


def test_missing_admission_document_never_passes_vacuously():
    initial,cfg,_=evidence();checks=admission_checks({},cfg,initial)
    assert not checks['recorded_actual_initial_energy']
    assert not checks['recorded_actual_cap_and_floor']
    assert not checks['admission_signature_matches_actual_snapshot']


def strategy_records():
    cfg=dict(yield_s=2.5,brake_strategy='yield_damping',brake_durations_s=[.08,.12,.16,.24,.32])
    trials=[dict(brake_duration_s=t,brake_strategy='yield_damping',accepted=t==.32)
        for t in cfg['brake_durations_s']]
    records=[dict(brake_strategy='yield_damping',selected_duration_s=.32,trials=trials,
        configuration_sha256=brake_configuration_sha(cfg,.32))]
    return cfg,records


def test_named_strategy_exception_binds_actual_config_identity_and_limits():
    cfg,records=strategy_records();r=strategy_provenance(cfg,records)
    assert r['passed'] and r['explicit_optional_strategy_exception']
    assert r['unchanged_five_duration_family']
    old=dict(cfg,brake_strategy='joint_quintic')
    assert brake_configuration_sha(old,.32)!=brake_configuration_sha(cfg,.32)


def test_independent_configuration_hash_matches_actual_RouteIdentity_without_rollout():
    from kuka_table_sim.circular_reference import make_circle_sim
    from kuka_table_sim.common_brake import CommonBrakeRollout,BrakeConfig
    from kuka_table_sim.recovery_certificate import RouteIdentity
    cfg,_=strategy_records();sim=make_circle_sim(record=False)
    common=CommonBrakeRollout(sim,config=BrakeConfig(brake_duration_s=.32,
        yield_duration_s=2.5,strategy='yield_damping'))
    actual=RouteIdentity.capture(common,hand_trace_id='same-known-hand',
        reference_id='same-reference',pending_id='same-queue')
    assert actual.configuration_sha256==brake_configuration_sha(cfg,.32)


def test_missing_or_relabelled_strategy_cannot_reuse_other_policy_proof():
    cfg,records=strategy_records();records[0]['configuration_sha256']=brake_configuration_sha(
        dict(cfg,brake_strategy='joint_quintic'),.32)
    assert not strategy_provenance(cfg,records)['passed']
    cfg,records=strategy_records();records[0]['trials'][0].pop('brake_strategy')
    assert not strategy_provenance(cfg,records)['passed']
    cfg,records=strategy_records();records[0].pop('brake_strategy')
    assert not strategy_provenance(cfg,records)['passed']


def test_legacy_default_records_remain_identified_without_new_strategy_labels():
    cfg=dict(yield_s=2.5,brake_durations_s=[.08,.12,.16,.24,.32])
    records=[dict(selected_duration_s=.08,trials=[dict(brake_duration_s=.08,accepted=True)])]
    r=strategy_provenance(cfg,records)
    assert r['passed'] and r['selected_strategy']=='joint_quintic'
    assert not r['explicit_optional_strategy_exception']
    assert not strategy_provenance(dict(cfg,brake_strategy='ideal_velocity'),records)['passed']
