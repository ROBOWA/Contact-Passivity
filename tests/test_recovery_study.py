"""Real native-dynamics integration from a finite ordinary-Yield component start.

The source is freshly generated through the Stage-3 strong fixture, including
its actual human guard and Brake/Yield motion. These two independent forks
test Stage-4A recovery components; they are not a single multi-push mission.
"""
import copy
from dataclasses import replace
import json

import numpy as np
import pytest

from kuka_table_sim.dual_fast_step import snapshot_signature
from kuka_table_sim.recovery_study import (
    contact_active,current,plan_recovery,run_recovery_case,seed_ordinary_yield,
)


@pytest.fixture(scope='module')
def physical_recovery_component(tmp_path_factory):
    folder=tmp_path_factory.mktemp('physical-recovery-component')
    seed,_,_=seed_ordinary_yield(folder/'generated-seed')
    paid=copy.deepcopy(seed.power_observer.paid)
    initial_BH=seed.power_observer.ledger.state.B_H
    # Explicit short test target: rho=.04 J/s, Ts=.01 s => two .4 mJ
    # transfers, rather than repeating the main demonstration's full refill.
    paid.config=replace(paid.config,target_B_H_J=initial_BH+.0008)
    seed.power_observer.paid=paid
    assert paid.contact.dwell_ready and not paid.contact.contact_active
    assert not contact_active(seed.power_observer.known_hand,float(seed.data.time))
    assert seed._source_yield_entry_s<float(seed.data.time)
    signature=snapshot_signature(current(seed))
    plan,detail=plan_recovery(seed,wait_steps=10,post_track_s=.005)
    assert plan is not None,detail.get('first_failure')
    assert plan.feasible,plan.first_failure
    assert detail['first_failure'] is None
    assert snapshot_signature(current(seed))==signature
    return seed,plan,detail,signature


def read(folder,name):
    return json.loads((folder/name).read_text())


def test_actual_paid_rejoin_preserves_accounts_and_reaches_measured_track(
        physical_recovery_component,tmp_path):
    seed,plan,detail,source_signature=physical_recovery_component
    out=tmp_path/'paid-rejoin'
    result=run_recovery_case(seed,plan,detail,out,name='test-paid-rejoin')
    assert result['completed'],result['first_failure']
    assert result['final_mode']=='Track' and not result['terminal_latched']
    assert not result['component_only_initial_budget'] and result['no_in_run_resets']
    assert result['physical_handoff_s'] is not None and result['qp_steps']>0
    assert result['transfers']==2
    assert result['paid_total_J']==pytest.approx(.0008,abs=1e-14)
    assert result['maximum_transfer_J']<=seed.power_observer.paid.config.transfer_rate_J_s*.01+1e-15
    assert result['no_transfer_in_contact']
    assert result['maximum_jump_conservation_error_J']<1e-14
    assert result['ledger_closure_max_J']<1e-10
    assert min(result['minimum_balances_J'])>0
    jumps=read(out,'transfer_jumps.json')
    assert len(jumps)==2
    for jump in jumps:
        assert jump['delta_J']>0 and jump['contact_active'] is False
        np.testing.assert_allclose(np.asarray(jump['after_J'])-jump['before_J'],
            [-jump['delta_J'],jump['delta_J']],atol=2e-15,rtol=0)
        assert max(abs(x) for x in jump['closure_J'])<1e-10
    events=read(out,'events.json')
    assert any(e['kind']=='verified_recover_started' for e in events)
    assert any(e['kind']=='verified_recover_handoff_track' for e in events)
    ticks=read(out,'ticks.json')
    assert any(r['mode']=='Track' and r.get('applied') for r in ticks)
    assert not any(r['contact_active'] for r in ticks)
    with np.load(out/'physical_log.npz') as log:
        assert not np.any(log['human_force'])
        assert np.max(abs(log['ledger_error']))<1e-10
        assert log['B_H'][-1]==pytest.approx(result['target_B_H_J'],abs=1e-14)
        assert log['b_E'].min()>0 and log['B_H'].min()>0
    assert snapshot_signature(current(seed))==source_signature


def test_actual_low_funding_stays_terminal_with_same_fixed_yield_and_no_refill(
        physical_recovery_component,tmp_path):
    seed,plan,detail,source_signature=physical_recovery_component
    out=tmp_path/'low-funding-terminal'
    result=run_recovery_case(seed,plan,detail,out,name='test-low-funding',low_funding=True)
    assert result['completed'],result['first_failure']
    # The low E balance is an explicit independent component initial condition.
    assert result['component_only_initial_budget'] and result['no_in_run_resets']
    assert result['initial_balances_J'][0]==pytest.approx(.01,abs=1e-14)
    assert result['terminal_latched'] and result['final_mode']=='TerminalYield'
    assert result['latch_time_s'] is not None
    assert result['transfers']==0 and result['paid_total_J']==0
    assert result['physical_handoff_s'] is None and result['qp_steps']==0
    assert min(result['minimum_balances_J'])>0
    assert result['ledger_closure_max_J']<1e-10
    assert result['max_positive_p_H_Yield_W']<=1e-7
    assert result['positive_human_work_Yield_J']<=1e-10
    assert read(out,'transfer_jumps.json')==[]
    events=read(out,'events.json')
    assert any(e['kind']=='controller_funding_terminal_latch' for e in events)
    assert not any(e['kind'] in ('verified_recover_started','verified_recover_handoff_track') for e in events)
    ticks=read(out,'ticks.json')
    assert all(r['mode']=='TerminalYield' for r in ticks if r.get('applied'))
    assert any(r.get('transfer_reason')=='terminal_latch_denies_transfer' for r in ticks)
    with np.load(out/'physical_log.npz') as log:
        assert not np.any(log['human_force'])
        np.testing.assert_array_equal(log['B_H'],np.full_like(log['B_H'],result['initial_balances_J'][1]))
        assert log['b_E'].min()>0 and log['B_H'].min()>0
    assert snapshot_signature(current(seed))==source_signature
