"""Chronological upper capacity retains regeneration without adding energy."""
import numpy as np
import pytest

from kuka_table_sim.stage8_capacity_sizing import capped_profile,analyse_arrays
from kuka_table_sim.dual_ledger import DualLedger,LedgerConfig


def arrays(pa,ph=None):
    pa=np.asarray(pa,float);n=len(pa)
    return dict(t=np.arange(n,dtype=float),t_end=np.arange(1,n+1,dtype=float),
        P_a=pa,p_H=np.zeros(n) if ph is None else np.asarray(ph,float),
        c_T=np.zeros(n),c_R=np.zeros(n))


def test_capacity_changes_neither_initial_energy_nor_work_before_first_spill():
    low=capped_profile([-.1,-.2],3.,3.)
    high=capped_profile([-.1,-.2],3.,8.)
    assert low['x'][0]==high['x'][0]==0.
    assert low['balance'][0]==high['balance'][0]==3.
    np.testing.assert_array_equal(low['balance'],high['balance'])
    assert high['capacity_limb'][0]==8. and high['initial_energy_limb'][0]==3.


def test_capacity_retains_actual_regeneration_instead_of_free_funding():
    low=capped_profile([-2.,5.,-6.],3.,3.)
    high=capped_profile([-2.,5.,-6.],3.,8.)
    np.testing.assert_array_equal(low['balance'],[3.,1.,3.,-3.])
    np.testing.assert_array_equal(high['balance'],[3.,1.,6.,0.])
    assert low['cumulative_upper_spill'][-1]==3.
    assert high['cumulative_upper_spill'][-1]==0.
    assert high['balance'][-1]-low['balance'][-1]==3. # retained executed recharge


def test_negative_floor_is_visible_even_with_larger_upper_capacity():
    r=analyse_arrays(arrays([4.]),available_capacity_J=8.)
    assert not r['controller_floor_pass'] and r['human_floor_pass']
    assert r['E']['balance'][-1]==-1.
    with pytest.raises(ValueError):capped_profile([0.],3.,2.9)


def test_payment_follows_settled_work_and_conserves_both_accounts():
    native=arrays([-1.,2.]);transfer=[dict(time_s=1.,delta_J=.0003)]
    r=analyse_arrays(native,available_capacity_J=3.,transfers=transfer)
    assert r['nodes']['kind'].tolist()==['native','paid_transfer','native']
    assert r['E']['balance'][1]==3. # native recharge overflow occurred first
    assert r['E']['balance'][2]==pytest.approx(2.9997)
    assert r['H']['balance'][2]==pytest.approx(.0045)
    assert r['jump_conservation_max_J']<=1e-12 and r['transferred_J']==.0003
    bank=DualLedger(LedgerConfig(4.,1.,.0042,4.,.006))
    bank.settle(1.,P_a=-1.,p_H=0.);bank.paid_refill(.0003)
    bank.settle(1.,P_a=2.,p_H=0.)
    assert r['E']['balance'][-1]==pytest.approx(bank.state.b_E)
    assert r['H']['balance'][-1]==pytest.approx(bank.state.B_H)


def test_human_input_cap_and_output_debit_remain_independent_of_E_capacity():
    native=arrays([0.,0.],[-.005,.01])
    low=analyse_arrays(native,available_capacity_J=3.)
    high=analyse_arrays(native,available_capacity_J=8.)
    np.testing.assert_array_equal(low['H']['balance'],high['H']['balance'])
    assert high['H']['balance'][1]==.006
    assert high['H']['balance'][2]==pytest.approx(-.004)
    assert not high['human_floor_pass'] and high['controller_floor_pass']


def test_credits_and_actual_paid_transfer_enter_chronological_signed_work():
    native=arrays([.5]);native['c_T'][:]=.1;native['c_R'][:]=.2
    r=analyse_arrays(native,available_capacity_J=8.,transfers=[dict(time_s=1.,delta_J=.0001)])
    assert r['E']['x'][-1]==pytest.approx(-.2001)
    assert r['E']['balance'][-1]==pytest.approx(2.7999)
    assert r['H']['balance'][-1]==pytest.approx(.0043)
    assert r['jump_conservation_max_J']<=1e-12


@pytest.mark.parametrize('capacity,recorded,expected',[(None,4.,4.),(8.,9.,9.)])
def test_recovery_anchor_preserves_cap_without_increasing_initial_energy(tmp_path,capacity,recorded,expected):
    from kuka_table_sim.continuous_demo import DemoConfig
    from kuka_table_sim.stage8_recovery_anchor import anchor_ledger_configuration
    p=tmp_path/'anchor.npz';np.savez(p,E_cap=recorded,E_min=1.,H_cap=.006)
    cfg=anchor_ledger_configuration(DemoConfig(b_E_cap_J=capacity),p)
    assert cfg.E_c0==4. and cfg.E_cap==expected and cfg.B_H0==.0042


def test_recovery_anchor_refuses_to_silently_replace_recorded_cap(tmp_path):
    from kuka_table_sim.continuous_demo import DemoConfig
    from kuka_table_sim.stage8_recovery_anchor import anchor_ledger_configuration
    p=tmp_path/'anchor.npz';np.savez(p,E_cap=4.,E_min=1.,H_cap=.006)
    with pytest.raises(ValueError,match='recorded E_cap'):
        anchor_ledger_configuration(DemoConfig(b_E_cap_J=8.),p)
