"""Exact requested 200mm diameter and original-budget accounting contracts.

These are reference/ledger/geometry tests. Native lap and complete supervisor
acceptance remain separate saved-evidence gates; no simulation is hidden here.
"""
import numpy as np
import pytest

from kuka_table_sim.circular_reference import CircleConfig,circular_offset
from kuka_table_sim.stage8_circle import enlarged_circle,make_enlarged_sim,tool_footprint_margin
from kuka_table_sim.dual_fast_step import FastLimits
from kuka_table_sim.dual_ledger import DualLedger,LedgerConfig
from kuka_table_sim.continuous_demo import DemoConfig


def test_requested_circle_is_exact_100mm_radius_200mm_diameter_at_original_speed():
    old,new=CircleConfig(),enlarged_circle(5.)
    assert new.radius_m==.100 and 2*new.radius_m==.200
    assert new.period_s==30.
    assert new.radius_m*2*np.pi/new.period_s==pytest.approx(
        old.radius_m*2*np.pi/old.period_s,rel=0,abs=1e-16)
    t=new.entry_ramp_s+np.arange(1000)*new.period_s/1000
    p=np.array([circular_offset(v,new)[0] for v in t])
    # Pick exact cardinal phases independently of finite plotting samples.
    angles=np.arange(4)*np.pi/2
    cardinals=np.c_[new.radius_m*(np.cos(angles)-1),new.radius_m*np.sin(angles)]
    np.testing.assert_allclose(np.ptp(cardinals,axis=0),[.2,.2],atol=1e-16)
    assert np.ptp(p[:,0])>.19999 and np.ptp(p[:,1])>.19999


def test_fullsize_reference_entry_keeps_original_center_without_physical_assignment():
    sim=make_enlarged_sim(5.);c=sim.controller
    q,v=sim.data.qpos.copy(),sim.data.qvel.copy()
    np.testing.assert_allclose(c.origin_shift,[.08,0,0],atol=1e-16)
    np.testing.assert_allclose(c.x_ref-np.array([.1,0,0]),
        c.legacy_origin-np.array([.02,0,0]),atol=1e-15)
    p,vel,acc=c._tangential_reference(0.)
    np.testing.assert_allclose(c.x_ref+p,c.legacy_origin,atol=1e-15)
    np.testing.assert_array_equal(vel,np.zeros(3));np.testing.assert_array_equal(acc,np.zeros(3))
    np.testing.assert_array_equal(sim.data.qpos,q);np.testing.assert_array_equal(sim.data.qvel,v)


def test_finite_tool_geometry_remains_separate_from_reference_diameter():
    sim=make_enlarged_sim(5.)
    margin=tool_footprint_margin(sim.model,sim.data)
    assert margin.ndim==2 and margin.shape[1]==2
    assert margin.shape[0]>4  # collision bodies AND compiled visual-mesh hulls
    assert np.isfinite(margin).all()
    sphere=sim.model.geom('tool_tip').id
    assert sim.model.geom_size[sphere,0]==.009
    assert FastLimits().force_high_N==15.
    assert FastLimits().energy_tolerance_J==1e-10


def test_fullsize_scenario_does_not_implicitly_enlarge_either_bank_or_cap():
    cfg=DemoConfig(circle_scale=5.)
    assert cfg.b_E0_J==3. and cfg.B_H0_J==.0042
    assert 1.+cfg.b_E0_J==4. and cfg.H_cap_J==.006


def test_original_cap_spills_only_recharge_and_never_hides_budget_failure():
    bank=DualLedger(LedgerConfig(4.,1.,.0042,4.,.006))
    result=bank.settle(1.,P_a=-.5,p_H=0.)
    assert result['spill_E_J']==.5 and bank.state.b_E==3.
    result=bank.settle(1.,P_a=3.25,p_H=0.)
    assert bank.state.b_E==-.25 and result['floor_violated']
    assert bank.state.B_H==.0042 and bank.refill==0.
    assert bank.closure()==(0.,0.)


def test_inactive_human_balance_cannot_receive_task_work_or_mismatch_payment():
    bank=DualLedger(LedgerConfig(4.,1.,.0042,4.,.006))
    for work in (.15,-.1,.2):
        bank.settle(1.,P_a=work,p_H=0.,c_T=0.,c_R=0.)
    assert bank.state.B_H==.0042 and bank.work_h==0. and bank.refill==0.
    assert bank.state.b_E==pytest.approx(2.75)
