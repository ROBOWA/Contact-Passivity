"""Signed conservative storage settlement; physical torque and old mode unchanged."""
from dataclasses import replace
from pathlib import Path
import numpy as np
import mujoco
import pytest
from kuka_table_sim.dual_ledger import LedgerConfig,DualLedger,DualLedgerObserver,KnownHumanForce,gravity_potential_at_q
from kuka_table_sim.energy_state import HybridSnapshot
from kuka_table_sim.circular_reference import make_circle_sim
from kuka_table_sim.oracle_physics import integration_state

def test_signed_exchange_is_not_a_one_sided_credit():
    l=DualLedger(LedgerConfig(4.,1.,.008,9.,.008,'gravity_settled'))
    l.settle(.1,P_a=15.,p_H=.01,delta_U_g_J=1.)
    assert l.state.b_E==2.5 and l.state.B_H==pytest.approx(.007)
    l.settle(.1,P_a=-15.,p_H=-.005,delta_U_g_J=-1.)
    assert l.state.b_E==3. and l.state.B_H==pytest.approx(.0075)
    assert l.work_a==0 and l.gravity_exchange_J==0
    np.testing.assert_allclose(l.closure(),0.,atol=1e-16)

def test_mode_is_explicit_caps_settle_after_signed_exchange_and_bottom_unclipped():
    cfg=LedgerConfig(4.,1.,.008,4.2,.008,'gravity_settled');l=DualLedger(cfg)
    with pytest.raises(ValueError,match='same-step'):l.settle(.1,P_a=0.,p_H=0.)
    l.settle(.1,P_a=-15.,p_H=0.,delta_U_g_J=-1.)
    assert l.state.E_c==4.2 and l.spill_E==pytest.approx(.3)
    l.settle(.1,P_a=0.,p_H=0.,delta_U_g_J=-4.)
    assert l.state.b_E<0  # no fabricated floor saturation
    old=DualLedger(replace(cfg,controller_accounting='actuator_work'))
    with pytest.raises(ValueError,match='cannot enter'):old.settle(.1,P_a=0.,p_H=0.,delta_U_g_J=1.)

def test_uncapped_coordinate_and_capped_spill_history_identity_with_paid_transfer():
    old=DualLedger(LedgerConfig(4.,1.,.004,4.5,.008))
    new=DualLedger(replace(old.config,controller_accounting='gravity_settled'))
    du_total=0.
    for pa,du in [(-12.,-.9),(10.,.7),(-5.,-.2),(15.,1.)]:
        old.settle(.1,P_a=pa,p_H=.001)
        new.settle(.1,P_a=pa,p_H=.001,delta_U_g_J=du);du_total+=du
        expected=old.state.b_E+du_total+old.spill_E-new.spill_E
        assert new.state.b_E==pytest.approx(expected,abs=1e-15)
    for l in (old,new):l.paid_refill(.0005)
    assert new.state.b_E==pytest.approx(old.state.b_E+du_total+old.spill_E-new.spill_E,abs=1e-15)
    np.testing.assert_allclose(new.closure(),0.,atol=1e-14)

@pytest.fixture(scope='module')
def seed():
    from kuka_table_sim.stage3_supervised_study import prepare_entry
    sim,snapshot,_=prepare_entry();return sim,snapshot

def test_observer_private_endpoint_matches_next_native_potential_without_changing_plant(seed):
    base,entry=seed;results=[]
    for mode in ('actuator_work','gravity_settled'):
        sim=entry.fork(base);sim.data.qfrc_actuator[:]=entry.previous
        cfg=LedgerConfig(4.,1.,.008,9.,.008,mode)
        obs=DualLedgerObserver(sim,cfg);sim.power_observer=obs
        sim.advance(12);a=obs.arrays();results.append((sim,a))
    old,new=results
    np.testing.assert_array_equal(integration_state(old[0].model,old[0].data),integration_state(new[0].model,new[0].data))
    for k in ('q','qvel','tau_a','task_force','P_a','p_H'):np.testing.assert_array_equal(old[1][k],new[1][k])
    assert 'delta_U_g_J' not in old[1] and 'q_end' not in old[1]
    a=new[1];np.testing.assert_array_equal(a['U_g_end'][:-1],a['U_g_start'][1:])
    np.testing.assert_array_equal(a['delta_U_g_J'],a['U_g_end']-a['U_g_start'])
    for q,u in zip(a['q_end'],a['U_g_end']):assert gravity_potential_at_q(new[0].model,q)==u
    assert abs(a['ledger_error']).max()<1e-13
    assert np.max(abs(a['P_E_residual']-a['P_a']))>.01

def test_observer_rejects_mutated_gravity_reference_before_work(seed):
    base,entry=seed;sim=entry.fork(base)
    obs=DualLedgerObserver(sim,LedgerConfig(4.,1.,.008,9.,.008,'gravity_settled'))
    obs.gravity_reference_z=-.5
    with pytest.raises(ValueError,match='reference mismatch'):obs.pre(sim,float(sim.data.time))
