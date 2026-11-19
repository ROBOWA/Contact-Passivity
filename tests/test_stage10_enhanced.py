"""Opt-in input geometry, exact re-admission and measured overlap contracts."""
from dataclasses import asdict,replace
from types import SimpleNamespace
import numpy as np
import pytest
import mujoco
from kuka_table_sim import stage10_enhanced as enhanced
from kuka_table_sim.energy_state import HybridSnapshot
from kuka_table_sim.oracle_physics import integration_state
from kuka_table_sim.dual_fast_step import FastSnapshot
from kuka_table_sim.stage8_circle import make_enlarged_sim
from kuka_table_sim.stage9_study import RoundsConfig
from kuka_table_sim.stage10_overlap import longest,stats,tcp_velocity
from kuka_table_sim.stage10_visuals import _tool_positions
from kuka_table_sim.demo_hands import CompositeHand

def kinematic_source():
    sim=make_enlarged_sim(5.,force_amplitude_N=0.)
    sim.data.qvel[:]=[.02,-.01,.015,.01,-.02,.01,.015]
    mujoco.mj_forward(sim.model,sim.data)
    return sim

def test_new_variant_preserves_hard_physics_and_ledger_coefficients():
    old,new=asdict(RoundsConfig()),asdict(enhanced.EnhancedConfig())
    permitted={'include_yield_followup','brake_durations_s'}
    assert {k for k in old if old[k]!=new[k]}==permitted
    assert len(new['brake_durations_s'])<=8
    assert new['B_H0_J']==new['H_cap_J']==new['B_target_J']==.008
    assert new['b_E0_J']==3 and new['b_E_cap_J']==8
    assert new['force_amplitude_N']==0 and new['circle_scale']==5

def test_oblique_factory_reads_real_point_velocity_without_mutation(monkeypatch):
    sim=kinematic_source();before=integration_state(sim.model,sim.data).copy()
    snap=FastSnapshot(before,4.,.008,1.,9.,.008,np.zeros(7))
    monkeypatch.setattr(enhanced.strict,'state',lambda _:snap)
    hand,row=enhanced.enhanced_episode(sim,'medium',enhanced.EnhancedConfig())
    np.testing.assert_array_equal(before,integration_state(sim.model,sim.data))
    vhat=np.array(row['onset_velocity_direction_world']);cross=np.array(row['cross_direction_world'])
    assert abs(cross@vhat)<1e-13 and np.linalg.norm(cross)==pytest.approx(1)
    offset=np.array(row['anchor_offset_world_m'])
    assert offset@vhat==pytest.approx(-.004)
    assert offset@cross==pytest.approx(.015)
    assert row['installed_s']<row['time_s']
    assert row['end_s']-row['time_s']==pytest.approx(1.)
    for t in (row['time_s']-.001,row['end_s']+.001):
        np.testing.assert_array_equal(hand(t,np.array(row['point']),np.array(row['velocity'])),0.)
    # Active zero-force endpoints remain scheduled contact, not no-contact.
    assert CompositeHand((hand,)).contact_active(row['time_s'])
    assert hand.sample(row['time_s'],np.array(row['point']),np.array(row['velocity'])).activity==0.

def test_other_rounds_reuse_strict_factory(monkeypatch):
    sentinel=object();monkeypatch.setattr(enhanced.strict,'make_episode',lambda *args:sentinel)
    for name in ('weak','strong'):assert enhanced.enhanced_episode(None,name,None) is sentinel

def test_component_readmission_preserves_real_banks_and_controller(tmp_path):
    sim=kinematic_source();previous=np.arange(7)*.01
    snap=HybridSnapshot.capture(sim,2.4621361035,previous,np.zeros(7))
    path=tmp_path/'anchor.npz';snap.save(path,B_H=.008,E_min=1.,E_cap=9.,H_cap=.008)
    (tmp_path/'source.json').write_text('{"scope":"unit component only, no admission claim"}')
    cfg=enhanced.EnhancedConfig(component_anchor_path=str(path),b_E0_J=1.4621361035)
    fork,hand=enhanced.component_initialize(cfg)
    np.testing.assert_array_equal(integration_state(fork.model,fork.data),snap.plant)
    np.testing.assert_array_equal(fork.data.qfrc_actuator,previous)
    assert fork.power_observer.ledger.state.b_E==pytest.approx(1.4621361035)
    assert fork.power_observer.ledger.state.B_H==.008
    assert fork.controller.circle.radius_m==.1 and fork.controller.circle.force_amplitude_N==0
    assert not hand.contact_active(float(fork.data.time))
    assert fork.power_observer.paid.contact is None  # no fabricated quiet history

def test_overlap_requires_contiguous_control_ticks_not_total_duration():
    t=np.arange(8)*.001;mask=np.array([1,1,0,1,1,1,0,1],bool)
    assert longest(mask,t)==dict(duration_s=.003,start_s=.003,end_s=.006,samples=3)
    assert longest(np.zeros(8,bool),t)['duration_s']==0
    # A gap in actual timestamps also breaks a seemingly consecutive mask.
    assert longest([True,True],np.array([1.,1.01]))['duration_s']==.001
    assert stats([1.,np.nan,-1.])['RMS']==1.

def test_saved_pose_TCP_velocity_agrees_with_physical_time_kinematics():
    sim=kinematic_source();q=sim.data.qpos.copy();v=sim.data.qvel.copy();epsilon=1e-5
    positions=_tool_positions(np.array([q-epsilon*v,q+epsilon*v]))
    finite=(positions[1]-positions[0])/(2*epsilon)
    np.testing.assert_allclose(tcp_velocity(q[None,:],v[None,:])[0],finite,rtol=1e-7,atol=1e-9)
