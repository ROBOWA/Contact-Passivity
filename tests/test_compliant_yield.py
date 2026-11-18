"""Finite physical Yield envelope; no general human-power theorem is assumed."""
import numpy as np
import mujoco
import pytest

from kuka_table_sim.circular_reference import make_circle_sim
from kuka_table_sim.dual_ledger import DualLedgerObserver,LedgerConfig
from kuka_table_sim.oracle_physics import HumanPort,integration_state
from kuka_table_sim.spring_hand import AnchorState,QuinticAnchor,SmoothHandAnchor
from kuka_table_sim.compliant_yield import (
    FixedYieldConfig,FixedYieldController,requested_yield_torque,apply_torque_limits,
    replay_fixed_yield,YIELD_POWER_TOLERANCE_W,MOVABLE_DEFLECTION_THRESHOLD_M,
)


def test_applied_box_intersects_magnitude_and_slew_without_hiding_request():
    request=np.array([20.,-20.]);previous=np.array([1.,-1.])
    actual=apply_torque_limits(request,previous,np.array([2.,2.]),np.array([10.,10.]),.01)
    np.testing.assert_array_equal(request,[20.,-20.])
    np.testing.assert_allclose(actual,[1.1,-1.1],rtol=0,atol=1e-14)
    with pytest.raises(ValueError):apply_torque_limits(request,[5.,-5.],[2.,2.],[0.,0.],.01)
    with pytest.raises(ValueError):FixedYieldConfig(0.)


def test_fixed_law_is_destination_independent_and_kinetically_damped():
    sim=make_circle_sim(record=False);sim.data.qvel[:]=[.01,-.02,.015,.02,-.01,.01,-.005]
    mujoco.mj_forward(sim.model,sim.data)
    before=integration_state(sim.model,sim.data).copy()
    config=FixedYieldConfig();torque=requested_yield_torque(sim.model,sim.data,sim.arm,config)
    assert float((torque-sim.data.qfrc_bias)@sim.data.qvel)<0
    normal=FixedYieldController(sim.model,sim.arm,sim.tau,.001,np.full(7,300.),config)
    terminal=FixedYieldController(sim.model,sim.arm,sim.tau,.001,np.full(7,300.),config)
    np.testing.assert_array_equal(normal.compute(sim.data),terminal.compute(sim.data))
    np.testing.assert_array_equal(before,integration_state(sim.model,sim.data))


@pytest.fixture(scope='module')
def physical_entry():
    sim=make_circle_sim(record=False)
    observer=DualLedgerObserver(sim,LedgerConfig(20.,1.,.05,20.,.1));sim.power_observer=observer
    sim.advance(sim.steps_for(12.));mujoco.mj_step1(sim.model,sim.data)
    point,velocity,*_=HumanPort(sim.model).sample(sim.data,np.zeros(3));t=float(sim.data.time)
    cfg=LedgerConfig(observer.ledger.state.E_c,1.,observer.ledger.state.B_H,20.,.1)
    return sim,cfg,point,velocity,t


def test_same_entry_delayed_hand_is_movable_and_has_no_positive_yield_work(physical_entry):
    sim,cfg,point,velocity,t=physical_entry
    before=integration_state(sim.model,sim.data).copy()
    anchor=QuinticAnchor(point+[0,0,.005],point+[0,0,.010],start=t+.9,duration=.4)
    hand=SmoothHandAnchor(anchor,40.,5.,start=t+.3,ramp=.2,hold=1.2)
    no_hand,a0,s0=replay_fixed_yield(sim,cfg,horizon_s=2.5)
    moved,a1,s1=replay_fixed_yield(sim,cfg,hand=hand,horizon_s=2.5)
    np.testing.assert_array_equal(before,integration_state(sim.model,sim.data))
    assert s1['max_positive_p_H_W']<=YIELD_POWER_TOLERANCE_W
    assert s1['positive_human_work_J']<=1e-12
    assert all(s1['checks'].values()) and all(s0['checks'].values())
    relative=np.linalg.norm(a1['human_point']-a0['human_point'],axis=1)
    assert relative.max()>MOVABLE_DEFLECTION_THRESHOLD_M
    assert s1['human_force_peak_N']<.5
    # Actual higher force during the extra anchor displacement is included.
    force=np.linalg.norm(a1['human_force'],axis=1);time=a1['t']-t
    assert force[(time>=1.)&(time<=1.3)].max()>force[(time>=.5)&(time<=.8)].max()
    assert np.all(a1['p_H'][time>=1.9]==0.)
    assert s1['final_joint_speed_rad_s']<1e-5
    assert s1['ledger_error_J']<1e-9
    assert s1['E_c_final_J']<s1['E_c_initial_J']  # compensation/motion really spends Ec
    assert s1['B_H_final_J']>s1['B_H_initial_J']


def test_active_opposing_human_at_natural_circle_entry_is_not_a_safe_yield_claim(physical_entry):
    sim,cfg,point,velocity,t=physical_entry
    anchor=AnchorState(point-.005*velocity/np.linalg.norm(velocity),np.zeros(3),np.zeros(3))
    hand=SmoothHandAnchor(lambda t:anchor,40.,5.,start=t-1.,ramp=.2,hold=10.)
    branch,arrays,summary=replay_fixed_yield(sim,cfg,hand=hand,horizon_s=.3)
    assert summary['first_piY_time_s']==pytest.approx(t)
    assert summary['max_positive_p_H_W']>1e-4
    assert summary['positive_human_work_J']>0
    assert summary['no_floor_crossing']  # valid budget alone does not establish pH<=0
