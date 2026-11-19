import numpy as np
import pytest

from kuka_table_sim.stage10_human_estimate import CausalHumanFOHPredictor
from kuka_table_sim.stage10_model_axes import make_model_axis_sim
from kuka_table_sim.stage5_wrench import DirectSmoothWrench
from kuka_table_sim.dual_fast_step import FastSnapshot
from kuka_table_sim.oracle_physics import integration_state


def test_FOH_uses_only_supplied_current_past_estimate_not_true_future(monkeypatch):
    sim=make_model_axis_sim();hand=DirectSmoothWrench(start=-.05,ramp=.01,hold=1.)
    pred=CausalHumanFOHPredictor(sim,hand,0.,[0.,.1,0.],[0.,3.,0.])
    monkeypatch.setattr(DirectSmoothWrench,'sample_native',lambda *a,**k: (_ for _ in ()).throw(AssertionError('true future queried')))
    s=pred._sample(None,.0005,np.zeros(3),np.zeros(3))
    np.testing.assert_allclose(s.force,[0.,.1015,0.])
    np.testing.assert_array_equal(s.force_rate,[0.,3.,0.])
    with pytest.raises(ValueError):pred._sample(None,-.001,np.zeros(3),np.zeros(3))


def test_zero_estimated_force_and_power_does_not_disable_independent_active_branch():
    sim=make_model_axis_sim();hand=DirectSmoothWrench(start=-.05,ramp=.01,hold=1.)
    pred=CausalHumanFOHPredictor(sim,hand,0.,np.zeros(3),np.zeros(3))
    snap=FastSnapshot(integration_state(sim.model,sim.data),4.,0.,1.,9.,.008,sim.data.qfrc_actuator.copy())
    A,upper,info=pred.local_power_rows(snap,np.zeros(7),np.array([.02,.001]))
    assert info['human_branch']['contact_active']
    assert not info['human_branch']['definitely_inactive']
    assert info['soft_enabled'][0]
    assert upper[0]<0  # A positive slack is still eligible despite zero force/power.


def test_FOH_does_not_mutate_actual_plant_or_force_program():
    sim=make_model_axis_sim();hand=DirectSmoothWrench(start=-.05,ramp=.01,hold=1.)
    state=integration_state(sim.model,sim.data);force=hand.sample(0.,np.zeros(3),np.zeros(3)).force.copy()
    pred=CausalHumanFOHPredictor(sim,hand,0.,[0.,-.6,0.],[0.,600.,0.])
    pred._sample(None,.001,np.zeros(3),np.zeros(3))
    np.testing.assert_array_equal(integration_state(sim.model,sim.data),state)
    np.testing.assert_array_equal(hand.sample(0.,np.zeros(3),np.zeros(3)).force,force)
