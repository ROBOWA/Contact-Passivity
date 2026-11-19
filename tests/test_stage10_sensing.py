from dataclasses import replace
from types import SimpleNamespace

import numpy as np
import pytest

from kuka_table_sim.ft_sensor import FTSample
from kuka_table_sim.stage10_sensing import tick_noise,normal_sensor_adapter
from kuka_table_sim.stage10_model_axes import make_model_axis_sim,frozen_contact_predictor
from kuka_table_sim.stage5_wrench import DirectSmoothWrench
from kuka_table_sim.stage9_study import configured_rounds


def sample(t=1.):
    return FTSample(t,np.array([.1,.2,-5.]),np.eye(3),np.array([0.,0.,.2]),.5,np.array([0.,0.,-9.81]))


def test_counter_noise_reproducible_causal_and_zero():
    assert tick_noise(1.,.3,17)==tick_noise(1.,.3,17)
    assert tick_noise(1.,.3,17)!=tick_noise(1.001,.3,17)
    assert tick_noise(1.,.3,17)!=tick_noise(1.,.3,29)
    assert tick_noise(1.,0.,17)==0.
    x=np.array([tick_noise(i*.001,.3,17) for i in range(10000)])
    assert abs(np.sqrt(np.mean(x*x))-.3)<.01


@pytest.mark.parametrize('time,sigma',[(float('nan'),.1),(1.,-.1),(-1.,.1)])
def test_bad_noise_parameters(time,sigma):
    with pytest.raises(ValueError):tick_noise(time,sigma)


def test_sensor_injection_changes_only_private_sample_and_is_idempotent():
    original=sample();raw=original.raw_site.copy()
    ctl=SimpleNamespace(ft_latest=original,normal=np.array([0.,0.,1.]))
    case=SimpleNamespace(extras=dict(normal_sensor_noise=dict(sigma_N=.3,seed=17)))
    normal_sensor_adapter(ctl,1.001,case)
    first=ctl.ft_latest
    assert np.allclose(first.corrected-original.corrected,[0,0,tick_noise(1.001,.3,17)],atol=1e-14)
    assert np.array_equal(original.raw_site,raw)
    assert first.t==original.t
    normal_sensor_adapter(ctl,1.001,case)
    assert ctl.ft_latest is first
    # A new actual physics sample replaces the corrupted sample between ticks.
    ctl.ft_latest=sample(1.001)
    normal_sensor_adapter(ctl,1.002,case)
    assert ctl._stage10_noise_source_time_s==1.001


def test_future_measurement_refused():
    ctl=SimpleNamespace(ft_latest=sample(2.),normal=np.array([0.,0.,1.]))
    with pytest.raises(ValueError,match='future'):
        normal_sensor_adapter(ctl,1.,SimpleNamespace(extras={}))


@pytest.mark.parametrize('speed,friction',[(0.,1.),(1.,-1.),(np.nan,1.),(1.,np.inf)])
def test_model_axis_factors_validated(speed,friction):
    with pytest.raises(ValueError):make_model_axis_sim(speed,friction)


@pytest.mark.parametrize('speed',[.5,1.,1.5,2.])
def test_speed_is_configured_before_home_controller_reset(speed):
    sim=make_model_axis_sim(speed)
    assert sim.data.time==0.
    assert sim.controller.circle.radius_m==.1
    assert sim.controller.circle.period_s==30./speed
    assert sim.controller.circle.force_amplitude_N==0.
    assert sim.oracle is not None


def test_mismatch_is_plant_only_and_prediction_frozen():
    sim=make_model_axis_sim(friction_multiplier=1.4)
    baseline=make_model_axis_sim()
    pair=sim.model.pair('tip_tabletop').id
    assert np.allclose(sim.model.pair_friction[pair],baseline.model.pair_friction[pair]*1.4)
    before=sim.model.pair_friction.copy()
    case=SimpleNamespace(force_calibration=1.,predictor_scale=1.05)
    pred=frozen_contact_predictor(sim,DirectSmoothWrench(),case,configured_rounds())
    assert np.array_equal(sim.model.pair_friction,before)
    assert np.array_equal(pred.model.pair_friction[pair],baseline.model.pair_friction[pair])
    assert pred.model.pair_solref[pair,0]==pytest.approx(.021)
    assert sim.model.pair_solref[pair,0]==pytest.approx(.020)


@pytest.mark.parametrize('factor',[.6,.8,1.2,1.4])
def test_native_virtual_stiffness_factor_has_fixed_time_and_frozen_predictor(factor):
    sim=make_model_axis_sim(normal_stiffness_multiplier=factor)
    baseline=make_model_axis_sim();pair=sim.model.pair('tip_tabletop').id
    assert sim.model.pair_solref[pair,0]==baseline.model.pair_solref[pair,0]
    assert sim.model.pair_solref[pair,1]==pytest.approx(1/np.sqrt(factor))
    # Native positive-solref formulas: b stays fixed; k ratio at same d is factor.
    assert (baseline.model.pair_solref[pair,1]/sim.model.pair_solref[pair,1])**2==pytest.approx(factor)
    before=sim.model.pair_solref.copy()
    pred=frozen_contact_predictor(sim,DirectSmoothWrench(),SimpleNamespace(predictor_scale=1.05),configured_rounds())
    assert np.array_equal(sim.model.pair_solref,before)
    assert np.allclose(pred.model.pair_solref[pair],[.021,1.])
