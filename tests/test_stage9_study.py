"""Opt-in constant-reference wiring; the actual mission is separately replayed."""
from dataclasses import replace
from types import SimpleNamespace
import numpy as np
import pytest

from kuka_table_sim.stage9_study import RoundsConfig, make_episode
from kuka_table_sim.stage8_circle import make_enlarged_sim
from kuka_table_sim.force_control import SLIDE
from kuka_table_sim.recover_reference import C2ForceRamp
from kuka_table_sim import stage9_study
from kuka_table_sim.spring_hand import QuinticAnchor, SmoothHandAnchor


def test_constant_reference_is_configured_before_motion_and_legacy_unchanged():
    old=make_enlarged_sim(5.)
    new=make_enlarged_sim(5.,force_amplitude_N=0.)
    assert old.controller.circle.force_amplitude_N==.3
    c=new.controller
    assert c.circle.radius_m==.1 and c.circle.period_s==30.
    assert c.circle.force_amplitude_N==0.
    q=new.data.qpos.copy()
    c.circle_start=0.;c.phase=SLIDE
    for t in np.linspace(0,90,31):assert c._force_desired(t)==10.
    np.testing.assert_array_equal(q,new.data.qpos)
    np.testing.assert_array_equal(old.controller.legacy_origin,c.legacy_origin)


def test_recovery_force_has_zero_endpoint_derivatives_then_exact_constant():
    ref=SimpleNamespace(t0=2.,sample=lambda t:SimpleNamespace(phase=.3*t,phase_rate=.3,phase_accel=0.))
    ramp=C2ForceRamp(ref,10.,0.,1.2,1.013)
    np.testing.assert_allclose(ramp.sample(2.),[1.013,0.,0.],atol=1e-13)
    np.testing.assert_allclose(ramp.sample(3.2-1e-9),[10.,0.,0.],atol=1e-6)
    for t in (3.2,4.,8.):assert ramp.sample(t)==(10.,0.,0.)


def test_new_scenario_has_full_real_initial_H_and_only_expanded_upper_E_capacity():
    cfg=RoundsConfig()
    assert (cfg.b_E0_J,cfg.b_E_cap_J)==(3.,8.)
    assert cfg.B_H0_J==cfg.H_cap_J==cfg.B_target_J==.008
    assert cfg.no_contact_dwell_s==.3 and cfg.transfer_rate_J_s==.003
    assert cfg.Track_force_low_N==6. and cfg.force_amplitude_N==0.


def test_primary_revision_is_installed_before_onset_not_retroactive(monkeypatch):
    sim=SimpleNamespace(data=SimpleNamespace(time=12.),timing=SimpleNamespace(control_period=.001))
    anchor=QuinticAnchor(np.array([1.,2.,3.]),np.array([1.,2.,3.]),12.,.4)
    hand=SmoothHandAnchor(anchor,24.,3.,start=12.,ramp=.1,hold=.4)
    monkeypatch.setattr(stage9_study,'legacy_episode',lambda *a:(hand,dict(name='medium',time_s=12.,end_s=12.6)))
    revised,record=make_episode(sim,'medium',RoundsConfig(medium_strength_scale=1.))
    assert revised.start==pytest.approx(12.001)
    assert revised.window(12.)[0]==0 and revised.window(12.001)[0]==0
    assert record['installed_s']<record['time_s']
    assert record['end_s']==pytest.approx(12.601)
    np.testing.assert_array_equal(revised.K0,hand.K0)
    np.testing.assert_array_equal(revised.D0,hand.D0)


def test_extended_stop_family_changes_no_law_gains_limits_banks_or_inputs():
    from dataclasses import asdict
    from kuka_table_sim.stage9_study import configured_rounds
    old=configured_rounds(brake_duration_profile='legacy')
    new=configured_rounds(brake_duration_profile='extended')
    a,b=asdict(old),asdict(new)
    assert a.pop('brake_durations_s')==(.08,.12,.16,.24,.32)
    assert b.pop('brake_durations_s')==(.08,.12,.16,.24,.32,.40,.48,.64)
    assert a==b and old.brake_strategy==new.brake_strategy=='yield_damping'
    with pytest.raises(ValueError):configured_rounds(brake_duration_profile='other')


def test_requested_scenario_has_only_gated_rounds_and_legacy_followup_is_explicit():
    from kuka_table_sim.stage9_study import configured_rounds
    new=configured_rounds()
    assert new.include_yield_followup is False
    legacy=configured_rounds(include_yield_followup=True)
    assert legacy.include_yield_followup is True
    assert new.B_H0_J==legacy.B_H0_J==.008
    assert new.b_E0_J==legacy.b_E0_J==3.
    assert new.brake_durations_s==legacy.brake_durations_s
    # Raw historical config documents omit this field and retain old inputs.
    assert RoundsConfig().include_yield_followup is True
