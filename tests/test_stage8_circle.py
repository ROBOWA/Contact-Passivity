import numpy as np
import pytest

from kuka_table_sim.circular_reference import CircleConfig, circle_phase, circular_offset
from kuka_table_sim.stage8_circle import (enlarged_circle, make_enlarged_sim,
    phase_aligned_offset, tool_footprint_margin, TOOL_COLLISION_GEOMS, footprint_geom_order,
    _elapsed_for_phase)


def test_enlarged_radius_preserves_speed_and_legacy_default():
    old, new = CircleConfig(), enlarged_circle()
    assert old.radius_m == .02 and old.period_s == 6.
    assert new.radius_m == .025 and new.period_s == 7.5
    assert new.radius_m/new.period_s == pytest.approx(old.radius_m/old.period_s)
    with pytest.raises(ValueError): enlarged_circle(1.)


def test_centered_entry_is_c2_without_moving_physical_state():
    sim = make_enlarged_sim(); c = sim.controller
    q = sim.data.qpos.copy(); v = sim.data.qvel.copy()
    p, vel, acc = c._tangential_reference(0.)
    np.testing.assert_allclose(c.x_ref+p, c.legacy_origin, atol=1e-15)
    np.testing.assert_array_equal(vel, np.zeros(3)); np.testing.assert_array_equal(acc, np.zeros(3))
    p, vel, acc = c._tangential_reference(c.entry_shift_s)
    np.testing.assert_array_equal(p, np.zeros(3)); np.testing.assert_array_equal(vel, np.zeros(3))
    np.testing.assert_array_equal(acc, np.zeros(3))
    np.testing.assert_array_equal(sim.data.qpos, q); np.testing.assert_array_equal(sim.data.qvel, v)
    np.testing.assert_allclose(c.x_ref-np.array([.025,0,0]), c.legacy_origin-np.array([.02,0,0]), atol=1e-15)
    eps = 1e-5
    for t in [.1, .8, 1.8]:
        pm, vm, _ = c._tangential_reference(t-eps)
        pp, vp, _ = c._tangential_reference(t+eps)
        _, vv, aa = c._tangential_reference(t)
        np.testing.assert_allclose((pp-pm)/(2*eps), vv, atol=1e-10)
        np.testing.assert_allclose((vp-vm)/(2*eps), aa, atol=1e-9)


def test_phase_alignment_uses_actual_phase_not_only_duration_scale():
    m = dict(old_entry_phase_rad=2.9, new_entry_phase_rad=2.9002,
             old_omega_rad_s=2*np.pi/6, new_omega_rad_s=2*np.pi/7.5)
    for old_offset in [12., 12.8, 13.6]:
        new_offset = phase_aligned_offset(m, old_offset)
        assert m['new_entry_phase_rad']+m['new_omega_rad_s']*new_offset == pytest.approx(
            m['old_entry_phase_rad']+m['old_omega_rad_s']*old_offset)


def test_whole_tool_footprint_uses_geom_support_and_table_frame():
    sim = make_enlarged_sim(); margins = tool_footprint_margin(sim.model, sim.data)
    assert margins.shape == (len(footprint_geom_order(sim.model)), 2)
    assert np.all(margins > 0)
    # For the sphere the exact 9mm support is subtracted in both table axes.
    g = sim.model.geom('tool_tip').id; table = sim.model.geom('tabletop').id
    R = sim.data.geom_xmat[table].reshape(3,3)
    local = R.T@(sim.data.geom_xpos[g]-sim.data.geom_xpos[table])
    expected = sim.model.geom_size[table,:2]-abs(local[:2])-.009
    np.testing.assert_allclose(margins[3], expected, atol=1e-15)
    # Checking the TCP alone would strictly overstate available edge clearance.
    assert np.all(margins[3] < sim.model.geom_size[table,:2]-abs(local[:2]))


def test_declared_center_shift_keeps_exact_100mm_radius_and_c2_physical_entry():
    shift = np.array([-.0336063531982613, 0.])
    sim = make_enlarged_sim(5., center_xy_shift_m=shift)
    c = sim.controller; q = sim.data.qpos.copy()
    assert c.circle.radius_m == .100 and c.circle.period_s == 30.
    np.testing.assert_allclose((c.x_ref-np.array([.100,0,0]))[:2],
        (c.legacy_origin-np.array([.020,0,0]))[:2]+shift, atol=1e-15)
    p, v, a = c._tangential_reference(0.)
    np.testing.assert_allclose(c.x_ref+p, c.legacy_origin, atol=1e-15)
    np.testing.assert_array_equal(v, np.zeros(3)); np.testing.assert_array_equal(a, np.zeros(3))
    np.testing.assert_array_equal(sim.data.qpos, q)
    with pytest.raises(ValueError): make_enlarged_sim(5., center_xy_shift_m=(0,))


def test_requested_phase_is_reached_by_clock_inverse_not_state_assignment():
    c = enlarged_circle(5.)
    for phase in [0., .001, .05, .105, 2.925869958, 7.8]:
        elapsed = _elapsed_for_phase(phase, c)
        assert circle_phase(elapsed, c)[0] == pytest.approx(phase, abs=1e-14)
    with pytest.raises(ValueError): _elapsed_for_phase(-1, c)
