"""Hand-calculated projection / fixed clock checks, no physics imports."""
import numpy as np
from scripts.analyze_rss_stage1_comparison import velocity_scores, mask_ticks, first_hold


def test_signed_field_projection_keeps_reverse_and_radial_components():
    wipe = np.array([[.006, .008, 0.], [.006, .008, 0.]])
    v = np.array([[.01, 0., 4.], [-.01, 0., -4.]])
    signed, desired, error, vector, ell = velocity_scores(v, wipe)
    np.testing.assert_allclose(signed, [.006, -.006], atol=1e-17)
    np.testing.assert_allclose(desired, [.01, .01], atol=1e-17)
    np.testing.assert_allclose(error, [-.004, -.016], atol=1e-17)
    np.testing.assert_allclose(vector, np.sqrt([.004**2+.008**2, .016**2+.008**2]))


def test_halfopen_windows_use_counts_not_timestamp_difference():
    tick = np.array([13999, 14000, 79999, 80000, 95999, 96000])
    np.testing.assert_array_equal(mask_ticks(tick, 3.5, 24.), [False, True, True, True, True, False])
    np.testing.assert_array_equal(mask_ticks(tick, 20., 24.), [False, False, False, True, True, False])
    assert np.sum(mask_ticks(np.arange(96000), 20., 24.)) == 16000


def test_force_hold_exact_end_and_invalid_run_reset():
    good = np.ones(2001, bool); good[0] = False
    assert first_hold(good) == {'entry_s': .00025, 'confirmation_END_s': .50025}
    good[1000] = False
    assert first_hold(good) is None
