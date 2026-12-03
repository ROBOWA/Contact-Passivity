"""Focused adapter checks, no robot/model/Executor or integration."""
import copy
import hashlib
import inspect
import json
from pathlib import Path
import numpy as np
import pytest
from kuka_table_sim import rss_stage1_comparison as m
from kuka_table_sim.revised_normal_ds import RevisedDS

C = json.loads(m.CONFIG.read_text())


@pytest.fixture(autouse=True)
def no_actual_robot_construction(monkeypatch):
    def forbidden(*args, **kwargs):
        raise AssertionError('pure adapter test attempted real model construction')
    monkeypatch.setattr(m.runtime, 'initial', forbidden)


def geometry():
    return dict(tick=0, x=np.array([.63, 0., .1587]), v=np.array([0., .008, -.00001]),
                delta=.0003, delta_dot=.00001, slip=np.array([0., .008, -.00001]),
                measured_force=np.array([0., -1.5, 10.]), valid=True)


def ready(d):
    d.state.update(contact=True, rho=1., blend_goal=1., blend_start=1., ramp_age=2.)
    return d


def test_legacy_runs_historical_function_and_original_contact_law():
    d = ready(m.LegacyOpenLoop(C)); g = geometry(); f = d.query(g)
    expected = 10.+1000.*(10./38000.-g['delta'])-400.*g['delta_dot']
    assert d.legacy_calls == 1
    assert f['Fn_inward'] == pytest.approx(expected, abs=1e-12)
    np.testing.assert_allclose(f['Fparallel'], 400.*(f['v_wipe']-np.array([0., .008, 0.])), atol=1e-13)
    assert np.array_equal(f['Fff'], np.zeros(3)) and f['model_ff'] == 0.
    assert 'rss_legacy_ds/ds_nominal.py' in inspect.getsourcefile(m.ds_nominal.nominal_wrench)


def test_shadow_estimates_and_targets_do_not_change_legacy_control():
    d = ready(m.LegacyOpenLoop(C)); g = geometry(); a = d.query(g)
    d.state.update(beta=5., delta_c=.0009, mu=1.2, ramp_age=0.)
    b = d.query(g)
    for key in ['Fn_inward', 'Fparallel', 'Fff']:
        np.testing.assert_array_equal(a[key], b[key])


def test_historical_acquisition_and_measured_load_blend():
    d = m.LegacyOpenLoop(C); g = geometry(); g.update(delta=-.002, x=np.array([.63, 0., .161]))
    g['measured_force'] = np.zeros(3); f = d.query(g)
    expected = 400.*(.0015+.0025*np.tanh(1.)-g['delta_dot'])
    assert f['Fn_inward'] == pytest.approx(expected)
    assert d.applied_legacy_blend == 0.


def test_capsule_all_four_files_have_exact_historical_hash():
    p = json.loads((m.DOC/'BASELINE_PROVENANCE.json').read_text())
    for name, r in p['historical_files_byte_identical'].items():
        assert hashlib.sha256((Path(m.__file__).parent/'rss_legacy_ds'/name).read_bytes()).hexdigest() == r['sha256']


def test_fifty_percent_is_exact_original_revised_query():
    a, b = ready(m.GainDS(C, .5)), ready(RevisedDS(C))
    x, y = a.query(geometry()), b.query(geometry())
    for k in x:
        np.testing.assert_equal(x[k], y[k])


@pytest.mark.parametrize('gain', [0., .5, 1.])
def test_gain_only_changes_feedforward_scalar(gain):
    d = ready(m.GainDS(C, gain)); g = geometry(); f = d.query(g)
    ell = f['v_wipe']/np.linalg.norm(f['v_wipe'])
    measured_tangent = g['measured_force'].copy(); measured_tangent[2] = 0.
    expected = gain*f['a_T']*f['chi']*max(-ell@measured_tangent, 0.)*ell
    np.testing.assert_allclose(f['Fff'], expected, atol=1e-14, rtol=0)
    np.testing.assert_allclose(f['Fparallel'], 400.*(f['psi']*f['v_wipe']-np.array([0., .008, 0.]))+expected, atol=1e-13)


def test_full_gain_reverse_and_air_remain_disabled():
    d = ready(m.GainDS(C, 1.)); g = geometry(); g['v'][1] = -.008
    assert np.array_equal(d.query(g)['Fff'], np.zeros(3))
    g['delta'] = -.001
    assert d.query(g)['model_ff'] == 0.


def test_native_compressed_logger_no_duplicate_csv(tmp_path, monkeypatch):
    monkeypatch.setattr(m, 'ACTIVE', m.GainDS(C, 0.))
    (tmp_path/'native').mkdir(); log = m.CompressedLogs(tmp_path)
    log.append(dict(tick=0, x=np.array([1., 2., 3.]))); log.close()
    man = json.loads((tmp_path/'native/manifest.json').read_text())
    assert man['rows'] == 1 and not (tmp_path/'command.csv').exists()
    with np.load(tmp_path/man['chunks'][0]['path'], allow_pickle=False) as z:
        np.testing.assert_array_equal(z['x'], [[1., 2., 3.]])
