"""Presentation must preserve raw banks, guard ordering and physical signs."""
from types import SimpleNamespace
import json

import numpy as np
import pytest

from kuka_table_sim import stage10_visuals as v


def test_chambers_use_available_E_and_separate_logged_thresholds():
    f=dict(Ec=4.,Emin=1.,BH=.008,row=dict(reserves_J=[.1,.001],raw_theta_J=[.115,.00115],theta_qp_J=[.09,.002]))
    cfg=dict(eta_E_J=.015,eta_H_J=.00015,b_E_cap_J=8.,H_cap_J=.008)
    s=v.chamber_state(f,cfg)
    assert np.array_equal(s['balance_J'],[3.,.008])
    assert np.array_equal(s['reserve_J'],[.1,.001])
    assert np.array_equal(s['switch_J'],[.115,.00115])
    assert np.array_equal(s['QP_J'],[.09,.002])
    assert s['switch_matches_R_plus_eta']
    assert np.allclose(s['usable_margin_J'],[2.885,.00685])


def test_unlogged_reserve_is_not_fabricated_by_subtracting_eta():
    f=dict(Ec=1.01,Emin=1.,BH=.001,row=dict(raw_theta_J=[.02,.002],theta_qp_J=[.03,.003]))
    s=v.chamber_state(f,dict(eta_E_J=.015,eta_H_J=.001,b_E_cap_J=8.,H_cap_J=.008))
    assert np.isnan(s['reserve_J']).all() and not s['switch_matches_R_plus_eta']
    assert np.all(s['usable_margin_J']<0)


def test_guard_uses_actual_tick_predecessor_and_raw_not_shaped():
    run=SimpleNamespace(tt=np.array([1.,1.001]),events=[dict(kind='controller_guard_terminal_latch',time=1.001,mode='Brake')],
        ticks=[dict(mode='Track',actual_balances_J=[.021,.008],raw_theta_J=[.02,.001],theta_qp_J=[.04,.002]),
            dict(mode='Brake',actual_balances_J=[.019,.008],raw_theta_J=[.02,.001],theta_qp_J=[.04,.002],reserves_J=[.005,0.],reserve_order=2,reserve_age_s=.003)])
    hit=v.guard_hits(run)[0]
    assert hit['inequality_hit'] and hit['previous_tick_mode']=='Track' and hit['current_tick_mode']=='Brake'
    assert hit['bank_J']==.019 and hit['switch_J']==.02 and hit['previous_margin_J']>0


def test_guard_without_actual_tick_is_rejected():
    run=SimpleNamespace(tt=np.array([1.]),events=[dict(kind='human_guard_brake',time=2.)],ticks=[{}])
    with pytest.raises(ValueError,match='no exact'):v.guard_hits(run)


def test_repeated_latched_E_condition_does_not_replace_actual_first_trigger():
    run=SimpleNamespace(tt=np.array([1.,1.001,1.002]),events=[dict(kind='controller_guard_terminal_latch',time=1.001),dict(kind='controller_guard_terminal_latch',time=1.002)],
        ticks=[dict(mode=mode,actual_balances_J=[bank,.008],raw_theta_J=[.02,.001],reserves_J=[.005,0.]) for mode,bank in [('Track',.021),('Brake',.019),('Brake',.018)]])
    hits=v.guard_hits(run)
    assert len(hits)==1 and hits[0]['time_s']==1.001 and hits[0]['previous_tick_mode']=='Track'


def test_task_speed_human_projection_and_output_power_are_distinct():
    run=SimpleNamespace(t=np.array([1.,1.00025]),tt=np.array([1.]),ticks=[dict(mode='Track',phase=0.)],config=dict(circle=dict(orientation_rad=0.)),
        a=dict(task_velocity=np.array([[0.,.02,0.],[0.,.02,0.]]),verified_tool_velocity=np.array([[0.,.021,0.],[0.,.021,0.]]),human_force=np.array([[1.,0.,0.],[0.,0.,0.]]),human_velocity=np.array([[.1,.2,0.],[.1,.2,0.]]),p_H=np.array([-.1,0.])))
    s=v.aligned_signals(run)
    assert np.array_equal(s['task_tangent_velocity_m_s'],[.02,.02])
    assert np.array_equal(s['TCP_tangent_velocity_m_s'],[.021,.021])
    assert s['human_velocity_along_force_m_s'][0]==.1
    assert np.isnan(s['human_velocity_along_force_m_s'][1])
    assert np.array_equal(s['human_force_dot_velocity_W'],[.1,0.])
    assert s['power_sign_closure_max_W']==0.


def test_suspended_task_reference_has_no_invented_task_tangent_speed():
    run=SimpleNamespace(t=np.array([1.]),tt=np.array([1.]),ticks=[dict(mode='Yield',phase=0.)],config={},
        a=dict(task_velocity=np.array([[0.,.02,0.]]),verified_tool_velocity=np.array([[0.,.021,0.]]),human_force=np.zeros((1,3)),human_velocity=np.ones((1,3)),p_H=np.zeros(1)))
    assert np.isnan(v.aligned_signals(run)['task_tangent_velocity_m_s'][0])


def test_wrapper_forwards_contiguous_slow_interval_and_restores_layout(monkeypatch,tmp_path):
    calls=[];original=v.base.Layout;original_offset=v.base.FORCE_ARROW_DISPLAY_OFFSET_M
    def fake(*args,**kwargs):calls.append(kwargs);raise ValueError('stop before rendering')
    monkeypatch.setattr(v.base,'render_video',fake)
    with pytest.raises(ValueError):v.render('recorded',tmp_path/'slow.mp4',start=57.,end=58.,playback_rate=.25)
    assert calls==[dict(fps=20,start=57.,end=58.,playback_rate=.25,backend='native')]
    assert v.base.Layout is original
    assert v.base.FORCE_ARROW_DISPLAY_OFFSET_M==original_offset


def shadow_fixture(tmp_path):
    actual=tmp_path/'actual';shadow=tmp_path/'shadow';actual.mkdir();shadow.mkdir()
    arrays=dict(plant=np.array([1.,.1,.2]),previous=np.zeros(7),energy=np.array(4.),B_H=np.array(.008),controller_blob=np.array([1,2,3],dtype=np.uint8))
    config=dict(circle=dict(radius_m=.1,period_s=30.,force_amplitude_N=0.),reference_origin_m=[.6,0.,.3],config=dict(lambda_E=200.,H_cap_J=.008))
    for root in (actual,shadow):np.savez(root/'initial.npz',**arrays);(root/'config.json').write_text(json.dumps(config))
    (actual/'shadow_match.json').write_text(json.dumps(dict(same_augmented_start=True,actual_start_snapshot_sha256='a'*64,shadow_start_snapshot_sha256='a'*64)))
    return actual,shadow,arrays,config


def test_shadow_requires_exact_start_arrays_and_complete_augmented_identity(tmp_path):
    actual,shadow,_,_=shadow_fixture(tmp_path)
    assert v.validate_shadow(actual,shadow)['same_control_coefficients']
    (actual/'shadow_match.json').unlink()
    with pytest.raises(ValueError,match='complete augmented'):v.validate_shadow(actual,shadow)


def test_no_ghost_or_shadow_comparison_from_only_same_phase(tmp_path):
    actual,shadow,arrays,_=shadow_fixture(tmp_path);arrays['plant'][1]+=1e-12;np.savez(shadow/'initial.npz',**arrays)
    with pytest.raises(ValueError,match='arrays differ'):v.validate_shadow(actual,shadow)


def test_changed_control_gain_cannot_be_labeled_matched_no_human(tmp_path):
    actual,shadow,_,config=shadow_fixture(tmp_path);config['config']['lambda_E']=201.;(shadow/'config.json').write_text(json.dumps(config))
    with pytest.raises(ValueError,match='control coefficients differ'):v.validate_shadow(actual,shadow)


def test_changed_circle_cannot_be_labeled_matched_no_human(tmp_path):
    actual,shadow,_,config=shadow_fixture(tmp_path);config['circle']['radius_m']=.11;(shadow/'config.json').write_text(json.dumps(config))
    with pytest.raises(ValueError,match='task geometry'):v.validate_shadow(actual,shadow)
