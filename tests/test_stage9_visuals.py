"""Display uses the complete admitted known contact program, not zero power."""
import json
from types import SimpleNamespace

import pytest

from kuka_table_sim import stage9_visuals
from kuka_table_sim.stage9_visuals import current_round_state,playback_label


def fake_run(tmp_path):
    (tmp_path/'inputs.json').write_text(json.dumps([dict(name='strong',time_s=1.,end_s=2.)]))
    (tmp_path/'entry_Yield.json').write_text(json.dumps(dict(actual_program=dict(episodes=[dict(start=2.5,ramp=.15,hold=.45)]))))
    return SimpleNamespace(root=tmp_path,start=0.,tick=lambda _: {})


def test_secondary_known_contact_resets_displayed_dwell_without_force_inference(tmp_path):
    run=fake_run(tmp_path)
    state=current_round_state(run,2.6)
    assert state['quiet_s']==0.
    assert state['label']=='bounded Yield follow-up: known human window ACTIVE'
    # Inclusive scheduled window ends3.25; independent sample clears.25ms later.
    assert abs(current_round_state(run,3.35)['quiet_s']-.09975)<1e-12


def test_runtime_actual_dwell_takes_precedence_over_input_timestamp_summary(tmp_path):
    run=fake_run(tmp_path);run.tick=lambda _:dict(no_contact_duration_s=.12)
    assert current_round_state(run,3.35)['quiet_s']==.12


def test_paid_total_does_not_show_future_payments(tmp_path):
    run=fake_run(tmp_path)
    (tmp_path/'transfers.json').write_text(json.dumps([dict(time_s=2.4,delta_J=.00003),dict(time_s=4.,delta_J=.00003)]))
    s=current_round_state(run,3.35)
    assert s['payments']==1 and s['paid_J']==.00003


def test_secondary_activity_label_is_independent_of_runtime_zero_dwell_and_force(tmp_path):
    run=fake_run(tmp_path);run.tick=lambda _:dict(no_contact_duration_s=0.,p_H=0.)
    # The inclusive ramp endpoints are active even when their applied force is zero.
    for now in (2.5,3.25):
        state=current_round_state(run,now)
        assert state['quiet_s']==0.
        assert state['label']=='bounded Yield follow-up: known human window ACTIVE'


def test_named_round_label_remains_distinct_from_bounded_yield_followup(tmp_path):
    run=fake_run(tmp_path)
    assert current_round_state(run,1.5)['label']=='strong: known human window ACTIVE'


def test_default_render_forwards_unchanged_native_full_interval(monkeypatch,tmp_path):
    calls=[];original=stage9_visuals.visuals.Layout
    def fake(results,out,**kwargs):
        calls.append((results,kwargs,stage9_visuals.visuals.Layout))
        return dict(marker='recorded')
    monkeypatch.setattr(stage9_visuals.visuals,'render_video',fake)
    result=stage9_visuals.render('saved-run',tmp_path/'movie.mp4')
    assert calls==[('saved-run',dict(fps=20,backend='native',start=None,end=None,playback_rate=1.),stage9_visuals.RoundLayout)]
    assert stage9_visuals.visuals.Layout is original
    assert result['playback_annotation']=='CONTIGUOUS PLAYBACK 1x'


def test_slow_window_forwards_exact_absolute_times_without_reset(monkeypatch,tmp_path):
    calls=[]
    def fake(results,out,**kwargs):calls.append(kwargs);return dict(marker='recorded')
    monkeypatch.setattr(stage9_visuals.visuals,'render_video',fake)
    result=stage9_visuals.render('same-saved-run',tmp_path/'slow.mp4',start=57.1,end=58.2,playback_rate=.25)
    assert calls==[dict(fps=20,backend='native',start=57.1,end=58.2,playback_rate=.25)]
    assert result['requested_recorded_interval_s']==[57.1,58.2]
    assert result['playback_annotation']=='CONTIGUOUS SLOW PLAYBACK 0.25x'


def test_renderer_failure_restores_global_layout(monkeypatch,tmp_path):
    original=stage9_visuals.visuals.Layout
    def fake(*args,**kwargs):raise ValueError('outside saved prefix')
    monkeypatch.setattr(stage9_visuals.visuals,'render_video',fake)
    with pytest.raises(ValueError,match='outside saved prefix'):
        stage9_visuals.render('same-saved-run',tmp_path/'bad.mp4',start=999.)
    assert stage9_visuals.visuals.Layout is original
    assert not (tmp_path/'bad.json').exists()


@pytest.mark.parametrize('value',[0.,-1.,float('nan')])
def test_invalid_playback_rate_is_not_mislabeled(value):
    with pytest.raises(ValueError):playback_label(value)
