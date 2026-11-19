"""Active-only native-index schedules and true-point arrow semantics."""
from types import SimpleNamespace

import numpy as np
import pytest

from kuka_table_sim.stage13_evidence import active_samples
from kuka_table_sim.stage13_video import active_schedule,exact_frame,force_arrow_points,selected_preview_frames,compile_video,held_window_curve


def test_schedule_never_encodes_inactive_gap_zero_endpoint_or_unexecuted_step():
    t=np.arange(10000)*.00025;end=t+.00025;F=np.zeros((len(t),3))
    F[(t>.3)&(t<1.3),0]=2.
    F[(t>.75)&(t<.8)]=0. # real nonzero-force gap inside the declared window
    inputs=[dict(time_s=.3,end_s=1.3)]
    mask=active_samples(t,end,F,inputs,tolerance_N=1e-6)
    bouts=active_schedule(mask,t,end,fps=20,playback_rate=.25)
    assert len(bouts)==2
    selected=np.concatenate([b['sampled_indices'] for b in bouts])
    assert mask[selected].all() and np.all(np.linalg.norm(F[selected],axis=1)>1e-6)
    assert np.all(t[selected]>.3) and np.all(end[selected]<=1.3+1e-10)
    assert not np.any((t[selected]>.75)&(t[selected]<.8))
    assert len(selected)==len(np.unique(selected))
    for bout in bouts:
        ids=bout['sampled_indices'];assert np.all(np.diff(ids)==50)
        assert ids[0]==bout['first_native_index']
        assert ids[-1]<=bout['last_native_index']


def test_partial_failed_prefix_has_only_complete_recorded_active_samples():
    t=np.arange(80)*.00025+61.;te=t+.00025;F=np.tile([1.,0.,0.],(len(t),1))
    mask=active_samples(t,te,F,[dict(time_s=60.,end_s=62.)],tolerance_N=.001)
    bouts=active_schedule(mask,t,te)
    ids=bouts[0]['sampled_indices']
    assert ids.tolist()==[0,50]
    assert all(te[i]<=te[-1] for i in ids)
    assert bouts[0]['source_end_s']==te[-1]
    assert active_schedule(np.zeros_like(mask),t,te)==[]


def test_nonuniform_clock_and_non_native_stride_rejected():
    t=np.array([0.,.00025,.0006]);te=t+.00025
    with pytest.raises(ValueError,match='uniform'):active_schedule(np.ones(3,bool),t,te)
    t=np.arange(100)*.00025
    with pytest.raises(ValueError,match='integer native-step'):active_schedule(np.ones(100,bool),t,t+.00025,playback_rate=.251)


def test_exact_frame_does_not_resample_a_validated_native_index():
    t=np.array([.3,.30025,.3005]);q=np.arange(21).reshape(3,7);z=np.zeros(3)
    arrays=dict(q=q,task_force=np.tile([0.,0.,10.],(3,1)),human_force=np.tile([1.,0.,0.],(3,1)),
        human_point=np.tile([.1,.2,.3],(3,1)),p_H=z,E_c=np.ones(3)*3,E_c_start=np.array([3.,2.9,2.8]),
        B_H=np.ones(3)*.007,B_H_start=np.array([.008,.0079,.0078]))
    run=SimpleNamespace(a=arrays,t=t,tick=lambda _:dict(mode='Track',qp_status='solved_nominal',qp_delta_peak_Nm=0.))
    frame=exact_frame(run,1)
    assert frame['index']==1 and frame['t']==t[1] and np.array_equal(frame['q'],q[1])
    assert frame['Ec']==2.9 and frame['BH']==.0079


@pytest.mark.parametrize('force',[[2.,0.,0.],[-2.,0.,0.],[.1,.2,0.]])
def test_arrow_attaches_to_true_point_without_sign_flip(force):
    point=np.array([.1,.2,.3]);F=np.asarray(force);normal=np.array([1.,0.,0.])
    a,b=force_arrow_points(point,F,normal);delta=b-a
    assert np.array_equal(a,point) or np.array_equal(b,point)
    np.testing.assert_allclose(np.cross(delta,F),0.,atol=1e-15)
    assert delta@F>0 and np.linalg.norm(delta)<=.15+1e-15
    if F@normal<0:np.testing.assert_array_equal(b,point)
    else:np.testing.assert_array_equal(a,point)


def test_encoded_case_previews_cover_first_middle_last_without_extra_endpoint():
    shots=[dict(compiled_frame_start=0,compiled_frame_stop=10),
           dict(compiled_frame_start=10,compiled_frame_stop=15)]
    assert selected_preview_frames(shots,15)==[0,4,9,10,12,14]
    with pytest.raises(ValueError):selected_preview_frames([dict(compiled_frame_start=1,compiled_frame_stop=1)],2)


def test_empty_or_unexecuted_case_never_creates_dummy_video(tmp_path):
    import json
    plan=tmp_path/'plan.json';plan.write_text(json.dumps(dict(cases=[dict(case_id='EMPTY',run_path=str(tmp_path/'missing'))])))
    target=tmp_path/'final.mp4'
    with pytest.raises(ValueError,match='no genuinely executed active'):compile_video(plan,target,work_dir=tmp_path/'owned_temp')
    assert not target.exists()


def test_threshold_window_uses_known_past_packet_not_future_or_interpolation():
    t,y=held_window_curve([1.,1.01,1.02],[2.,4.,6.],1.005,1.015)
    np.testing.assert_array_equal(t,[1.005,1.01,1.015])
    np.testing.assert_array_equal(y,[2.,4.,4.])
    # The raw threshold remains visible even when no packet arrives inside a
    # very short active bout; it is the already recorded held packet.
    t,y=held_window_curve([1.,1.01],[2.,4.],1.005,1.006)
    np.testing.assert_array_equal(t,[1.005,1.006]);np.testing.assert_array_equal(y,[2.,2.])
