import json

import numpy as np
import pytest

from kuka_table_sim.continuous_demo_visuals import (
    RecordedDemo, applied_qp_delta, frame_schedule, left_indices, qp_deviation_source, project_xy_equal,
    display_force_vector, force_arrow_metadata,
)


def test_pose_sampling_uses_only_recorded_left_sample():
    t=np.array([12.,12.00025,12.0005])
    np.testing.assert_array_equal(left_indices(t,[12.,12.00024,12.00025,12.00049]),[0,0,1,1])
    with pytest.raises(ValueError):left_indices(t,[11.99])
    with pytest.raises(ValueError):left_indices([1.,1.],[1.])


def test_omitting_intervals_requires_explicit_digest_label():
    with pytest.raises(ValueError):frame_schedule(10.,12.,20,segments=[(10.,10.5),(11.,12.)])
    schedule=frame_schedule(10.,12.,20,segments=[(10.,10.5),(11.,12.)],segmented_digest=True)
    assert len(schedule)==30
    assert schedule[9][0]<10.5 and schedule[10]==(11.,1)
    with pytest.raises(ValueError):frame_schedule(10.,12.,20,segments=[(10.,11.),(10.5,12.)],segmented_digest=True)


def test_contiguous_slow_playback_changes_video_clock_not_recorded_time():
    normal=frame_schedule(24.,24.6,20)
    slow=frame_schedule(24.,24.6,20,playback_rate=.1)
    assert len(normal)==12 and len(slow)==120
    assert slow[0]==(24.,0)
    assert slow[1][0]==pytest.approx(24.005)
    assert slow[-1][0]==pytest.approx(24.595)
    assert all(segment==0 for _,segment in slow)
    native=24.+np.arange(2401)*.00025
    indices=left_indices(native,[t for t,_ in slow])
    assert np.all(native[indices]<=[t+1e-12 for t,_ in slow])
    assert np.max(np.array([t for t,_ in slow])-native[indices])<=.00025+1e-12


@pytest.mark.parametrize('rate',[0.,-1.,float('nan'),float('inf')])
def test_playback_rate_must_be_positive_and_finite(rate):
    with pytest.raises(ValueError):frame_schedule(24.,28.,20,playback_rate=rate)


def test_fast_and_digest_playback_keep_exact_requested_clock_spacing():
    fast=frame_schedule(24.,28.,20,playback_rate=2.)
    assert len(fast)==40
    assert fast[1][0]-fast[0][0]==pytest.approx(.1)
    digest=frame_schedule(24.,28.,20,segments=[(24.,24.6),(27.,27.108)],
                         segmented_digest=True,playback_rate=.1)
    assert len(digest)==142
    assert digest[120]==(27.,1)
    assert digest[-1][0]==pytest.approx(27.105)


def test_applied_qp_trace_excludes_rejected_or_brake_proposals():
    assert applied_qp_delta(dict(mode='Brake',qp={'delta_peak_Nm':.3}))==0.
    assert applied_qp_delta(dict(mode='Track',applied=False,qp_delta_peak_Nm=.3))==0.
    assert applied_qp_delta(dict(mode='Track',qp={'delta_peak_Nm':.2}))==.2
    assert applied_qp_delta(dict(mode='Recover',qp_status='solved_nominal'))==0.
    assert np.isnan(applied_qp_delta(dict(mode='Track')))


def test_pending_brake_keeps_committed_deviation_without_claiming_new_QP():
    row=dict(mode='Brake',pending_command=True,dispatched_phase='Delay',qp_delta_peak_Nm=.111,
             qp_status='not_run',qp={'delta_peak_Nm':.111})
    assert applied_qp_delta(row)==.111
    assert qp_deviation_source(row)=='queued_committed_no_new_QP'
    assert applied_qp_delta(dict(row,pending_command=False))==0.
    assert applied_qp_delta(dict(row,applied=False))==0.
    assert qp_deviation_source(dict(row,applied=False))=='not_applied'


def test_planar_inset_has_equal_physical_xy_scale_and_round_circle():
    origin=np.array([.5286,0.]);center=np.array(project_xy_equal(origin,origin,.0324))
    px=np.array(project_xy_equal(origin+[.02,0.],origin,.0324))
    py=np.array(project_xy_equal(origin+[0.,.02],origin,.0324))
    assert np.linalg.norm(px-center)==pytest.approx(np.linalg.norm(py-center),abs=1e-12)
    theta=np.linspace(0.,2*np.pi,101)
    radii=[np.linalg.norm(np.array(project_xy_equal(origin+.02*np.array([np.cos(t),np.sin(t)]),origin,.0324))-center) for t in theta]
    np.testing.assert_allclose(radii,np.full(101,radii[0]),atol=1e-12)
    with pytest.raises(ValueError):project_xy_equal(origin,origin,0.)


def test_force_display_uses_fixed_scale_upper_cap_and_no_minimum_length():
    meta=force_arrow_metadata()
    assert meta['force_arrow_scale_m_per_N']==.30
    assert meta['force_arrow_max_length_m']==.18
    assert meta['force_arrow_minimum_length_m']==0.
    assert meta['native_force_arrow_display_offset_m']==[0.,0.,.06]
    for force,length in [(0.,0.),(.04,.012),(.2,.06),(.4,.12),(1.,.18)]:
        np.testing.assert_allclose(display_force_vector([force,0.,0.]),[length,0.,0.],atol=1e-15)
    force=np.array([-.1,.2,-.3]);arrow=display_force_vector(force)
    np.testing.assert_allclose(arrow/np.linalg.norm(arrow),force/np.linalg.norm(force))


def test_prefix_and_same_time_start_ledger_semantics(tmp_path):
    t=np.array([12.,12.00025,12.0005])
    np.savez(tmp_path/'physical_log.npz',t=t,t_end=t+.00025,q=np.arange(21).reshape(3,7),
        E_c=np.array([2.,1.9,1.8]),E_c_start=np.array([2.1,2.,1.9]),b_E=np.array([1.,.9,.8]),
        B_H=np.array([.03,.02,.01]),B_H_start=np.array([.04,.03,.02]),
        task_force=np.zeros((3,3)),human_force=np.zeros((3,3)),p_H=np.zeros(3))
    (tmp_path/'ticks.json').write_text(json.dumps([dict(t_s=12.,mode='Yield')]))
    (tmp_path/'summary.json').write_text(json.dumps(dict(completed=False,first_failure='preserved_test_prefix')))
    run=RecordedDemo(tmp_path);frame=run.frame(12.00049)
    assert not run.completed
    assert frame['t']==12.00025 and frame['index']==1
    assert frame['Ec']==2. and frame['BH']==.03
    np.testing.assert_array_equal(frame['q'],np.arange(21).reshape(3,7)[1])
    with pytest.raises(ValueError):run.frame(run.end+.001)
    (tmp_path/'summary.json').write_text(json.dumps(dict(complete_continuous_pass=True)))
    assert RecordedDemo(tmp_path).completed
