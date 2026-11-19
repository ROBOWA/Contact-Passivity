"""Saved-data classifiers must not invent contact, QP application or H guards."""
import numpy as np
import pytest

from kuka_table_sim.stage12_evidence import contact_metrics,guard_records,actual_qp,rejection_records


def test_positive_contact_predicate_is_declared_and_native_duration_is_exact():
    t=2.+np.arange(6)*.00025;fn=np.array([0.,.0009,.001,.0011,2.,0.])
    r=contact_metrics(fn,np.ones(6,bool),t,t+.00025,.001)
    assert r['positive_native_samples']==2 and r['positive_duration_s']==.0005
    assert r['nonpositive_duration_s']==.001
    assert len(r['positive_intervals'])==1 and r['positive_intervals'][0]['start_s']==t[3]
    assert r['force_range_N']==[0.,2.]


def tick(t,mode='Track',bh=.002,raw=.00115):
    return dict(t_s=t,mode=mode,actual_balances_J=[1.,bh],raw_theta_J=[.02,raw],
        theta_qp_J=[.02,.001],reserves_J=[.005,raw-.00115],qp_allowed=mode=='Track')


def test_candidate_fallback_and_low_BH_in_Brake_never_invent_H_guard():
    ticks=[tick(1.),tick(1.001,'Brake',.0005)]
    events=[dict(kind='candidate_failure',time=1.001,reason='qp_solved_rejected')]
    assert guard_records(ticks,events)==[]


def test_actual_H_guard_records_same_time_raw_crossing_and_no_QP():
    ticks=[tick(1.,bh=.0012),tick(1.001,'Brake',bh=.00114)]
    r=guard_records(ticks,[dict(kind='human_guard_brake',time=1.001)])[0]
    assert r['pre_mode']=='Track' and r['dispatch_mode']=='Brake'
    assert r['inequality_hit'] and not r['QP_on_guard_tick']
    assert r['margin_J']==pytest.approx(-.00001)
    assert r['previous_margin_J']==pytest.approx(.00005)


def test_missing_QP_dispatch_field_is_not_assumed_to_prove_guard_priority():
    a,b=tick(1.,bh=.0012),tick(1.001,'Brake',bh=.00114);b.pop('qp_allowed')
    r=guard_records([a,b],[dict(kind='human_guard_brake',time=1.001)])[0]
    assert r['QP_on_guard_tick'] is True


def test_actual_QP_uses_post_limit_torque_not_hypothetical_or_pending():
    ticks=[dict(mode='Track',qp={'nominal_Nm':[1.,2.]},qp_delta_peak_Nm=.02),
        dict(mode='Track',pending_command=True,qp={'nominal_Nm':[0.,0.]},qp_delta_peak_Nm=5.)]
    tau=np.repeat(np.array([[1.02,2.],[5.,5.]]),4,axis=0)
    d,eligible,error=actual_qp(ticks,tau)
    np.testing.assert_allclose(d,[.02,0.]);np.testing.assert_array_equal(eligible,[True,False])
    assert error<1e-15


def test_reference_domain_failure_is_not_reported_as_solved_QP_rejection():
    rows=[dict(reason='proposal_rejected_stored_fallback',time_s=1.,detail=dict(
        stage='nominal_reference',time_s=1.005,reason='reference no longer applicable')),
        dict(reason='proposal_rejected_stored_fallback',time_s=2.,detail=dict(stage='candidate',
            time_s=2.005,reason='qp_solved_rejected',qp=dict(truth_reasons=['physical_prefix'],diagnostics=dict(level2_status='solved'))))]
    a,b=rejection_records(rows)
    assert a['category']=='nominal_reference_domain_failure' and not a['optimizer_evidence_present']
    assert b['category']=='solved_candidate_native_or_successor_rejection' and b['optimizer_level2_status']=='solved'


def test_video_and_plot_metadata_cannot_share_a_stem(tmp_path):
    from kuka_table_sim.stage12_visuals import validate_output_paths
    with pytest.raises(ValueError,match='distinct stems'):
        validate_output_paths(tmp_path/'run.mp4',tmp_path/'run.png')
    assert not list(tmp_path.iterdir())
    validate_output_paths(tmp_path/'run.mp4',tmp_path/'diagnostic.png')
