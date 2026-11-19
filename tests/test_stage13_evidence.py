"""Evidence must not turn inactive frames, labels or unrelated extrema into proof."""
import json
from pathlib import Path

import mujoco
import numpy as np
import pytest

from kuka_table_sim.stage13_evidence import active_samples,active_bouts,closest_H,stop_cause,port_readback


def test_active_mask_requires_actual_force_and_complete_inside_window():
    t=np.arange(7)*.00025;te=t+.00025
    F=np.zeros((7,3));F[1:6,0]=[0.,1e-7,2.,3.,4.]
    windows=[dict(time_s=.00025,end_s=.00125)]
    mask=active_samples(t,te,F,windows)
    np.testing.assert_array_equal(mask,[False,False,False,True,True,False,False])
    bouts=active_bouts(mask,t,te)
    assert len(bouts)==1 and bouts[0]['first_native_index']==3
    assert bouts[0]['native_stop_exclusive']==5 and bouts[0]['end_s']==.00125


def test_active_bouts_do_not_bridge_an_inactive_gap_or_append_an_endpoint():
    t=np.arange(5)*.00025;te=t+.00025;F=np.array([[1,0,0],[1,0,0],[0,0,0],[1,0,0],[0,0,0]])
    mask=active_samples(t,te,F,[dict(time_s=0.,end_s=.00125)])
    bouts=active_bouts(mask,t,te)
    assert [(x['first_native_index'],x['last_native_index']) for x in bouts]==[(0,1),(3,3)]
    assert sum(x['native_samples'] for x in bouts)==3
    assert not any(x['last_native_index']==4 for x in bouts)


def test_nonfinite_or_noncausal_native_samples_fail_instead_of_silently_excluded():
    with pytest.raises(ValueError,match='finite'):
        active_samples([0.],[.00025],[[np.nan,0.,0.]],[dict(time_s=0,end_s=1)])
    with pytest.raises(ValueError,match='clock'):
        active_samples([0.,0.],[.00025,.0005],np.ones((2,3)),[dict(time_s=0,end_s=1)])


def tick(time,bh,raw,mode='Track'):
    return dict(t_s=time,actual_balances_J=[1.,bh],raw_theta_J=[.015,raw],reserves_J=[0.,raw-.00115],
        theta_qp_J=[.015,.00115],mode=mode,reserve_order=1,reserve_age_s=.01)


def test_closest_margin_uses_one_same_time_tick_not_global_minimum_difference():
    ticks=[tick(0.,.003,.002),tick(.001,.002,.0005),tick(.002,.0018,.0017,'Yield')]
    best=closest_H(ticks)
    assert best['time_s']==0. and best['margin_J']==pytest.approx(.001)
    assert closest_H(ticks,None)['mode']=='Yield'
    assert closest_H([tick(0.,.003,.002,'Yield')]) is None


def test_nominal_search_failure_is_not_labeled_solved_QP_or_guard():
    attempts=[dict(time_s=1.,reason='proposal_rejected_stored_fallback',detail=dict(stage='nominal_reference',time_s=1.008,reason='circular reference requires uninterrupted contact after entry'))]
    events=[dict(kind='candidate_failure',time=1.,reason='qp_solved_rejected')]
    result=stop_cause(events,attempts,dict(end_time_s=2.,first_failure=None))
    assert result['category']=='SEARCH_nominal_contact_quality_domain'
    assert not result['proposal']['optimizer_evidence_present']
    assert result['proposal']['future_candidate_time_s']==1.008
    assert stop_cause([],[],dict(end_time_s=2.,first_failure='expired'))['category']=='halt_or_admission_failure'


def test_guard_requires_explicit_actual_event_instead_of_a_plot_crossing():
    result=stop_cause([],[],dict(end_time_s=2.,first_failure=None))
    assert result['category']=='observation_horizon'
    result=stop_cause([dict(kind='human_guard_brake',time=1.2)],[],dict(end_time_s=2.))
    assert result['category']=='H_guard' and result['time_s']==1.2


def test_independent_body_jacobian_check_rejects_animation_only_site_change(tmp_path):
    model=mujoco.MjModel.from_xml_string('''<mujoco><option timestep="0.00025"/>
      <worldbody><body name="prox" pos="0 0 .4"><joint axis="0 0 1"/>
      <geom type="capsule" fromto="0 0 0 .3 0 0" size=".03" mass="1"/>
      <body name="dist" pos=".3 0 0"><joint axis="0 1 0"/>
      <geom type="capsule" fromto="0 0 0 .2 0 0" size=".02" mass=".5"/>
      </body></body></worldbody></mujoco>''')
    data=mujoco.MjData(model);data.qpos[:]=[.2,.3];data.qvel[:]=[.4,-.2]
    mujoco.mj_forward(model,data);local=np.array([.12,.01,0.]);bid=model.body('prox').id
    point=data.xpos[bid]+data.xmat[bid].reshape(3,3)@local
    J=np.zeros((3,model.nv));mujoco.mj_jac(model,data,J,None,point,bid);F=np.array([2.,-.4,.1])
    arrays=dict(q=data.qpos[None,:].copy(),qvel=data.qvel[None,:].copy(),human_force=F[None,:],
        human_point=point[None,:],human_velocity=(J@data.qvel)[None,:],
        human_generalized_power=np.array([(J.T@F)@data.qvel]),jacobian_mapping_error=np.zeros(1))
    path=tmp_path/'model.mjb';mujoco.mj_saveModel(model,str(path),None)
    good=port_readback(path,arrays,dict(human_body='prox',human_local=local),[dict(body='prox',local=local)])
    assert good['passed'] and good['errors']['point_m']==0.
    wrong=port_readback(path,arrays,dict(human_body='dist',human_local=local),[dict(body='dist',local=local)])
    assert not wrong['passed'] and wrong['errors']['point_m']>.1
