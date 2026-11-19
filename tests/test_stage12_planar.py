"""Tensor-projected known hand: force, smooth derivative and input identity."""
from types import SimpleNamespace

import mujoco
import numpy as np
import pytest

from kuka_table_sim.demo_hands import CompositeHand
from kuka_table_sim.spring_hand import QuinticAnchor, SmoothHandAnchor, power_rate_and_torque_gradient
from kuka_table_sim.stage12_planar import (
    make_episode, planar_projector, select_direction, table_plane,
)


@pytest.mark.parametrize('normal',[(0.,0.,1.),(.2,-.4,1.)])
def test_projected_actual_force_stays_planar_despite_normal_robot_motion(normal):
    n,P=planar_projector(normal)
    anchor=QuinticAnchor(np.array([.1,.2,.3]),np.array([.12,.18,.34]),.1,1.2)
    hand=SmoothHandAnchor(anchor,120*P,15*P,start=.1,ramp=.2,hold=.8)
    np.testing.assert_allclose(P@P,P,atol=3e-16,rtol=0)
    np.testing.assert_allclose(P@P.T,P,atol=3e-16,rtol=0)
    assert np.linalg.eigvalsh(hand.K0).min()>-1e-12
    assert np.linalg.matrix_rank(hand.K0,tol=1e-10)==2
    point=np.array([-.07,.08,.12])+2*n
    velocity=np.array([.04,-.03,.02])+3*n
    for t in (0.,.1,.15,.4,.9,1.15,1.3,1.4):
        sample=hand.sample(t,point,velocity)
        assert abs(sample.force@n)<1e-12
        np.testing.assert_allclose(sample.force,
            P@(sample.activity*(120*(sample.anchor.position-point)+15*(sample.anchor.velocity-velocity))),
            atol=1e-13,rtol=0)
        np.testing.assert_allclose(sample.K_dot@n,0,atol=1e-12)
        np.testing.assert_allclose(sample.D_dot@n,0,atol=1e-12)
    # Merely using a horizontal stationary anchor would not remove this force.
    if np.array_equal(n,np.array([0.,0.,1.])):
        unprojected=SmoothHandAnchor(anchor,120.,15.,start=.1,ramp=.2,hold=.8)
        assert abs(unprojected.sample(.4,point,velocity).force@n)>1.


@pytest.mark.parametrize('t',[.15,.55,1.15])
def test_planar_smooth_power_derivative_and_tau_gradient_match_finite_differences(t):
    n,P=planar_projector((.2,-.4,1.))
    hand=SmoothHandAnchor(QuinticAnchor([.1,.3,.5],[.15,.25,.45],.1,1.2),
        120*P,15*P,start=.1,ramp=.2,hold=.8)
    point=np.array([.11,.28,.49]);v=np.array([.03,-.05,.02])
    a0=np.array([.12,-.2,.35]);A=np.array([[.3,-.2],[.1,.25],[-.15,.2]])
    tau=np.array([.7,-.9]);acc=a0+A@tau
    sample=hand.sample(t,point,v)
    row=power_rate_and_torque_gradient(sample,v,a0,A,tau)
    eps=1e-6
    plus=hand.sample(t+eps,point+eps*v+.5*eps**2*acc,v+eps*acc)
    minus=hand.sample(t-eps,point-eps*v+.5*eps**2*acc,v-eps*acc)
    numeric=(plus.p_H-minus.p_H)/(2*eps)
    assert row['dp_H_dt']==pytest.approx(numeric,abs=3e-9)
    assert abs(row['force_rate']@n)<1e-12
    fd=[]
    for j in range(len(tau)):
        delta=np.eye(len(tau))[j]*eps
        r1=power_rate_and_torque_gradient(sample,v,a0,A,tau+delta)['dp_H_dt']
        r0=power_rate_and_torque_gradient(sample,v,a0,A,tau-delta)['dp_H_dt']
        fd.append((r1-r0)/(2*eps))
    np.testing.assert_allclose(row['gradient_tau'],fd,atol=1e-9,rtol=0)


def test_active_zero_power_is_not_inactive_and_projection_survives_program_roundtrip():
    n,P=planar_projector((.2,-.4,1.))
    hand=SmoothHandAnchor(QuinticAnchor([0,0,0],[.01,.02,.03],.1,1.2),
        120*P,15*P,start=.1,ramp=.2,hold=.8,body='link4',local=(.003,.036,.112))
    original=CompositeHand((hand,));restored=CompositeHand.from_dict(original.to_dict())
    assert restored.fingerprint()==original.fingerprint()
    assert restored.contact_active(.1) # inclusive scheduled window; force is0
    anchor=hand.anchor_fn(.5)
    zero=restored.sample(.5,anchor.position,anchor.velocity)
    assert zero.active and zero.p_H==0 and np.array_equal(zero.force,np.zeros(3))
    sample=restored.sample(.5,[.03,-.02,.2],[.2,.1,-.3])
    np.testing.assert_array_equal(sample.force,original.sample(.5,[.03,-.02,.2],[.2,.1,-.3]).force)
    assert abs(sample.force@n)<1e-12
    other_n,other_P=planar_projector((.3,-.4,1.))
    other=SmoothHandAnchor(hand.anchor_fn,120*other_P,15*other_P,start=.1,ramp=.2,hold=.8,body=hand.body,local=hand.local)
    assert CompositeHand((other,)).fingerprint()!=original.fingerprint()
    moved=SmoothHandAnchor(hand.anchor_fn,120*P,15*P,start=.1,ramp=.2,hold=.8,body=hand.body,local=(.004,.036,.112))
    assert CompositeHand((moved,)).fingerprint()!=original.fingerprint()


def test_opposition_is_flipped_only_by_explicit_inward_flag():
    _,P=planar_projector((0,0,1))
    args=dict(velocity=np.array([1.,0.,.3]),tangent=np.array([0.,1.,0.]),
              radial=np.array([1.,0.,0.]),outward=np.array([-1.,0.,0.]))
    opposing,record=select_direction('opposition',P,**args)
    np.testing.assert_array_equal(opposing,[-1.,0.,0.])
    assert not record['flipped_to_inward'] and opposing@args['velocity']<0
    inward,record=select_direction('opposition',P,inward_preference=True,**args)
    np.testing.assert_array_equal(inward,[1.,0.,0.])
    assert record['flipped_to_inward'] and inward@args['velocity']>0
    np.testing.assert_array_equal(record['projected_requested_direction_world'],opposing)
    with pytest.raises(ValueError,match='projected direction'):
        select_direction('world',P,world=(0,0,1),**args)


def toy_sim(movable_table=False):
    table=("<body name='table' pos='0 0 -.2'><joint type='hinge'/><geom name='tabletop' type='box' size='1 1 .1'/></body>"
           if movable_table else "<geom name='tabletop' type='box' size='1 1 .1' pos='0 0 -.2' euler='20 10 5'/>")
    model=mujoco.MjModel.from_xml_string(f"<mujoco><worldbody>{table}<body name='link4' pos='0 0 .5'><joint type='hinge'/><geom type='sphere' size='.1' pos='0 0 .1'/><site name='tcp' pos='0 0 .3'/></body></worldbody></mujoco>")
    data=mujoco.MjData(model);mujoco.mj_forward(model,data)
    return SimpleNamespace(model=model,data=data,timing=SimpleNamespace(control_period=.001),
        controller=SimpleNamespace(circle_phase=.7,circle=SimpleNamespace(orientation_rad=0.)))


def test_factory_uses_actual_table_orientation_and_records_exact_existing_episode_API():
    sim=toy_sim();cfg=SimpleNamespace(human_body='link4',human_local=(0,.04,.12),
        human_surface_normal_local=(0,1,0),planar_direction_policy='prior_strong',
        planar_K_N_m=120.,planar_D_Ns_m=15.)
    hand,record=make_episode(sim,'strong',cfg)
    n=np.asarray(record['table_normal_world']);P=np.asarray(record['planar_projection_world'])
    np.testing.assert_allclose(n,sim.data.geom_xmat[sim.model.geom('tabletop').id].reshape(3,3)[:,2],atol=2e-16,rtol=0)
    np.testing.assert_allclose(hand.K0,120*P,atol=0,rtol=0)
    np.testing.assert_allclose(hand.D0,15*P,atol=0,rtol=0)
    assert record['time_s']==.001 and record['end_s']==pytest.approx(1.301)
    assert record['anchor_kind']=='quintic' and record['anchor_duration_s']==1.3
    assert len(record['plane_provenance_sha256'])==64 and record['name']=='strong'
    np.testing.assert_allclose(record['initial_offset_direction_world']@n,0,atol=1e-15)
    restored=CompositeHand.from_dict(CompositeHand((hand,)).to_dict())
    assert restored.fingerprint()==CompositeHand((hand,)).fingerprint()
    with pytest.raises(ValueError,match='fixed stationary table'):
        sim=toy_sim(True);table_plane(sim.model,sim.data)
