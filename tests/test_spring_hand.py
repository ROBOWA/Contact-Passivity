"""Known hand power signs and local sensitivities; no full-filter claim."""
import mujoco
import numpy as np
import pytest

from kuka_table_sim.holding import full_mass_matrix
from kuka_table_sim.scenarios import make_force_sim
from kuka_table_sim.spring_hand import (
    AnchorState, QuinticAnchor, SmoothHandAnchor, point_acceleration_affine,
    power_rate_and_torque_gradient,
)


def anchor(t):
    return AnchorState([.5+.02*t+.003*t*t, -.1+.01*t, .4-.002*t*t],
                       [.02+.006*t, .01, -.004*t], [.006, 0., -.004])


@pytest.mark.parametrize('t', [-1., 1., 3.4, 8.])
def test_inactive_hand_is_exact_zero(t):
    hand=SmoothHandAnchor(anchor, [80, 100, 120], [4, 5, 6],start=1.,ramp=.2,hold=2.)
    sample=hand.sample(t,[.45,0,.35],[.1,.2,.3])
    np.testing.assert_array_equal(sample.force,np.zeros(3))
    assert not sample.active and sample.branch=='inactive'
    result=power_rate_and_torque_gradient(sample,sample.point_velocity,np.ones(3),np.ones((3,7)),np.ones(7))
    assert result['p_H']==0 and result['dp_H_dt']==0
    np.testing.assert_array_equal(result['gradient_tau'],np.zeros(7))


def test_quintic_anchor_derivatives_and_c2_endpoints():
    move=QuinticAnchor(np.array([.4,0,.3]),np.array([.45,.02,.31]),start=1.,duration=.8)
    for t in [.9,1.,1.8,2.]:
        s=move(t)
        np.testing.assert_allclose(s.velocity,0,atol=1e-14)
        np.testing.assert_allclose(s.acceleration,0,atol=1e-13)
    eps=1e-5;t=1.37;s=move(t)
    np.testing.assert_allclose((move(t+eps).position-move(t-eps).position)/(2*eps),s.velocity,atol=1e-10)
    np.testing.assert_allclose((move(t+eps).velocity-move(t-eps).velocity)/(2*eps),s.acceleration,atol=1e-9)


@pytest.mark.parametrize('t',[1.08,1.6,3.31])
def test_smooth_hand_power_rate_matches_independent_time_perturbation(t):
    hand=SmoothHandAnchor(anchor,[80,100,120],[4,5,6],start=1.,ramp=.2,hold=2.)
    x=np.array([.48,-.03,.36]);v=np.array([.02,-.04,.01]);acc=np.array([-.1,.03,.02])
    sample=hand.sample(t,x,v);result=power_rate_and_torque_gradient(sample,v,acc,np.zeros((3,7)),np.zeros(7))
    eps=1e-6
    def power(dt):
        xx=x+v*dt+.5*acc*dt*dt;vv=v+acc*dt
        return -hand(t+dt,xx,vv) @ vv
    actual=(power(eps)-power(-eps))/(2*eps)
    assert result['dp_H_dt']==pytest.approx(actual,rel=2e-7,abs=1e-8)
    if sample.branch=='active_plateau':assert result['transition_rate_term']==0
    else:assert abs(result['transition_rate_term'])>1e-6


def _moving_state():
    sim=make_force_sim(record=False)
    sim.data.qvel[:]=[.12,-.08,.05,.04,-.02,.03,.01]
    mujoco.mj_forward(sim.model,sim.data)
    return sim


def test_non_ee_jacobian_derivative_matches_actual_body_pose_perturbation():
    sim=_moving_state();m,d=sim.model,sim.data;local=np.array([0.,.04,.12]);bid=m.body('link5').id
    affine=point_acceleration_affine(m,d,body='link5',local=local)
    assert np.linalg.norm(affine.point-d.site_xpos[m.site('tcp').id])>.05
    np.testing.assert_allclose(affine.point,d.xpos[bid]+d.xmat[bid].reshape(3,3)@local,atol=1e-14)
    def jac_at(dt):
        other=mujoco.MjData(m);other.qpos[:]=d.qpos;other.qvel[:]=d.qvel
        mujoco.mj_integratePos(m,other.qpos,other.qvel,dt);mujoco.mj_forward(m,other)
        p=other.xpos[bid]+other.xmat[bid].reshape(3,3)@local;j=np.zeros((3,m.nv));mujoco.mj_jac(m,other,j,None,p,bid)
        return j
    eps=1e-6
    np.testing.assert_allclose((jac_at(eps)-jac_at(-eps))@d.qvel/(2*eps),affine.Jdot_v,atol=1e-10,rtol=1e-7)


@pytest.mark.parametrize('t',[1.1,1.7,3.3])
def test_torque_sensitivity_matches_independent_frozen_force_perturbation(t):
    sim=_moving_state();m,d=sim.model,sim.data
    hand=SmoothHandAnchor(anchor,[80,100,120],[4,5,6],start=1.,ramp=.2,hold=2.)
    zero=point_acceleration_affine(m,d);sample=hand.sample(t,zero.point,zero.velocity)
    affine=point_acceleration_affine(m,d,human_force=sample.force)
    tau=np.array([.2,-.3,.1,.4,-.2,.05,.02]);terms=power_rate_and_torque_gradient(sample,affine.velocity,affine.ac0,affine.A,tau)
    M=full_mass_matrix(m,d)
    def independent(torque):
        qdd=np.linalg.solve(M,torque+affine.J.T@sample.force+d.qfrc_passive-d.qfrc_bias)
        ac=affine.J@qdd+affine.Jdot_v
        fdot=(sample.K_dot@(sample.anchor.position-sample.point)
              +sample.K@(sample.anchor.velocity-affine.velocity)
              +sample.D_dot@(sample.anchor.velocity-affine.velocity)
              +sample.D@(sample.anchor.acceleration-ac))
        return -fdot@affine.velocity-sample.force@ac
    eps=1e-5;numeric=np.array([(independent(tau+eps*np.eye(7)[j])-independent(tau-eps*np.eye(7)[j]))/(2*eps) for j in range(7)])
    np.testing.assert_allclose(terms['gradient_tau'],numeric,atol=1e-7,rtol=1e-7)
    assert terms['constant']+terms['gradient_tau']@tau==pytest.approx(terms['dp_H_dt'],abs=1e-12)


def test_native_contact_reference_reconstructs_but_torque_sensitivity_is_labeled_local():
    sim=make_force_sim(record=False);sim.advance(sim.steps_for(12.))
    m=sim.model;d=mujoco.MjData(m);d.qpos[:]=sim.data.qpos;d.qvel[:]=sim.data.qvel;d.ctrl[:]=sim.data.ctrl
    mujoco.mj_forward(m,d);assert d.ncon>0
    affine=point_acceleration_affine(m,d,frozen_contact_torque=d.qfrc_constraint.copy())
    np.testing.assert_allclose(affine.acceleration(d.qfrc_actuator),affine.J@d.qacc+affine.Jdot_v,atol=1e-8,rtol=0)
    eps=1e-4;native=np.zeros((3,7))
    for j in range(7):
        outputs=[]
        for sign in [-1,1]:
            dd=mujoco.MjData(m);dd.qpos[:]=d.qpos;dd.qvel[:]=d.qvel;dd.ctrl[:]=d.ctrl;dd.ctrl[j]+=sign*eps;mujoco.mj_forward(m,dd)
            outputs.append(affine.J@dd.qacc+affine.Jdot_v)
        native[:,j]=(outputs[1]-outputs[0])/(2*eps)
    gap=float(np.max(abs(native-affine.A)))
    assert np.isfinite(gap)
    assert 'not exact native contact' in affine.scope
    print(f'native-contact acceleration derivative gap vs frozen-force model: {gap:.9g} (m/s^2)/(N m)')


@pytest.mark.parametrize('stiffness,damping', [(-1.,2.),(1.,[-1.,2.,3.]),(np.array([[1,2,0],[0,1,0],[0,0,1]]),2.)])
def test_nonphysical_hand_coefficients_are_rejected(stiffness,damping):
    with pytest.raises(ValueError):SmoothHandAnchor(anchor,stiffness,damping)
