import copy
import json
from pathlib import Path
import numpy as np
import pytest
from kuka_table_sim.revised_normal_ds import RevisedDS,S,toward

C=json.loads((Path(__file__).parents[1]/'configs/revised_ds_20261203.json').read_text())
def geometry(**kw):
    g=dict(tick=0,x=np.array([.63,0,.1588]),v=np.array([0,.01,0]),delta=.0002,delta_dot=0.,measured_force=np.array([0,-1.5,10.]),slip=np.array([0,.01,0]),valid=True)
    g.update(kw);return g
def ready():
    d=RevisedDS(C);d.state.update(contact=True,rho=1.,blend_goal=1.,blend_start=1.,ramp_age=2.);return d
@pytest.mark.parametrize('v,positive',[(np.array([0,.01,0]),True),(np.array([0,-.01,0]),False),(np.array([.01,0,0]),False),(np.zeros(3),False)])
def test_direction(v,positive):
    f=ready().query(geometry(v=v));assert (np.linalg.norm(f['Fff'])>1e-12)==positive
@pytest.mark.parametrize('gap',[0.,.000001,.008])
def test_air_model_zero(gap):
    d=ready();d.state['beta']=6.;f=d.query(geometry(delta=-gap));assert f['a_n']==0 and f['model_ff']==0
def test_mu_not_in_feedforward():
    d=ready();a=d.query(geometry());d.state['mu']=1.2;b=d.query(geometry());assert np.array_equal(a['Fff'],b['Fff'])
def test_beta_measured_unclipped_residual():
    d=ready();g=geometry(delta=.0005,measured_force=np.array([0.,0.,10.]));f=d.query(g);out=d.commit(g,f)
    assert out['residual']==pytest.approx(-9.) and out['beta_post']<0
def test_reverse_slip_updates_estimate_while_ff_zero():
    d=ready();g=geometry(v=np.array([0.,-.01,0.]),slip=np.array([0.,-.01,0.]),measured_force=np.array([0.,1.5,10.]))
    f=d.query(g);out=d.commit(g,f);assert np.linalg.norm(f['Fff'])==0 and out['u_mu'] and out['mu_obs']==pytest.approx(.15)
def test_query_pure_and_commit_once():
    d=ready();s=copy.deepcopy(d.state);g=geometry();f=d.query(g);d.query(g);assert d.state==s;d.commit(g,f)
    with pytest.raises(ValueError):d.commit(g,f)
def test_frozen_beta_and_invalid_hold():
    d=RevisedDS(C,freeze_beta=True);d.state.update(contact=True,rho=1.);g=geometry(valid=False);f=d.query(g);o=d.commit(g,f)
    assert not o['u_beta'] and not o['u_mu'] and d.state['beta']==0
def test_depth_bidirectional_and_force_equation():
    assert toward(.001,0.,.0008,.0008,.001)==pytest.approx(.0009992)
    d=ready();g=geometry();f=d.query(g)
    assert f['Fn_inward']==pytest.approx(C['d_normal_Ns_m']*(f['v_delta']-g['delta_dot'])+f['preload_ff']+f['model_ff'])
    assert S(-1)==0 and S(2)==1
def test_loss_retains_estimates_and_resets_reference():
    d=ready();d.state.update(beta=1.,mu=.3)
    for k in range(80):
        g=geometry(tick=k,delta=-.001,measured_force=np.zeros(3));d.commit(g,d.query(g))
    assert not d.state['contact'] and d.reference()==2 and d.state['beta']==1 and d.state['mu']==.3

def test_real_wrist_separates_upstream_human_force():
    import mujoco
    from kuka_table_sim.revised_ds_experiment import initial,Plant
    from kuka_table_sim.ft_sensor import FTSensor
    m,data,*_=initial(C);plant=Plant(m,C,38000.,40.);g=plant.geometry(data)
    force=np.array([.2,-.4,5.]);human=np.array([1.,2.,3.])
    plant.apply(data,g,force,human);mujoco.mj_forward(m,data)
    measured=FTSensor(m).sample(data,0.).corrected
    np.testing.assert_allclose(measured,force,atol=1e-10,rtol=0)

def test_actual_bottom_point_includes_rotational_slip():
    import mujoco
    from kuka_table_sim.revised_ds_experiment import initial,Plant
    m,data,*_=initial(C);data.qvel[:]=np.array([0.,.2,0.,0.,0.,0.,0.]);mujoco.mj_forward(m,data)
    g=Plant(m,C,38000.,40.).geometry(data)
    expected=g['v']+np.cross(g['W']@data.qvel,np.array([0.,0.,-.009]))
    np.testing.assert_allclose(g['slip'],expected,atol=1e-14)
    assert np.linalg.norm(g['slip']-g['v'])>1e-4

def test_posture_torque_has_no_task_acceleration_leak():
    from kuka_table_sim.revised_ds_experiment import exact_posture
    rng=np.random.default_rng(31);B=rng.normal(size=(7,7));M=B.T@B+np.eye(7);Mi=np.linalg.inv(M);J=rng.normal(size=(6,7))
    tau=exact_posture(M,Mi,J,rng.normal(size=7),rng.normal(size=7),np.zeros(7))
    np.testing.assert_allclose(J@np.linalg.solve(M,tau),0.,atol=3e-11,rtol=0.)
