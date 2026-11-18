"""Direct-force signs/derivatives and exact native non-EE/body-frame adapters."""
from dataclasses import replace

import mujoco
import numpy as np
import pytest

from kuka_table_sim.circular_reference import make_circle_sim
from kuka_table_sim.dual_fast_step import FastReplay,FastSnapshot,execute_verified_candidate
from kuka_table_sim.dual_ledger import DualLedgerObserver,LedgerConfig
from kuka_table_sim.oracle_physics import restore_state,integration_state,HumanPort
from kuka_table_sim.stage5_wrench import (DirectSmoothWrench,direct_power_rate,
    DirectFastReplay,DirectCommonBrakeRollout,DirectKnownHumanForce)
from kuka_table_sim.common_brake import BrakeConfig


@pytest.fixture(scope='module')
def entry():
    sim=make_circle_sim(record=False);sim.advance(sim.steps_for(12.))
    observer=DualLedgerObserver(sim,LedgerConfig(4.,1.,.0042,4.,.006))
    sim.power_observer=observer
    return sim,FastSnapshot.capture(sim,observer.ledger)


def test_window_is_smooth_g0_with_contact_independent_of_zero_force():
    w=DirectSmoothWrench(magnitude_N=2.,start=1.,ramp=.05,hold=.1)
    assert w.contact_active(1.) and w.contact_active(w.end)
    assert w.window(1.)[:2]==(0.,0.) and w.window(w.end)[:2]==(0.,0.)
    assert w.window(.9)[:2]==(0.,0.) and not w.contact_active(.9)
    assert w.window(1.05)[:2]==(1.,0.)
    assert w.magnitude_impulse(0.,2.)==pytest.approx(.3)
    for t in [1.025,1.175]:
        s=w.sample(t,[0,0,0],[1,2,3]);eps=1e-7
        finite=(w.sample(t+eps,[0,0,0],[1,2,3]).force-w.sample(t-eps,[0,0,0],[1,2,3]).force)/(2*eps)
        np.testing.assert_allclose(s.force_rate,finite,atol=1e-6)


def test_world_force_has_no_damping_or_position_dependence_and_correct_work_sign():
    w=DirectSmoothWrench(direction=(0,1,0),magnitude_N=2.,start=0.,ramp=.1,hold=.2)
    assist=w.sample(.2,[0,0,0],[0,.3,0]);oppose=w.sample(.2,[8,4,2],[0,-.3,0])
    np.testing.assert_array_equal(assist.force,oppose.force)
    assert assist.p_H==pytest.approx(-.6) and oppose.p_H==pytest.approx(.6)
    transverse=w.sample(.2,[1,2,3],[1,0,0]);assert transverse.p_H==0.


def test_direct_row_is_minus_fdot_v_minus_f_a_and_torque_gradient():
    sample=DirectSmoothWrench(direction=(1,2,3),magnitude_N=2.).sample(.025,[0,0,0],[.2,-.1,.3])
    a0=np.array([.1,.2,-.1]);A=np.arange(21).reshape(3,7)*.01;tau=np.linspace(-.1,.1,7)
    row=direct_power_rate(sample,sample.point_velocity,a0,A,tau)
    expected=-sample.force_rate@sample.point_velocity-sample.force@(a0+A@tau)
    assert row['dp_H_dt']==pytest.approx(expected)
    for k in range(7):
        delta=np.zeros(7);delta[k]=1e-6
        finite=(direct_power_rate(sample,sample.point_velocity,a0,A,tau+delta)['dp_H_dt']-
                direct_power_rate(sample,sample.point_velocity,a0,A,tau-delta)['dp_H_dt'])/2e-6
        assert finite==pytest.approx(row['gradient_tau'][k],abs=1e-8)


def test_body_frame_rotation_derivative_and_non_ee_point_kinematics(entry):
    sim,state=entry;m=sim.model;d=mujoco.MjData(m);restore_state(m,d,state.state);mujoco.mj_forward(m,d)
    w=DirectSmoothWrench(body='link3',local=(0,.045,.2155),direction=(1,2,3),
        magnitude_N=.2,start=float(d.time)-.1,frame='body')
    s=w.sample_native(m,d);eps=1e-6;forces=[];points=[]
    for sign in [1,-1]:
        x=mujoco.MjData(m);x.qpos[:]=d.qpos+sign*eps*d.qvel;x.qvel[:]=d.qvel;x.time=d.time+sign*eps
        mujoco.mj_kinematics(m,x);mujoco.mj_comPos(m,x)
        sample=w.sample_native(m,x);forces.append(sample.force);points.append(sample.point)
    np.testing.assert_allclose(s.force_rate,(forces[0]-forces[1])/(2*eps),atol=1e-7)
    np.testing.assert_allclose(s.point_velocity,(points[0]-points[1])/(2*eps),atol=1e-8)
    with pytest.raises(ValueError,match='native context'):w(d.time,s.point,s.point_velocity)


def test_world_adapter_is_bit_identical_to_accepted_generic_native_replay(entry):
    sim,state=entry;w=DirectSmoothWrench(start=float(sim.data.time)-.1)
    direct=DirectFastReplay(sim,hand=w,sim_truth=True);old=FastReplay(sim,hand=w,sim_truth=True)
    a=direct.replay(state,state.previous);b=old.replay(state,state.previous)
    assert a.accepted==b.accepted
    np.testing.assert_array_equal(a.final_state,b.final_state)
    for key in b.trace:np.testing.assert_array_equal(a.trace[key],b.trace[key])
    assert abs(a.trace['power_identity_error']).max()<1e-12


def test_body_force_actual_channel_matches_truth_native_prefix(entry):
    source,state=entry
    from kuka_table_sim.energy_state import HybridSnapshot
    sim=HybridSnapshot.capture(source,state.E_c,state.previous,np.zeros(source.model.nv)).fork(source)
    sim.data.qfrc_actuator[:]=state.previous
    w=DirectSmoothWrench(body='link5',frame='body',direction=(0,1,0),magnitude_N=.2,start=float(sim.data.time)-.1)
    channel=DirectKnownHumanForce(sim,w)
    obs=DualLedgerObserver(sim,LedgerConfig(state.E_c,state.E_min,state.B_H,state.E_cap,state.H_cap),human=channel)
    sim.power_observer=obs;sim.disturbance=channel.apply
    truth=DirectFastReplay(sim,hand=w,sim_truth=True);s=FastSnapshot.capture(sim,obs.ledger)
    result=truth.replay(s,s.previous);assert result.accepted,result.reasons
    execute_verified_candidate(sim,s,s.previous,result,hand=w)
    np.testing.assert_array_equal(integration_state(sim.model,sim.data),result.final_state)
    np.testing.assert_array_equal([[r['b_E'],r['B_H']] for r in obs.rows],result.trace['balances'])
    assert max(abs(r['power_identity_error']) for r in obs.rows)<1e-12


def test_direct_local_rows_and_common_adapter_have_no_spring_sample_assumption(entry):
    sim,state=entry;w=DirectSmoothWrench(frame='body',start=float(sim.data.time)-.1,magnitude_N=.02)
    replay=DirectFastReplay(sim,hand=w,sim_truth=True)
    A,upper,info=replay.local_power_rows(state,state.previous,[.1,.0001],lambda_H=(4.,4.),lambda_E=200.)
    assert A.shape==(2,7) and upper.shape==(2,) and np.all(np.isfinite(A))
    assert 'NO spring' in info['scope']
    common=DirectCommonBrakeRollout(sim,hand=w,config=BrakeConfig(yield_duration_s=.08))
    result=common.plan(state)
    assert result.metadata['sim_truth']
    assert result.trace and np.all(np.isfinite(result.reserves_J))


def test_schema_roundtrip_is_exact_and_input_arrays_are_immutable():
    w=DirectSmoothWrench(direction=(1,2,3),frame='body')
    assert DirectSmoothWrench.from_dict(w.to_dict()).fingerprint()==w.fingerprint()
    for value in [w.local,w.direction]:
        with pytest.raises(ValueError):value.flags.writeable=True
    with pytest.raises(ValueError):DirectSmoothWrench(direction=(0,0,0))
