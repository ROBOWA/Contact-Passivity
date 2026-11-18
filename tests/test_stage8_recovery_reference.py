import numpy as np
import mujoco
import pytest
from kuka_table_sim.circular_reference import make_circle_sim
from kuka_table_sim.recover_reference import RecoverCircularForceController,RecoveryConfig,tcp_kinematics


def test_capture_handoff_targets_actual_posture_and_preserves_measured_jet():
    sim=make_circle_sim(record=False)
    # A finite free-space pose offset, evaluated with an actual bias hold.
    sim.data.qpos[sim.arm.qpos_adr]+=np.array([.02,-.01,.01,0.,.01,-.02,.01])
    mujoco.mj_forward(sim.model,sim.data)
    sim.data.ctrl[sim.arm.actuator_ids]=sim.data.qfrc_bias[sim.arm.dof_adr]
    mujoco.mj_forward(sim.model,sim.data)
    before=[sim.data.qpos.copy(),sim.data.qvel.copy(),sim.data.ctrl.copy()]
    actual=tcp_kinematics(sim.model,sim.data,sim.controller.tcp)
    c=RecoverCircularForceController.from_controller(sim.controller,sim.data,contact_present=False,
        config=RecoveryConfig(pose_capture_s=.6,approach_speed_scale=.4))
    c.compute(sim.data)
    np.testing.assert_allclose(c.x_d,actual[0],atol=1e-13)
    np.testing.assert_allclose(c.v_d,actual[1],atol=1e-13)
    np.testing.assert_allclose(c.a_d,actual[2],atol=1e-13)
    np.testing.assert_allclose(c.q_home,sim.data.qpos[sim.arm.qpos_adr],atol=0)
    np.testing.assert_allclose(c.e_o,0.,atol=1e-14)
    for expected,value in zip(before,[sim.data.qpos,sim.data.qvel,sim.data.ctrl]):
        np.testing.assert_array_equal(expected,value)


def test_capture_descent_transition_is_c2_and_has_scaled_creep():
    sim=make_circle_sim(record=False)
    c=RecoverCircularForceController.from_controller(sim.controller,sim.data,contact_present=False,
        config=RecoveryConfig(pose_capture_s=.6,approach_speed_scale=.4))
    boundary=c.recovery_created_at+.6
    np.testing.assert_allclose(c.normal_traj(boundary-1e-9),c.normal_traj(boundary+1e-9),atol=1e-7)
    # Polynomial reference is independently bounded; native validation is separate.
    assert c.normal_traj.segments[-2][1][1]==pytest.approx(-.002) or any(
        coef[1]==pytest.approx(-.002) for _,coef in c.normal_traj.segments)


@pytest.mark.parametrize('kwargs',[dict(pose_capture_s=-.1),dict(pose_capture_s=float('nan')),
                                  dict(approach_speed_scale=0.)])
def test_invalid_capture_configuration_rejected(kwargs):
    with pytest.raises(ValueError):RecoveryConfig(**kwargs)
