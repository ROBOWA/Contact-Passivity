"""Explicit C simulation fixture: full-world 3D bilateral spring hand.

These K/D/anchor parameters describe a simulator input, never the force-field
behavior's observation interface. Historical planar episode builder is intact.
"""
import numpy as np
import mujoco
from .oracle_physics import HumanPort,restore_state,integration_state
from .spring_hand import SmoothHandAnchor,QuinticAnchor
from .stage12_planar import unit
from .stage11_proximal import point_kinematics


def make_episode(sim,name,config):
    d=mujoco.MjData(sim.model);restore_state(sim.model,d,integration_state(sim.model,sim.data))
    mujoco.mj_kinematics(sim.model,d);mujoco.mj_comPos(sim.model,d)
    port=HumanPort(sim.model,config.human_body,config.human_local)
    point,velocity,*_=port.sample(d,np.zeros(3))
    direction=unit(config.planar_direction_world,'full 3D world input direction')
    start=float(d.time)+sim.timing.control_period
    duration=2*config.planar_ramp_s+config.planar_hold_s
    initial=point+config.planar_offset_m*direction
    final=initial+duration*config.planar_anchor_follow_fraction*velocity
    hand=SmoothHandAnchor(QuinticAnchor(initial,final,start,duration),
        config.planar_K_N_m*np.eye(3),config.planar_D_Ns_m*np.eye(3),
        start=start,ramp=config.planar_ramp_s,hold=config.planar_hold_s,
        body=config.human_body,local=config.human_local)
    return hand,dict(name=name,time_s=start,end_s=hand.end,installed_s=float(d.time),
        body=config.human_body,local=list(config.human_local),point=point,velocity=velocity,
        direction_world=direction,anchor=initial,anchor_final=final,K=hand.K0,D=hand.D0,
        ramp_s=hand.ramp,hold_s=hand.hold,
        material_point_kinematics=point_kinematics(sim.model,d,config.human_body,config.human_local),
        input_scope='C full-3D bilateral known simulator hand; no table-plane projection; not a measured human model')
