"""One fixed compliant Yield torque law, shared by ordinary and terminal Yield.

This state-dependent gravity/Coriolis compensation plus kinetic damping is a
candidate policy, not a general outgoing-human-power theorem. All physical work
is settled using the applied torque. A tested finite hand/contact envelope and
entry check must establish the desired power sign; the policy never edits a tank.
"""
from dataclasses import dataclass

import numpy as np

from .holding import full_mass_matrix

YIELD_POWER_TOLERANCE_W = 1e-7
MOVABLE_DEFLECTION_THRESHOLD_M = 1e-3


@dataclass(frozen=True)
class FixedYieldConfig:
    damping_s_inv: float = 20.

    def __post_init__(self):
        if not np.isfinite(self.damping_s_inv) or self.damping_s_inv <= 0:
            raise ValueError('positive finite fixed Yield damping required')


def requested_yield_torque(model, data, arm=None, config=FixedYieldConfig()):
    """pi_Y(q,v) = bias(q,v) - d M(q) v; no posture spring, QP, or latch input."""
    torque = data.qfrc_bias-config.damping_s_inv*(full_mass_matrix(model,data)@data.qvel)
    return torque.copy() if arm is None else torque[arm.dof_adr].copy()


def apply_torque_limits(requested, previous, limits, rate, Tf):
    """Actual requested-to-held motor path: intersect amplitude and slew boxes."""
    requested,previous,limits,rate=[np.asarray(v,float) for v in (requested,previous,limits,rate)]
    if not (requested.shape==previous.shape==limits.shape==rate.shape):
        raise ValueError('torque/limit/rate shapes must agree')
    if not all(np.all(np.isfinite(v)) for v in (requested,previous,limits,rate)):
        raise ValueError('finite torque inputs required')
    if np.any(limits<=0) or np.any(rate<0) or not np.isfinite(Tf) or Tf<=0:
        raise ValueError('positive magnitude/Tf and nonnegative slew required')
    lo=np.maximum(-limits,previous-rate*Tf);hi=np.minimum(limits,previous+rate*Tf)
    if np.any(lo>hi):
        raise ValueError('previous torque has no admissible amplitude/slew successor')
    return np.clip(requested,lo,hi)


class FixedYieldController:
    """Simulation adapter; both latch destinations execute this identical policy."""
    def __init__(self, model, arm, previous, Tf, rates, config=FixedYieldConfig()):
        self.model,self.arm,self.Tf,self.config=model,arm,Tf,config
        self.previous=np.asarray(previous,float).copy()
        self.rates=np.asarray(rates,float).copy()
        self.tau_cmd=self.previous.copy()
        self.saturated=np.zeros_like(self.previous,dtype=bool)

    def compute(self,data):
        self.tau_cmd=requested_yield_torque(self.model,data,self.arm,self.config)
        actual=apply_torque_limits(self.tau_cmd,self.previous,self.arm.torque_limit,self.rates,self.Tf)
        self.saturated=np.abs(actual-self.tau_cmd)>1e-12
        self.previous=actual.copy()
        return actual

    def observe(self,model,data,t_eval):
        pass

    def diagnostics(self):
        return dict(tau_cmd=self.tau_cmd.copy(),fixed_yield_damping=self.config.damping_s_inv)

    def status(self):
        return 'fixed compliant Yield (destination-independent)'


def replay_fixed_yield(sim, ledger_config, *, hand=None, horizon_s=1.5,
                       rates=(300.,300.,250.,250.,200.,150.,150.),
                       config=FixedYieldConfig()):
    """Independent actual-dynamics finite Yield replay from a physical entry.

    The supplied budget is the entry's actual budget, not an in-run reset. No
    velocity/pose is imposed. A paired no-hand replay may use the exact same
    physical entry and ledger configuration to measure coasting separately.
    """
    import copy
    import mujoco
    from .holding import Simulation
    from .scene import ArmIndex
    from .oracle_physics import integration_state, restore_state, HumanPort
    from .dual_ledger import DualLedgerObserver, KnownHumanForce

    if not np.isfinite(horizon_s) or horizon_s<=0:
        raise ValueError('positive finite Yield horizon required')
    model=copy.deepcopy(sim.model)
    branch=Simulation.__new__(Simulation)
    branch.model,branch.timing,branch.arm=model,sim.timing,ArmIndex.from_model(model)
    branch.q_home=sim.q_home.copy();branch.data=mujoco.MjData(model)
    restore_state(model,branch.data,integration_state(sim.model,sim.data))
    if np.any(branch.data.xfrc_applied):
        raise ValueError('unmetered external wrench at Yield entry')
    # The known disturbance is recomputed at the next physical evaluation.
    branch.data.qfrc_applied[:]=0
    branch.n_steps=sim.n_steps;branch.n_control_updates=sim.n_control_updates
    if branch.n_steps % branch.timing.control_interval:
        raise ValueError('Yield entry requires a fast-control boundary')
    branch.controller=FixedYieldController(model,branch.arm,sim.data.qfrc_actuator.copy(),
                                          branch.timing.control_period,rates,config)
    branch.oracle=branch.recorder=None
    body=hand.body if hand is not None else 'link5'
    local=hand.local if hand is not None else (0.,.04,.12)
    channel=KnownHumanForce(branch,hand,body=body,local=local)
    branch.disturbance=channel.apply
    observer=DualLedgerObserver(branch,ledger_config,human=channel)
    branch.power_observer=observer
    start_time=float(branch.data.time)
    branch.advance(branch.steps_for(horizon_s))
    arrays=observer.arrays()
    endpoint=mujoco.MjData(model);endpoint.qpos[:]=branch.data.qpos;endpoint.qvel[:]=branch.data.qvel
    mujoco.mj_kinematics(model,endpoint);mujoco.mj_comPos(model,endpoint)
    final_point=HumanPort(model,body,local).sample(endpoint,np.zeros(3))[0]
    point0=arrays['human_point'][0]
    displacement=np.linalg.norm(arrays['human_point']-point0,axis=1)
    positions=[]
    for q in arrays['q']:
        endpoint.qpos[:]=q;mujoco.mj_kinematics(model,endpoint)
        positions.append(endpoint.site_xpos[model.site('tcp').id].copy())
    arrays['tool_position']=np.asarray(positions)
    q=np.vstack((arrays['q'],branch.data.qpos));v=np.vstack((arrays['qvel'],branch.data.qvel))
    command_changes=np.diff(np.vstack((sim.data.qfrc_actuator,arrays['tau_a'][::branch.timing.control_interval])),axis=0)
    slew=abs(command_changes)/branch.timing.control_period
    checks=dict(joint_position=bool(np.all(q>=model.jnt_range[:,0]+.01) and np.all(q<=model.jnt_range[:,1]-.01)),
        joint_speed=bool(abs(v).max()<=2.),
        tool_workspace=bool(np.all(arrays['tool_position']>=[.35,-.35,.145]) and np.all(arrays['tool_position']<=[.95,.35,.35])),
        contact_force=bool(np.all(arrays['task_force'][:,2]>=-1e-7) and arrays['task_force'][:,2].max()<=15.+1e-7),
        no_unexpected_contacts=bool(np.all(arrays['n_unexpected']==0)),
        torque_magnitude=bool(np.all(abs(arrays['tau_a'])<=branch.arm.torque_limit+1e-7)),
        torque_slew=bool(np.all(slew<=np.asarray(rates)+1e-7)),
        nonnegative_balances=bool(arrays['b_E'].min()>=0 and arrays['B_H'].min()>=0))
    summary=dict(duration_s=horizon_s,first_piY_time_s=start_time,
        max_positive_p_H_W=float(max(0.,arrays['p_H'].max())),
        positive_human_work_J=float(np.maximum(arrays['p_H'],0).sum()*model.opt.timestep),
        outgoing_human_work_J=observer.ledger.work_h,
        max_material_point_deflection_m=float(max(displacement.max(),np.linalg.norm(final_point-point0))),
        final_material_point_m=final_point.tolist(),initial_material_point_m=point0.tolist(),
        E_c_initial_J=ledger_config.E_c0,E_c_final_J=observer.ledger.state.E_c,
        E_c_min_J=float(min(ledger_config.E_c0,arrays['E_c'].min())),
        B_H_initial_J=ledger_config.B_H0,B_H_final_J=observer.ledger.state.B_H,
        B_H_min_J=float(min(ledger_config.B_H0,arrays['B_H'].min())),
        applied_torque_peak_utilization=float(np.max(abs(arrays['tau_a'])/branch.arm.torque_limit)),
        applied_slew_peak_Nm_s=float(slew.max()),
        ledger_error_J=float(abs(arrays['ledger_error']).max()),
        robot_energy_residual_J=float(abs(arrays['robot_balance_residual']).max()),
        final_joint_speed_rad_s=float(abs(branch.data.qvel).max()),
        force_peak_N=float(arrays['task_force'][:,2].max()),
        human_force_peak_N=float(np.linalg.norm(arrays['human_force'],axis=1).max()),
        no_floor_crossing=bool(arrays['b_E'].min()>=0 and arrays['B_H'].min()>=0),
        checks=checks,
        scope='Finite original native-model replay of shared fixed piY from physical entry; not an indefinite power theorem')
    return branch,arrays,summary


def run_isolated_yield(out):
    """Repeatable finite-envelope example plus an explicitly invalid entry."""
    from pathlib import Path
    import json
    import mujoco
    from .circular_reference import make_circle_sim
    from .dual_ledger import DualLedgerObserver,LedgerConfig
    from .oracle_physics import HumanPort,integration_state
    from .spring_hand import AnchorState,QuinticAnchor,SmoothHandAnchor
    out=Path(out);out.mkdir(parents=True,exist_ok=False)
    sim=make_circle_sim(record=False)
    initial=LedgerConfig(20.,1.,.05,20.,.1)
    observer=DualLedgerObserver(sim,initial);sim.power_observer=observer
    sim.advance(sim.steps_for(12.))
    mujoco.mj_step1(sim.model,sim.data)
    point,velocity,*_=HumanPort(sim.model).sample(sim.data,np.zeros(3));t=float(sim.data.time)
    entry=LedgerConfig(observer.ledger.state.E_c,1.,observer.ledger.state.B_H,20.,.1)
    np.savez_compressed(out/'physical_entry.npz',state=integration_state(sim.model,sim.data),
                        previous_actual_torque=sim.data.qfrc_actuator,balances=[entry.E_c0,entry.B_H0])
    anchor=QuinticAnchor(point+[0,0,.005],point+[0,0,.010],start=t+.9,duration=.4)
    hand=SmoothHandAnchor(anchor,40.,5.,start=t+.3,ramp=.2,hold=1.2)
    unsafe_anchor=AnchorState(point-.005*velocity/np.linalg.norm(velocity),np.zeros(3),np.zeros(3))
    unsafe=SmoothHandAnchor(lambda t:unsafe_anchor,40.,5.,start=t-1.,ramp=.2,hold=10.)
    summaries={};arrays={}
    for name,law in [('no_hand',None),('movable_hand',hand),('unsafe_active_entry',unsafe)]:
        branch,a,summary=replay_fixed_yield(sim,entry,hand=law,horizon_s=2.5)
        summary['fixed_yield_power_ok']=summary['max_positive_p_H_W']<=YIELD_POWER_TOLERANCE_W
        np.savez_compressed(out/(name+'.npz'),**a)
        (out/(name+'.json')).write_text(json.dumps(summary,indent=2)+'\n')
        summaries[name],arrays[name]=summary,a
    difference=np.linalg.norm(arrays['movable_hand']['human_point']-arrays['no_hand']['human_point'],axis=1)
    checks=dict(valid_hand_power=summaries['movable_hand']['fixed_yield_power_ok'],
        valid_hand_domain=all(summaries['movable_hand']['checks'].values()),
        same_entry_coast_isolated=bool(difference.max()>MOVABLE_DEFLECTION_THRESHOLD_M),
        unsafe_active_entry_identified=not summaries['unsafe_active_entry']['fixed_yield_power_ok'])
    result=dict(policy='piY=bias-20 M(q) v, identical normal/terminal; no posture/QP',
        horizon_s=2.5,hand_point='link5 local (0,.04,.12)m',K_N_m=40.,D_Ns_m=5.,
        hand_window_relative_s=dict(start=.3,ramp=.2,hold=1.2,release_end=1.9),
        extra_anchor_motion_relative_s=[.9,1.3],anchor_offsets_world_z_m=[.005,.010],
        quiet_settling_relative_s=[1.9,2.5],power_tolerance_W=YIELD_POWER_TOLERANCE_W,
        deflection_threshold_m=MOVABLE_DEFLECTION_THRESHOLD_M,
        same_entry_max_hand_minus_no_hand_deflection_m=float(difference.max()),
        cases=summaries,checks=checks,passed=all(checks.values()),
        limitation='Validated delayed +z push finite envelope only. Opposing active hand at natural circle entry fails pH sign and is not safe handoff. No indefinite or arbitrary-user claim.')
    (out/'summary.json').write_text(json.dumps(result,indent=2)+'\n')
    print(json.dumps(result,indent=2),flush=True)
    return result


if __name__=='__main__':
    import argparse
    parser=argparse.ArgumentParser(description=__doc__);parser.add_argument('--out',required=True)
    args=parser.parse_args()
    raise SystemExit(0 if run_isolated_yield(args.out)['passed'] else 2)
