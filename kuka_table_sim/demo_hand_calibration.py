"""Finite independent hand calibration, not a closed-loop demo acceptance.

The nominal plant response is executed with actual native dynamics/ledgers.
QP corrections are isolated proposals, with their own successor Brake/Yield
plans checked; no proposed correction is silently applied to this trajectory.
An observed raw H guard may execute the exact common Brake/Yield suffix.
"""
import argparse
from dataclasses import dataclass,asdict
from pathlib import Path
from time import perf_counter

import mujoco
import numpy as np

from .common_brake import AugmentedBrakeState,BrakeConfig,CommonBrakeRollout
from .compliant_yield import apply_torque_limits
from .dual_candidate_study import write
from .dual_fast_step import FastReplay,FastSnapshot,snapshot_signature,execute_verified_candidate
from .dual_ledger import DualLedgerObserver,KnownHumanForce,LedgerConfig
from .oracle_physics import HumanPort,restore_state
from .spring_hand import AnchorState,SmoothHandAnchor
from .stage3_supervised_study import prepare_entry,nominal_command,candidate


@dataclass(frozen=True)
class LinearAnchor:
    """Prescribed smooth finite-window motion, independent of future plant state."""
    initial: np.ndarray
    velocity: np.ndarray
    start: float
    duration: float

    @property
    def final(self):return self.initial+self.duration*self.velocity

    def __call__(self,t):
        return AnchorState(self.initial+(float(t)-self.start)*self.velocity,
                           self.velocity,np.zeros(3))


@dataclass(frozen=True)
class CalibrationConfig:
    B_H0_J: float = .0023
    E_c0_J: float = 20.
    eta_H_J: float = .00005
    eta_E_J: float = .001
    lambda_H: tuple = (4.,4.)
    offset_m: float = .01
    ramp_s: float = .1
    hold_s: float = .4
    probe_period_s: float = .02
    reserve_period_s: float = .05
    torque_epsilon_Nm: float = .01
    brake_yield_s: float = .12


INTENSITIES={'weak':(4.,.5),'medium':(24.,3.),'strong':(40.,5.)}


class ConfiguredReplay(FastReplay):
    def __init__(self,*args,lambda_H=(4.,4.),**kw):
        super().__init__(*args,**kw);self.lambda_H=lambda_H
    def local_power_rows(self,snapshot,nominal,theta_qp,lambda_H=None,lambda_E=5.):
        return super().local_power_rows(snapshot,nominal,theta_qp,
            self.lambda_H if lambda_H is None else lambda_H,lambda_E)


def make_calibration_hand(sim,intensity,config=CalibrationConfig()):
    d=mujoco.MjData(sim.model)
    s=FastSnapshot.capture(sim,sim.power_observer.ledger)
    restore_state(sim.model,d,s.state);mujoco.mj_step1(sim.model,d)
    point,velocity,*_=HumanPort(sim.model).sample(d,np.zeros(3))
    speed=np.linalg.norm(velocity)
    if speed<=1e-6:raise ValueError('moving on-circle point required')
    t=float(d.time);K,D=INTENSITIES[intensity]
    anchor=LinearAnchor(point-config.offset_m*velocity/speed,velocity.copy(),t,
                        2*config.ramp_s+config.hold_s)
    hand=SmoothHandAnchor(anchor,K,D,start=t,ramp=config.ramp_s,hold=config.hold_s)
    return hand,dict(K_N_m=K,D_Ns_m=D,point_m=point,velocity_m_s=velocity,
        speed_m_s=float(speed),opposing_direction=-velocity/speed,
        anchor_start_m=anchor.initial,anchor_end_m=anchor.final,
        start_s=t,end_s=hand.end,body=hand.body,local_m=hand.local)


def run_probe(source,entry,out,*,intensity,config=CalibrationConfig()):
    out=Path(out);out.mkdir(parents=True,exist_ok=False);started=perf_counter()
    sim=entry.fork(source);sim.data.qfrc_actuator[:]=entry.previous
    obs=DualLedgerObserver(sim,LedgerConfig(config.E_c0_J,1.,config.B_H0_J,None,.01))
    sim.power_observer=obs;hand,hand_info=make_calibration_hand(sim,intensity,config)
    channel=KnownHumanForce(sim,hand);obs.human=channel;sim.disturbance=channel.apply
    brake=CommonBrakeRollout(sim,hand=hand,config=BrakeConfig(yield_duration_s=config.brake_yield_s))
    predictor=ConfiguredReplay(sim,hand=hand,normal_time_scale=1.05,lambda_H=config.lambda_H)
    truth=FastReplay(sim,hand=hand,sim_truth=True)
    s=FastSnapshot.capture(sim,obs.ledger);t0=float(sim.data.time)
    probes=[];reserves=[];failure=None;guard=None;guard_sample=None;R=None;pending_plan=None
    for tick in range(round((2*config.ramp_s+config.hold_s)/.001)):
        now=float(sim.data.time);s=FastSnapshot.capture(sim,obs.ledger)
        if R is None or tick%round(config.reserve_period_s/.001)==0:
            p=brake.plan(AugmentedBrakeState(s,now,task_phase_rad=float(sim.controller.circle_phase)))
            reserves.append(dict(time_s=now,reserves_J=p.reserves_J,feasible=p.feasible,
                                 first_failure=p.first_failure,seconds=p.seconds))
            R=p.reserves_J
            if not p.feasible:
                failure=dict(stage='current_common_continuation',time_s=now,first_failure=p.first_failure)
                break
        theta=np.array([R[0]+config.eta_E_J,R[1]+config.eta_H_J])
        if s.balances[0]<=theta[0] or s.B_H<=theta[1]:
            guard='controller' if s.balances[0]<=theta[0] else 'human'
            guard_sample=dict(time_s=now,actual_balances_J=s.balances,raw_thresholds_J=theta,
                              reserve_sample_time_s=reserves[-1]['time_s'])
            pending_plan=brake.plan(AugmentedBrakeState(s,now,task_phase_rad=float(sim.controller.circle_phase)))
            break
        nominal,controller=nominal_command(sim,s)
        actual=apply_torque_limits(nominal,s.previous,sim.arm.torque_limit,
                                  np.array(truth.limits.slew_Nm_s),.001)
        if tick%round(config.probe_period_s/.001)==0:
            verified,row,reason=candidate(sim,s,actual,hand,theta,predictor,truth)
            row.update(time_s=now,reason=reason,actual_balance_J=s.balances,
                       candidate_only=True,successor_tail_feasible=None)
            if reason is None and row['delta_peak_Nm']>config.torque_epsilon_Nm:
                b=verified.trace['balances'][-1]
                following=FastSnapshot(verified.final_state,float(b[0]+s.E_min),float(b[1]),
                    s.E_min,s.E_cap,s.H_cap,verified.trace['tau_a'][-1])
                tail=brake.plan(AugmentedBrakeState(following,now+.001,
                                      task_phase_rad=float(controller.circle_phase)))
                row.update(successor_tail_feasible=tail.feasible,successor_tail_failure=tail.first_failure)
            probes.append(row)
        checked=truth.replay(s,actual)
        if not checked.accepted:
            failure=dict(stage='nominal_physical_probe',time_s=now,reasons=checked.reasons);break
        sim.controller=controller
        execute_verified_candidate(sim,s,actual,checked,hand=hand)
    prefix_end=float(sim.data.time);prefix_work=obs.ledger.work_h
    guard_at=prefix_end if guard else None;brake_executed=0
    if guard:
        if not pending_plan.feasible:failure=dict(stage='guard_brake',first_failure=pending_plan.first_failure)
        else:
            dispatch=FastReplay(sim,hand=hand,sim_truth=True,limits=brake.config.limits)
            for k,torque in enumerate(pending_plan.commands):
                s=FastSnapshot.capture(sim,obs.ledger)
                checked=dispatch.replay(s,torque)
                if not checked.accepted:
                    failure=dict(stage='guard_brake_dispatch',reasons=checked.reasons);break
                execute_verified_candidate(sim,s,torque,checked,hand=hand);brake_executed+=1
                if snapshot_signature(FastSnapshot.capture(sim,obs.ledger))!=snapshot_signature(pending_plan.snapshots[k+1]):
                    failure=dict(stage='guard_brake_successor_mismatch');break
    arrays=obs.arrays();np.savez_compressed(out/'physical_log.npz',**arrays)
    if not arrays:
        summary=dict(intensity=intensity,config=asdict(config),hand=hand_info,
            failure=failure,guard=guard,candidate_intervention_count=0,
            candidate_peak_delta_Nm=0.,signed_human_work_J=0.,wall_seconds=perf_counter()-started)
        write(out/'reserves.json',reserves);write(out/'proposals.json',probes);write(out/'summary.json',summary)
        return summary
    accepted=[p for p in probes if p['reason'] is None]
    active=[p for p in accepted if p['delta_peak_Nm']>config.torque_epsilon_Nm]
    summary=dict(intensity=intensity,config=asdict(config),hand=hand_info,
        scope='nominal physical calibration + isolated QP/successor-tail proposals; QP corrections NOT applied',
        failure=failure,guard=guard,guard_sample=guard_sample,
        guard_time_from_entry_s=None if guard_at is None else guard_at-t0,
        brake_applied_steps=brake_executed,proposal_count=len(probes),accepted_proposals=len(accepted),
        candidate_intervention_count=len(active),candidate_intervention_fraction=len(active)/max(1,len(probes)),
        candidate_intervention_times_s=[p['time_s']-t0 for p in active],
        candidate_peak_delta_Nm=max([p['delta_peak_Nm'] for p in accepted],default=0.),
        failed_successor_tails=[dict(time_s=p['time_s'],failure=p['successor_tail_failure']) for p in active
                                if p['successor_tail_feasible'] is False],
        nominal_probe_duration_s=prefix_end-t0,nominal_probe_signed_human_work_J=prefix_work,
        signed_human_work_J=float(np.sum(arrays['p_H'])*.00025),
        gross_outgoing_human_work_J=float(np.maximum(arrays['p_H'],0).sum()*.00025),
        gross_incoming_human_work_J=float(np.maximum(-arrays['p_H'],0).sum()*.00025),
        max_human_force_N=float(np.linalg.norm(arrays['human_force'],axis=1).max()),
        p_H_range_W=[float(arrays['p_H'].min()),float(arrays['p_H'].max())],
        minimum_balances_J=[float(arrays['b_E'].min()),float(arrays['B_H'].min())],
        final_balances_J=[obs.ledger.state.b_E,obs.ledger.state.B_H],
        closure_max_J=float(abs(arrays['ledger_error']).max()),wall_seconds=perf_counter()-started)
    write(out/'proposals.json',probes);write(out/'reserves.json',reserves);write(out/'summary.json',summary)
    return summary


def main(argv=None):
    p=argparse.ArgumentParser();p.add_argument('--out',required=True);a=p.parse_args(argv)
    out=Path(a.out);out.mkdir(parents=True,exist_ok=False)
    source,entry,_=prepare_entry();summaries=[]
    for intensity in INTENSITIES:
        result=run_probe(source,entry,out/intensity,intensity=intensity);summaries.append(result)
        print(intensity,{k:result[k] for k in ['guard','candidate_intervention_count','candidate_peak_delta_Nm','signed_human_work_J','failure']},flush=True)
    write(out/'summary.json',summaries)
    return 0


if __name__=='__main__':raise SystemExit(main())
