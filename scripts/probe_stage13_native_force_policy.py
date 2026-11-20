"""Native one-interval stress fixture, separate from historical matched cases.

The physical state is reached by normal closed-loop control with a 15 N target;
no Fn/state/bank sample is overwritten. At that state we request nearby normal
targets, keeping the ORIGINAL affine target at 15 N. All attempts are saved.
An actual native overage must retain a feasible complete Brake/Yield backup.
"""
import argparse
import copy
from dataclasses import replace,asdict
from pathlib import Path
import json
import numpy as np
from kuka_table_sim.circular_reference import make_circle_sim,CircleConfig
from kuka_table_sim.force_control import ForceControlConfig
from kuka_table_sim.dual_ledger import DualLedgerObserver,LedgerConfig,KnownHumanForce
from kuka_table_sim.dual_fast_step import FastReplay,FastLimits,FastSnapshot
from kuka_table_sim.common_brake import CommonBrakeRollout,BrakeConfig
from kuka_table_sim.continuous_demo import physical_nominal
from kuka_table_sim.compliant_yield import apply_torque_limits
from kuka_table_sim.demo_qp import candidate
from kuka_table_sim.demo_runtime import batch_commit
from kuka_table_sim.recovery_certificate import RouteIdentity,certify_route
from kuka_table_sim.energy_state import HybridSnapshot


def main():
    p=argparse.ArgumentParser();p.add_argument('--out',type=Path,required=True);a=p.parse_args()
    a.out.mkdir(parents=True,exist_ok=False)
    sim=make_circle_sim(circle=CircleConfig(force_amplitude_N=0.),config=ForceControlConfig(force_desired=15.),record=False)
    sim.advance(sim.steps_for(12.))
    human=KnownHumanForce(sim)
    sim.power_observer=DualLedgerObserver(sim,LedgerConfig(20.,1.,.05,20.,.1,native_force_upper_advisory=True),human=human)
    sim.disturbance=human.apply
    lim=FastLimits(force_low_N=None,native_force_upper_advisory=True)
    truth=FastReplay(sim,sim_truth=True,limits=lim);predictor=FastReplay(sim,normal_time_scale=1.05,limits=lim)
    common=CommonBrakeRollout(sim,config=BrakeConfig(brake_duration_s=.64,yield_duration_s=.1,
        limits=replace(lim,force_low_N=0.),strategy='yield_damping'))
    s=FastSnapshot.capture(sim,sim.power_observer.ledger)
    HybridSnapshot.capture(sim,s.E_c,s.previous,np.zeros(sim.model.nv)).save(a.out/'initial.npz',B_H=s.B_H)
    attempts=[];selected=None
    # The first unchanged 15N controller attempt is retained as well.
    for target in [15.,15.05,15.1,15.2,15.5]:
        sim.controller.cfg=replace(sim.controller.cfg,force_desired=target)
        request,ctrl=physical_nominal(sim,s,common)
        tau=apply_torque_limits(request,s.previous,sim.arm.torque_limit,np.array(lim.slew_Nm_s),.001)
        verified,row,reason=candidate(sim,s,tau,None,np.array([.015,.00115]),predictor,truth)
        record=dict(controller_target_N=target,reason=reason,qp=row)
        attempts.append(record)
        if reason is None and row['native_force_advisory']['interval_over_15']:
            tau=np.asarray(row['torque_Nm'])
            identity=RouteIdentity.capture(common,hand_trace_id='native-stress',reference_id='native-stress',pending_id='one-step',prefix_replay=truth)
            cert=certify_route(common,s,np.array([tau]),identity=identity,prefix_phase='Track',prefix_replay=truth)
            record['backup_feasible']=cert.feasible;record['backup_failure']=cert.first_failure
            if cert.feasible:
                result=batch_commit(sim,cert,0,1,policy_modes='candidate')
                selected=dict(target_N=target,qp_status=row['status'],native=row['native_force_advisory'],
                    actual_steps=result.native_steps,backup_feasible=True,
                    parity=result.metadata,actual_Fn_max_N=float(max(r['task_force'][2] for r in sim.power_observer.rows)),
                    actual_endpoint_max_N=float(max(r['native_Fn_end_N'] for r in sim.power_observer.rows)),
                    c_T_J=float(sum(r['c_T']*.00025 for r in sim.power_observer.rows)))
                # Same high-force trial, independently tightened geometry for a
                # NEGATIVE unit fixture, not an experiment-policy modification.
                rejecting=FastReplay(sim,sim_truth=True,limits=replace(lim,tool_speed_m_s=1e-6))
                bad=rejecting.replay(s,tau)
                selected['independent_tightened_speed_fixture']=dict(accepted=bad.accepted,reasons=bad.reasons,
                    max_speed_m_s=float(np.linalg.norm(bad.trace['tool_v'],axis=1).max()))
                assert not bad.accepted and 'physical_prefix' in bad.reasons
                # Deliberately invalid proposal, unchanged ORIGINAL slew limits.
                # Do not execute it or book its work; preserve all diagnostics.
                invalid=tau.copy();invalid[6]=s.previous[6]+.2
                independent=truth.replay(s,invalid)
                selected['independent_original_slew_rejection']=dict(accepted=independent.accepted,
                    reasons=independent.reasons,Fn_max_N=float(independent.trace['Fn'].max()),
                    requested_delta_joint7_Nm=float(invalid[6]-s.previous[6]),original_allowed_delta_Nm=.15)
                assert not independent.accepted and 'torque_slew' in independent.reasons
                break
    def serial(v):return v.tolist() if hasattr(v,'tolist') else v
    report=dict(scope='independent native stress fixture; target sweep, not a matched Stage13 result',
        preparation_target_N=15.,preparation_duration_s=12.,affine_force_target_N=15.,
        native_limits=asdict(lim),attempts=attempts,selected=selected)
    (a.out/'result.json').write_text(json.dumps(report,default=serial,indent=2)+'\n')
    if sim.power_observer.rows:np.savez_compressed(a.out/'actual_native.npz',**sim.power_observer.arrays())
    print(json.dumps(selected,default=serial),flush=True)
    return int(selected is None)
if __name__=='__main__':raise SystemExit(main())
