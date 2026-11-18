"""Stage 2 circle reproduction before QP: isolated nominal task/ledger evidence.

python -m kuka_table_sim.circular_study --out results/circle-stage2-NEW
"""
import argparse
from dataclasses import asdict
import hashlib
import json
from pathlib import Path

import mujoco
import numpy as np

from .circular_reference import CircleConfig, make_circular_sim
from .dual_ledger import DualLedgerObserver,LedgerConfig


def dump(p,d):p.write_text(json.dumps(d,indent=2,allow_nan=False)+'\n')


def run_case(folder,duration,normal_scale):
    folder.mkdir()
    circle=CircleConfig();sim=make_circular_sim(circle=circle,duration=duration)
    ledger=LedgerConfig(E_c0=20.,E_min=1.,B_H0=.05,E_cap=20.,H_cap=.1)
    obs=DualLedgerObserver(sim,config=ledger,predictor_normal_time_scale=normal_scale);sim.power_observer=obs
    digest=hashlib.sha256()
    for _ in range(sim.steps_for(duration)):
        sim.step()
        for value in (sim.data.qpos,sim.data.qvel,sim.data.ctrl):digest.update(value.tobytes())
    a=obs.arrays();log=sim.recorder.finish();c=log.ctl;ci=sim.timing.control_interval
    indices=np.arange(len(c['t']))*ci;mask=c['circle_turns']>0
    x=c['x'][mask,:2];ref=c['x_d'][mask,:2];force=log.phys['F_task'][indices[mask],2];fd=c['f_d'][mask]
    turns=c['circle_turns'];bounds=[np.flatnonzero(c['circle_phase_rate']>0)[0]]
    for count in range(1,int(turns[-1])+1):bounds.append(np.flatnonzero(turns>=count)[0])
    cycles=[]
    for left,right in zip(bounds[:-1],bounds[1:]):
        i,j=indices[left],indices[right];dt=a['t'][j]-a['t'][i]
        cycles.append(dict(turn=len(cycles)+1,t_start_s=float(a['t'][i]),t_end_s=float(a['t'][j]),
                           duration_s=float(dt),delta_Ec_J=float(a['E_c_start'][j]-a['E_c_start'][i]),
                           slope_J_s=float((a['E_c_start'][j]-a['E_c_start'][i])/dt)))
    pred=np.all(np.isfinite(a['task_force_predicted']),axis=1)
    error=a['task_force_predicted'][pred]-a['task_force'][pred]
    slew=np.diff(a['tau_a'],axis=0)/sim.timing.timestep
    actual_error=np.max(abs(a['tau_a']-a['ctrl']))
    control_slew=np.diff(c['tau_applied'],axis=0)/sim.timing.control_period
    checks=dict(turns_at_least_three=float(turns[-1])>=3,
        force_RMS_below_0p25_N=float(np.sqrt(np.mean((force-fd)**2)))<.25,
        path_RMS_below_5mm=float(np.sqrt(np.mean(np.sum((x-ref)**2,axis=1))))<.005,
        no_unexpected_contacts=bool(np.all(a['n_unexpected']==0)),
        no_saturation=bool(np.all(abs(a['tau_a'])<sim.arm.torque_limit-1e-8)),
        actual_ctrl_match=bool(actual_error<1e-10),
        nonnegative_accounts=bool(a['b_E'].min()>=0 and a['B_H'].min()>=0),
        BH_exact_flat=bool(np.array_equal(a['B_H'],np.full(len(a['t']),.05))),
        ledger_closure=bool(abs(a['ledger_error']).max()<1e-9),
        robot_energy_closure=bool(abs(a['robot_balance_residual']).max()<.02))
    pair=sim.model.pair('tip_tabletop').id
    result=dict(circle=asdict(circle),ledger=asdict(ledger),duration_s=float(sim.data.time),
        entry_time_s=float(sim.controller.circle_start),turns=float(turns[-1]),completed_turns=len(cycles),
        normal_target_range_N=[float(fd.min()),float(fd.max())],
        force_RMS_error_N=float(np.sqrt(np.mean((force-fd)**2))),force_peak_N=float(force.max()),
        path_RMS_error_m=float(np.sqrt(np.mean(np.sum((x-ref)**2,axis=1)))),
        path_max_error_m=float(np.linalg.norm(x-ref,axis=1).max()),
        phase_rate_nominal_rad_s=2*np.pi/circle.period_s,
        torque_peak_utilization=float(np.max(abs(a['tau_a'])/sim.arm.torque_limit)),
        actual_vs_ctrl_max_Nm=float(actual_error),joint_slew_peak_Nm_s=np.max(abs(slew),axis=0).tolist(),
        joint_control_slew_peak_Nm_s=np.max(abs(control_slew),axis=0).tolist(),
        requested_clip_count=int(np.any(abs(a['tau_requested']-a['ctrl'])>1e-8,axis=1).sum()),
        slew_audit='joint_slew_peak uses physics-step jump/dt; joint_control_slew uses actual control-tick jump/Tf. Measured baseline only; no new slew limit imposed on nominal circle',
        reference_entry_xy_m=sim.controller.x_ref[:2].tolist(),
        reference_center_xy_m=(sim.controller.x_ref[:2]-circle.radius_m*np.array([np.cos(circle.orientation_rad),np.sin(circle.orientation_rad)])).tolist(),
        reference_xy_bounds_m=[np.min(c['x_d'][:,:2],axis=0).tolist(),np.max(c['x_d'][:,:2],axis=0).tolist()],
        actual_xy_bounds_m=[np.min(log.phys['tcp'][:,:2],axis=0).tolist(),np.max(log.phys['tcp'][:,:2],axis=0).tolist()],
        E_c_initial_J=ledger.E_c0,E_c_final_J=float(a['E_c'][-1]),E_c_min_J=float(min(ledger.E_c0,a['E_c'].min())),
        B_H_initial_J=ledger.B_H0,B_H_final_J=float(a['B_H'][-1]),B_H_min_J=float(a['B_H'].min()),
        upper_spill_E_J=float(obs.ledger.spill_E),upper_spill_H_J=float(obs.ledger.spill_H),
        robot_closure_max_J=float(abs(a['robot_balance_residual']).max()),
        predictor_normal_time_scale=normal_scale,plant_solref=sim.model.pair_solref[pair].tolist(),
        predictor_solref=obs.predictor.model.pair_solref[pair].tolist(),
        predictor_force_RMS_error_N=float(np.sqrt(np.mean(np.sum(error**2,axis=1)))),
        trajectory_sha256=digest.hexdigest(),cycles=cycles,checks=checks,
        scope='Nominal circle and exogenous varying force reference only; no QP or energy supervisor; zero credits',
        mujoco=mujoco.__version__)
    if len(cycles)>1:
        result['post_entry_turn_mean_slope_J_s']=sum(v['delta_Ec_J'] for v in cycles[1:])/sum(v['duration_s'] for v in cycles[1:])
    np.savez_compressed(folder/'physical_ledger.npz',**a)
    log.save(folder/'baseline_recorder.npz',stride=ci)
    np.savez_compressed(folder/'circle_control.npz',**c)
    dump(folder/'summary.json',result);plot(a,c,log,folder)
    return result


def plot(a,c,log,folder):
    import matplotlib;matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    fig,ax=plt.subplots(3,2,figsize=(12,10),constrained_layout=True)
    ax[0,0].plot(c['x'][:,0],c['x'][:,1],label='actual');ax[0,0].plot(c['x_d'][:,0],c['x_d'][:,1],'--',label='reference');ax[0,0].axis('equal');ax[0,0].set(xlabel='world x [m]',ylabel='world y [m]')
    ax[0,1].plot(c['t'],log.phys['F_task'][::log.meta['control_interval'],2],label='actual normal force');ax[0,1].plot(c['t'],c['f_d'],'--',label='phase-dependent target');ax[0,1].set_ylabel('normal force [N]')
    ax[1,0].plot(a['t_end'],a['E_c'],label='Ec');ax[1,0].axhline(1,color='r',ls='--',label='Emin');ax[1,0].axhline(20,color='gray',ls=':',label='physical upper spill cap');ax[1,0].set_ylabel('controller account [J]')
    ax[1,1].plot(a['t_end'],a['B_H'],label='BH');ax[1,1].axhline(0,color='r',ls='--');ax[1,1].set_ylabel('human account [J]')
    ax[2,0].plot(c['t'],c['circle_turns'],label='phase / 2pi');ax[2,0].plot(c['t'],c['circle_phase_rate'],label='phase rate [rad/s]');ax[2,0].set_xlabel('actual simulation time [s]')
    ax[2,1].plot(a['t_end'],a['robot_balance_residual'],label='robot integration residual');ax[2,1].plot(a['t_end'],a['ledger_error'][:,0],label='Ec ledger residual');ax[2,1].set(xlabel='actual simulation time [s]',ylabel='closure [J]')
    for x in ax.ravel():x.grid(alpha=.25);x.legend(fontsize=8)
    fig.suptitle('Stage 2 nominal true planar circle; same plant/controller, independent contact predictor; no filter')
    fig.savefig(folder/'circle_profiles.png',dpi=130);plt.close(fig)


def main():
    p=argparse.ArgumentParser(description=__doc__);p.add_argument('--out',required=True,type=Path);p.add_argument('--duration',type=float,default=30.);args=p.parse_args()
    if args.duration<=0 or not np.isfinite(args.duration):p.error('positive finite duration required')
    args.out.mkdir(parents=True,exist_ok=False)
    result={}
    for name,scale in [('matched',1.),('mild_mismatch',1.05)]:
        print('START',name,flush=True);result[name]=run_case(args.out/name,args.duration,scale)
        print('CASE',name,json.dumps(result[name]),flush=True)
    result['checks']={'identical_plant_trajectories':result['matched']['trajectory_sha256']==result['mild_mismatch']['trajectory_sha256']}
    result['passed']=all(result['checks'].values()) and all(all(result[k]['checks'].values()) for k in ['matched','mild_mismatch'])
    dump(args.out/'summary.json',result);print('RESULT',result['passed'],flush=True)
    return 0 if result['passed'] else 2

if __name__=='__main__':raise SystemExit(main())
