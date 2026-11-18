"""Reproducible Stage 1 entry point; native nominal controller, no QP or state policy.

    python -m kuka_table_sim.dual_ledger_study study --out results/dual-ledger-stage1
    python -m kuka_table_sim.dual_ledger_study smoke --out results/dual-ledger-smoke
"""
import argparse
from dataclasses import asdict
import hashlib
import json
from pathlib import Path
import platform
import subprocess

import mujoco
import numpy as np

from .dual_ledger import DualLedgerObserver, KnownHumanForce, LedgerConfig
from .oracle_physics import HumanPort
from .scenarios import make_force_sim, run_for

BASE_SHA = 'f4dec6e8a03241150cdc4c3bf516d9c92cf9f66c'
TOLERANCES = dict(ledger_J=1e-9, human_mapping_W=1e-10,
                  dynamic_power_W=1e-7, task_constraint_power_W=1e-7,
                  robot_energy_J=0.02, passive_channel_W=1e-9)


def write_json(path, obj):
    path.write_text(json.dumps(obj, indent=2, allow_nan=False)+'\n')


def evolve(sim, duration):
    digest = hashlib.sha256()
    for _ in range(sim.steps_for(duration)):
        sim.step()
        for value in (sim.data.qpos, sim.data.qvel, sim.data.ctrl):
            digest.update(value.tobytes())
    return digest.hexdigest()


def task_metrics(log):
    p, c = log.phys, log.ctl
    # Existing phase code 3 is not assumed: use the controller's public mapping.
    from .force_control import PHASE_CODE
    mask = c['phase'] == PHASE_CODE['slide']
    if not mask.any():
        return dict(slide_samples=0)
    indices = np.arange(len(c['t']))*log.meta['control_interval']
    force_error = p['F_task'][indices[mask], 2]-log.meta['config']['force_desired']
    # Normal position is deliberately NaN during force regulation: only the
    # existing world-x/y wiping objective has a position reference.
    path_error = c['x'][mask,:2]-c['x_d'][mask,:2]
    return dict(slide_samples=int(mask.sum()), first_slide_s=float(c['t'][mask][0]),
                force_target_N=log.meta['config']['force_desired'],
                force_RMS_error_N=float(np.sqrt(np.mean(force_error**2))),
                force_max_abs_error_N=float(np.max(abs(force_error))),
                path_tangential_RMS_error_m=float(np.sqrt(np.mean(np.sum(path_error**2, axis=1)))),
                path_tangential_peak_error_m=float(np.max(np.linalg.norm(path_error, axis=1))),
                final_strokes=int(c['strokes'][-1]),
                unexpected_contacts=int(p['n_unexpected'].sum()))


def cycles(a):
    first = np.flatnonzero(a['phase'] == 'slide')
    if not len(first):
        return []
    bounds = [int(first[0])]
    for count in range(2, int(a['strokes'].max())+1, 2):
        hit = np.flatnonzero(a['strokes'] >= count)
        if len(hit):
            bounds.append(int(hit[0]))
    rows = []
    for start, end in zip(bounds[:-1], bounds[1:]):
        dt = a['t'][end]-a['t'][start]
        delta = a['E_c_start'][end]-a['E_c_start'][start]
        rows.append(dict(cycle=len(rows)+1, t_start_s=float(a['t'][start]),
                         t_end_s=float(a['t'][end]), duration_s=float(dt),
                         E_c_start_J=float(a['E_c_start'][start]),
                         E_c_end_J=float(a['E_c_start'][end]),
                         delta_E_c_J=float(delta), E_c_slope_J_s=float(delta/dt),
                         B_H_delta_J=float(a['B_H_start'][end]-a['B_H_start'][start]),
                         force_RMS_error_N=float(np.sqrt(np.mean((a['task_force'][start:end,2]-10.)**2)))))
    return rows


def plot_case(a, folder):
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    fig, ax = plt.subplots(3, 2, figsize=(12, 9), sharex=True, constrained_layout=True)
    t = a['t_end']
    ax[0,0].plot(a['t'], a['task_force'][:,2], label='realized native Fn')
    mask = np.isfinite(a['task_force_predicted'][:,2])
    ax[0,0].plot(a['t'][mask], a['task_force_predicted'][mask,2], '--', label='separate predictor Fn')
    ax[0,0].axhline(10, color='gray', ls=':'); ax[0,0].set_ylabel('normal force [N]')
    ax[0,1].plot(t, a['E_c'], label='Ec'); ax[0,1].axhline(1,color='r',ls='--',label='Emin=1 J')
    ax[0,1].set_ylabel('controller resource [J]')
    ax[1,0].plot(t,a['B_H'],label='BH'); ax[1,0].axhline(0,color='r',ls='--',label='floor 0')
    ax[1,0].set_ylabel('human budget [J]')
    ax[1,1].plot(a['t'],a['P_a'],label='actual Pa'); ax[1,1].plot(a['t'],a['p_H'],label='outgoing pH')
    ax[1,1].plot(a['t'],a['c_T'],label='cT=0 (uncertified native split)'); ax[1,1].set_ylabel('power [W]')
    ax[2,0].plot(t,a['robot_balance_residual'],label='robot discrete energy residual')
    ax[2,0].plot(t,a['ledger_error'][:,0],label='Ec ledger closure'); ax[2,0].set_ylabel('residual [J]')
    err=a['task_force_predicted'][mask]-a['task_force'][mask]
    ax[2,1].plot(a['t'][mask],np.linalg.norm(err,axis=1),label='same-state contact force error')
    ax[2,1].set_ylabel('prediction error [N]')
    for item in ax.ravel():
        item.grid(alpha=.25); item.legend(fontsize=8)
    ax[2,0].set_xlabel('actual simulation time [s]'); ax[2,1].set_xlabel('actual simulation time [s]')
    fig.suptitle('Stage 1 — measured native-contact work and dual ledgers; no passivity filter')
    fig.savefig(folder/'profiles.png',dpi=130); plt.close(fig)


def baseline_case(folder, duration):
    folder.mkdir()
    sim = make_force_sim(duration=duration)
    digest = evolve(sim, duration)
    log = sim.recorder.finish()
    summary = dict(trajectory_sha256=digest, duration_s=float(sim.data.time), **task_metrics(log))
    log.save(folder/'baseline.npz',stride=sim.timing.control_interval)
    write_json(folder/'summary.json',summary)
    return summary


def ledger_case(folder, duration, normal_time_scale):
    folder.mkdir()
    sim = make_force_sim(duration=duration)
    observer = DualLedgerObserver(sim,predictor_normal_time_scale=normal_time_scale)
    sim.power_observer = observer
    digest = evolve(sim,duration)
    a = observer.arrays()
    log = sim.recorder.finish()
    np.savez_compressed(folder/'physical_ledger.npz',**a)
    log.save(folder/'baseline_recorder.npz',stride=sim.timing.control_interval)
    names=['t','t_end','P_a','p_H','P_task','D_T_lower','c_T','c_R','E_c','b_E','B_H',
           'robot_balance_residual','dynamic_power_residual','power_identity_error']
    # CSV is compact (control-rate); NPZ retains every float64 physics sample.
    stride=sim.timing.control_interval
    np.savetxt(folder/'ledger.csv',np.column_stack([a[k][::stride] for k in names]),
               delimiter=',',header=','.join(names),comments='',fmt='%.17g')
    mask=np.all(np.isfinite(a['task_force_predicted']),axis=1)
    error=a['task_force_predicted'][mask]-a['task_force'][mask]
    pair=sim.model.pair('tip_tabletop').id
    maxima=dict(ledger_J=float(abs(a['ledger_error']).max()),
                human_mapping_W=float(abs(a['power_identity_error']).max()),
                dynamic_power_W=float(abs(a['dynamic_power_residual']).max()),
                task_constraint_power_W=float(abs(a['P_other_constraint']).max()),
                robot_energy_J=float(abs(a['robot_balance_residual']).max()),
                passive_channel_W=float(abs(a['passive_channel_error']).max()))
    checks={key:value<=TOLERANCES[key] for key,value in maxima.items()}
    checks.update(inactive_human_exact=bool(np.array_equal(a['p_H'],np.zeros(len(a['t'])))
                                           and np.array_equal(a['B_H'],np.full(len(a['t']),.05))),
                  nonnegative_balances=bool(a['b_E'].min()>=0 and a['B_H'].min()>=0),
                  zero_credits=bool(np.all(a['c_T']==0) and np.all(a['c_R']==0)),
                  no_unexpected_contacts=bool(np.all(a['n_unexpected']==0)))
    cycle_rows=cycles(a)
    initial=observer.config
    summary=dict(trajectory_sha256=digest,duration_s=float(sim.data.time),
        physics_samples=len(a['t']),physics_dt_s=sim.timing.timestep,
        predictor_stride=stride,predictor_normal_time_scale=normal_time_scale,
        predictor_parameter_sha256=observer.predictor.parameter_hash,
        plant_pair_solref=sim.model.pair_solref[pair].tolist(),
        predictor_pair_solref=observer.predictor.model.pair_solref[pair].tolist(),
        plant_pair_friction=sim.model.pair_friction[pair].tolist(),
        predictor_force_RMS_error_N=float(np.sqrt(np.mean(np.sum(error**2,axis=1)))),
        predictor_normal_RMS_error_N=float(np.sqrt(np.mean(error[:,2]**2))),
        predictor_force_peak_error_N=float(np.linalg.norm(error,axis=1).max()),
        E_c_initial_J=initial.E_c0,E_c_final_J=float(a['E_c'][-1]),
        E_c_min_J=float(min(initial.E_c0,a['E_c'].min())),
        b_E_min_J=float(min(initial.E_c0-initial.E_min,a['b_E'].min())),
        B_H_initial_J=initial.B_H0,B_H_final_J=float(a['B_H'][-1]),
        B_H_min_J=float(min(initial.B_H0,a['B_H'].min())),
        actuator_work_J=observer.ledger.work_a,outgoing_human_work_J=observer.ledger.work_h,
        measured_task_work_J=float(np.sum(a['P_task'])*sim.timing.timestep),
        measured_passive_work_J=float(np.sum(a['P_passive'])*sim.timing.timestep),
        credit_T_J=observer.ledger.credit_T,credit_R_J=observer.ledger.credit_R,
        spill_E_J=observer.ledger.spill_E,spill_H_J=observer.ledger.spill_H,
        cumulative_closure_max=maxima,tolerances=TOLERANCES,checks=checks,
        cycles=cycle_rows,completed_cycles=len(cycle_rows),**task_metrics(log))
    if cycle_rows:
        steady=cycle_rows[1:] or cycle_rows
        summary['post_first_cycle_slope_J_s']=sum(c['delta_E_c_J'] for c in steady)/sum(c['duration_s'] for c in steady)
        checks['negative_cycle_averaged_slope']=summary['post_first_cycle_slope_J_s']<0
    plot_case(a,folder)
    write_json(folder/'summary.json',summary)
    return summary


def prescribed_sign_case(folder, sign):
    folder.mkdir()
    sim=make_force_sim(record=False)
    sim.advance(sim.steps_for(12.))
    mujoco.mj_step1(sim.model,sim.data)
    port=HumanPort(sim.model,'link5',(0.,.04,.12))
    point,velocity,*_=port.sample(sim.data,np.zeros(3))
    if np.linalg.norm(velocity)<1e-5:
        raise RuntimeError('prescribed-force fixture has no material-point motion')
    force=sign*velocity/np.linalg.norm(velocity)
    human=KnownHumanForce(sim,lambda t,p,v:force)
    observer=DualLedgerObserver(sim,human=human)
    sim.disturbance=human.apply; sim.power_observer=observer
    sim.advance(sim.steps_for(.02))
    a=observer.arrays(); np.savez_compressed(folder/'physical_ledger.npz',**a)
    summary=dict(body='link5',local_m=[0.,.04,.12],force_world_N=force.tolist(),
        initial_world_point_m=point.tolist(),initial_point_velocity_m_s=velocity.tolist(),
        direction='assisting' if sign>0 else 'opposing',duration_s=.02,
        outgoing_human_work_J=observer.ledger.work_h,
        B_H_initial_J=.05,B_H_final_J=observer.ledger.state.B_H,
        expected_power_sign=-sign,actual_p_H_min_W=float(a['p_H'].min()),
        actual_p_H_max_W=float(a['p_H'].max()),
        power_identity_error_W=float(abs(a['power_identity_error']).max()),
        ledger_closure_error_J=float(abs(a['ledger_error']).max()))
    summary['checks']=dict(expected_sign=bool(np.all((-sign)*a['p_H']>0)),
        human_work_settlement=abs(summary['B_H_final_J']-(.05-summary['outgoing_human_work_J']))<1e-12,
        point_power_identity=summary['power_identity_error_W']<1e-10)
    write_json(folder/'summary.json',summary)
    return summary


def main(argv=None):
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('mode',choices=['smoke','study'])
    parser.add_argument('--out',type=Path,required=True)
    parser.add_argument('--duration',type=float)
    args=parser.parse_args(argv)
    duration=args.duration if args.duration is not None else (12. if args.mode=='smoke' else 36.)
    if not np.isfinite(duration) or duration<=0:
        parser.error('duration must be positive and finite')
    args.out.mkdir(parents=True,exist_ok=False)
    config=dict(mode=args.mode,duration_s=duration,baseline_sha=BASE_SHA,
        ledger=asdict(LedgerConfig()),tolerances=TOLERANCES,predictor_normal_time_scale=1.05,
        scope='Stage 1 physical measurements and ledgers only; no QP/Brake/Yield/refill policy',
        task_credit='zero; native contact storage/dissipation split unverified',
        source='User-transcribed 2026-11-18 nine-page revised formulation equations 1–8; exact PDF not found locally',
        reference='existing 0.10 m periodic out-and-back wiping, not a circular reference',
        actuator_path='raw requested -> existing amplitude clip -> native motor ctrl clip; no baseline slew limiter',
        mechanical_closure='robot kinetic+gravity vs measured actuator/human/native-constraint/passive work; no composite S_T certification',
        quadrature='float64 left rectangle each 0.25 ms physics step; common pre-integration velocity',
        mujoco=mujoco.__version__,numpy=np.__version__,python=platform.python_version())
    write_json(args.out/'configuration.json',config)
    print('BASELINE',flush=True); baseline=baseline_case(args.out/'baseline',duration)
    print('MATCHED',flush=True); matched=ledger_case(args.out/'matched',duration,1.)
    checks=dict(matched_trajectory_untouched=baseline['trajectory_sha256']==matched['trajectory_sha256'])
    report=dict(configuration=config,baseline=baseline,matched=matched,checks=checks)
    if args.mode=='study':
        print('MILD_MISMATCH',flush=True); mismatch=ledger_case(args.out/'mild_mismatch',duration,1.05)
        report['mild_mismatch']=mismatch
        checks['mismatch_observer_does_not_change_plant']=matched['trajectory_sha256']==mismatch['trajectory_sha256']
        checks['mismatch_force_error_measurable']=mismatch['predictor_force_RMS_error_N']>1e-5
        print('PRESCRIBED_FORCE_SIGNS',flush=True)
        report['opposing']=prescribed_sign_case(args.out/'opposing',-1.)
        report['assisting']=prescribed_sign_case(args.out/'assisting',1.)
    cases=['matched']+(['mild_mismatch','opposing','assisting'] if args.mode=='study' else [])
    report['passed']=all(checks.values()) and all(all(report[k]['checks'].values()) for k in cases)
    write_json(args.out/'summary.json',report)
    print(json.dumps({'passed':report['passed'],'output':str(args.out),'checks':checks,
                      'matched':matched['checks']},indent=2),flush=True)
    return 0 if report['passed'] else 2


if __name__=='__main__':
    raise SystemExit(main())
