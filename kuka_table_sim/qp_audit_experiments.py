"""Opt-in controlled TCP-speed policy A/B from archived admitted sources.

Uses current executable controller/verification code with identical source,
inputs and all other configuration within a pair. The archived historical
accounting mode is intentionally retained. These direct-force components test
release and post-release Track, not integrated paid Recover/rejoin.
"""
from __future__ import annotations

import argparse
from dataclasses import asdict,replace
import hashlib
import json
from pathlib import Path
import subprocess
from time import perf_counter

import numpy as np

from . import stage10_stress_core as core
from .stage10_stress_inputs import StressCase
from .continuous_demo import write


def sha(path):return hashlib.sha256(Path(path).read_bytes()).hexdigest()


def independent_audit(run,result):
    """Recompute applied metrics from native arrays, separate from trial tails."""
    ticks=json.loads((run/'ticks.json').read_text())
    with np.load(run/'physical_log.npz',allow_pickle=False) as z:
        a={k:z[k].copy() for k in z.files}
    if not len(a.get('t',[])):return dict(native_samples=0,scope='admission refusal, no applied motion')
    if len(a['t'])!=4*len(ticks):raise ValueError('unaligned actual native tape')
    mode=np.repeat(np.asarray([x['mode'] for x in ticks]),4);track=mode=='Track'
    speed=np.linalg.norm(a['verified_tool_velocity'],axis=1);h=.00025
    pe=a['P_a']*h-(a['delta_U_g_J'] if 'delta_U_g_J'in a else 0.)
    credits=(a['c_T']+a['c_R'])*h
    errE=a['E_c']-a['E_c_start']+pe-credits+a['spill_E_J']
    errH=a['B_H']-a['B_H_start']+a['p_H']*h+a['spill_H_J']
    balances=np.array([x.get('actual_balances_J',[np.nan,np.nan]) for x in ticks])
    raw=np.array([x.get('raw_theta_J',[np.nan,np.nan]) for x in ticks])
    active=np.array([x['mode']=='Track' for x in ticks]);margins=balances[active]-raw[active]
    k=int(np.argmax(speed));fn=a['task_force'][:,2]
    out=dict(native_samples=len(mode),fast_samples=len(ticks),initial_time_s=float(a['t'][0]),
        final_time_s=float(a['t_end'][-1]),Track_duration_s=float(track.sum()*h),
        Track_after_release_s=float(np.sum(track & (a['t']>=result['force_profile']['start']+
            2*result['force_profile']['ramp']+result['force_profile']['hold']-1e-10))*h),
        actual_speed_peak_m_s=float(speed[k]),actual_speed_peak_time_s=float(a['t_end'][k]),
        actual_speed_peak_mode=str(mode[k]),Track_speed_peak_m_s=float(speed[track].max()) if track.any() else None,
        min_bE_J=float(min(result['initial_balances_J'][0],a['b_E'].min())),
        min_BH_J=float(min(result['initial_balances_J'][1],a['B_H'].min())),
        min_Track_raw_guard_margins_J=np.nanmin(margins,axis=0).tolist() if len(margins) else None,
        Fn_all_range_N=[float(fn.min()),float(fn.max())],
        Fn_Track_range_N=[float(fn[track].min()),float(fn[track].max())] if track.any() else None,
        Fn_Track_RMS_error_N=float(np.sqrt(np.mean((fn[track]-10.)**2))) if track.any() else None,
        max_joint_speed_rad_s=float(abs(a['qvel']).max()),
        E_native_jump_closure_max_J=float(abs(errE).max()),H_native_jump_closure_max_J=float(abs(errH).max()),
        total_actuator_work_J=float((a['P_a']*h).sum()),total_controller_debit_J=float(pe.sum()),
        total_signed_human_outgoing_work_J=float((a['p_H']*h).sum()),
        total_spill_E_H_J=[float(a['spill_E_J'].sum()),float(a['spill_H_J'].sum())],
        known_force_peak_N=float(np.linalg.norm(a['human_force'],axis=1).max()),
        modes={str(m):float(np.sum(mode==m)*h) for m in np.unique(mode)},
        distinction='All metrics here are actually executed native samples. Hypothetical rejected tails are separate.',
        recovery_scope='post-release Track resumption when achieved; integrated paid Recover not implemented in this direct-force component')
    return out


def run_one(archived,out,*,speed_enabled,track_s=.6,profile=True,case_changes=None):
    archived,out=Path(archived),Path(out)
    out.mkdir(parents=True,exist_ok=False)
    record=json.loads((archived/'summary.json').read_text())['source_record']
    old=json.loads((archived/'config.json').read_text())
    config=type(core.stress_config())(**old['config'])
    config=replace(config,Track_force_low_N=None,tool_speed_m_s=.2 if speed_enabled else None)
    case=replace(StressCase(**old['case']),track_s=track_s,**(case_changes or {}))
    source_dir=Path(__file__).parent
    provenance=dict(schema='kuka-speed-policy-controlled-pair-v1',archive=str(archived.resolve()),
        source_record=record,source_config_sha256=sha(archived/'config.json'),
        source_summary_sha256=sha(archived/'summary.json'),
        code_HEAD=subprocess.check_output(['git','rev-parse','HEAD'],text=True).strip(),
        code_dirty=subprocess.check_output(['git','status','--short'],text=True),
        executed_python_sha256={p.name:sha(p) for p in source_dir.glob('*.py')},
        config=asdict(config),case=asdict(case),
        controlled_changes_from_historical=dict(Track_force_low_N=None,tool_speed_m_s=config.tool_speed_m_s,
            Track_horizon_s=track_s),
        pair_rule='same saved source/phase, force input/amplitude/ramp/hold/release, initial budgets, model, guards and actuator limits; only optional TCP speed acceptance differs within pair',
        accounting_scope='historical whole applied actuator-work ledger retained for this controlled source pair; gravity-settled mode remains separate/selectable')
    write(out/'invocation.json',provenance)
    (out/'source_diff.patch').write_text(subprocess.check_output(['git','diff','--','kuka_table_sim','tests'],text=True))
    certificates=[];first_rejected=[];original=core.certificate
    def capture(sim,hand,commands,cfg):
        cert=original(sim,hand,commands,cfg)
        trace=cert.trace;vel=trace.get('tool_v',np.zeros((0,3)))
        speeds=np.linalg.norm(vel,axis=1)
        row=dict(root_time_s=float(sim.data.time),queued_steps=len(commands),feasible=cert.feasible,
            first_failure=cert.first_failure,trial_peak_speed_m_s=float(speeds.max()) if len(speeds) else None,
            brake_trials=cert.metadata.get('stage10_brake_trials'))
        certificates.append(row)
        if not cert.feasible and not first_rejected:first_rejected.append(cert)
        return cert
    core.certificate=capture
    started=perf_counter()
    try:
        if profile:
            from .runtime_audit import RuntimeAudit
            with RuntimeAudit(out/'timing',label=case.case_id) as audit:
                result=audit.call(core.run_applied_case,record,case,out/'run',config)
            audit.save(result_metadata=dict(source=str(archived.resolve()),speed_enabled=speed_enabled,
                track_s=track_s,outcome=result['outcome'],metrics=result['metrics']))
        else:result=core.run_applied_case(record,case,out/'run',config)
    finally:core.certificate=original
    wrapper_wall_s=perf_counter()-started
    write(out/'certificate_calls.json',certificates)
    if first_rejected:
        cert=first_rejected[0]
        keys=('t','t_end','q','v','tool','tool_v','Fn','Fn_end','tau_a','balances','debit','Pa','pH','human_force','human_point','human_v','phase')
        np.savez_compressed(out/'first_rejected_tail.npz',**{k:cert.trace[k] for k in keys if k in cert.trace})
        s=cert.snapshots[0]
        np.savez_compressed(out/'first_rejected_root.npz',state=s.state,previous=s.previous,
            balances=s.balances,commands=cert.commands)
    audit_data=independent_audit(out/'run',result)
    audit_data.update(outcome=result['outcome'],final_mode=result['final_mode'],
        first_failure=result['first_failure'],first_unexpected_failure=result['first_unexpected_failure'],
        events=result['events'],solver_status_counts=result['solver_status_counts'],
        applied_QP_steps_over_01Nm=result['metrics']['applied_QP_steps_over_01Nm'],
        max_delta_tau_Nm=result['metrics']['max_delta_tau_Nm'],wrapper_wall_s=wrapper_wall_s,
        max_speed_in_returned_certificate_trace_m_s=max([x['trial_peak_speed_m_s'] for x in certificates if x['trial_peak_speed_m_s'] is not None],default=None),
        returned_certificate_trace_scope='Rejected terminal traces are truncated by certify_route; this maximum may cover only the queued prefix. Full rejected backups are separately reconstructed/captured before truncation.',
        remaining_physical_metrics={k:result['metrics'].get(k) for k in
            ('actual_torque_utilization','slew_utilization','joint_position_margin_min_rad','tool_workspace_margin_min_m','track_path_RMS_m','model_prefix_debit_error_max_J')})
    write(out/'independent_audit.json',audit_data)
    write(out/'artifact_manifest.json',dict(files=[dict(path=str(p.resolve()),bytes=p.stat().st_size,sha256=sha(p))
        for p in out.rglob('*') if p.is_file() and p.name!='artifact_manifest.json']))
    return audit_data


def run_stage13_profile(archived,out):
    """Current gravity-settled, actual active-correction/near-H-guard fixture."""
    from . import stage9_study
    from .stage13_study import GridConfig,initialize
    from .stage12_planar import make_episode
    from .runtime_audit import RuntimeAudit
    archived,out=Path(archived),Path(out);out.mkdir(parents=True,exist_ok=False)
    cfg=GridConfig(**json.loads((archived/'config.json').read_text())['config'])
    cfg=replace(cfg,tool_speed_m_s=None,Track_force_low_N=None)
    write(out/'invocation.json',dict(config=asdict(cfg),source=str(archived.resolve()),
        source_config_sha256=sha(archived/'config.json'),
        source_HEAD=subprocess.check_output(['git','rev-parse','HEAD'],text=True).strip(),
        executed_python_sha256={p.name:sha(p) for p in Path(__file__).parent.glob('*.py')},
        scope='new short native source-initialized component, same source banks/point/input; no integration-state injection during run; revised speed policy'))
    with RuntimeAudit(out/'timing',label='stage13_S5_D1_current_disabled') as audit:
        raw=audit.call(stage9_study.run,out/'run',cfg,initialize_fn=lambda c:initialize(c,out/'run'),episode_factory=make_episode)
    audit.save(result_metadata=raw)
    ticks=json.loads((out/'run/ticks.json').read_text())
    events=json.loads((out/'run/events.json').read_text())
    with np.load(out/'run/physical_log.npz',allow_pickle=False) as z:
        n=len(z['t']);ec=z['E_c']-z['E_c_start']+z['W_E_debit_J']+z['spill_E_J']
        hc=z['B_H']-z['B_H_start']+z['p_H']*.00025+z['spill_H_J']
        data=dict(native_samples=n,min_bE_J=float(z['b_E'].min()),min_BH_J=float(z['B_H'].min()),
            E_native_jump_closure_max_J=float(abs(ec).max()),H_native_jump_closure_max_J=float(abs(hc).max()),
            force_max_N=float(z['task_force'][:,2].max()),max_joint_speed_rad_s=float(abs(z['qvel']).max()),
            source_scope='actual original-model native execution of new component; signed conservative gravity settlement')
    data.update(first_failure=raw.get('first_failure'),prefix_verified=raw.get('prefix_verified'),
        component_prefix_passed=bool(raw.get('prefix_verified') and raw.get('first_failure') is None),
        full_mission_passed=bool(raw.get('passed',False)),
        observation_scope='finite Stage13 component stops in Brake; no actual strict Yield/paid Recover completion claimed',
        actual_H_guard=[e for e in events if e['kind']=='human_guard_brake'],
        actual_QP_over_01Nm_ticks=sum(x.get('mode')=='Track' and x.get('qp_delta_peak_Nm',0)>.01 for x in ticks),
        nominal_ticks=sum(x.get('mode')=='Track' and x.get('qp_delta_peak_Nm',0)<=.01 for x in ticks),
        raw_summary=str((out/'run/summary.json').resolve()))
    write(out/'independent_audit.json',data)
    return data


def main(argv=None):
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('--source',type=Path,required=True);p.add_argument('--out',type=Path,required=True)
    p.add_argument('--kind',choices=('speed','stage13'),default='speed')
    p.add_argument('--policy',choices=('old-enabled','disabled'),required=True)
    p.add_argument('--track-s',type=float,default=.6);p.add_argument('--no-profile',action='store_true')
    a=p.parse_args(argv)
    r=(run_stage13_profile(a.source,a.out) if a.kind=='stage13' else
        run_one(a.source,a.out,speed_enabled=a.policy=='old-enabled',track_s=a.track_s,profile=not a.no_profile))
    print(json.dumps({k:r.get(k) for k in ('outcome','Track_duration_s','Track_after_release_s','first_unexpected_failure','actual_speed_peak_m_s','min_bE_J','min_BH_J')},default=str))


if __name__=='__main__':main()
