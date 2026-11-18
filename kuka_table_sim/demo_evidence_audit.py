"""Read-only compact audit of saved actual demo prefixes; no simulation."""
import argparse
import json
from pathlib import Path

import numpy as np


def _read(folder,name,default):
    path=folder/name
    return json.loads(path.read_text()) if path.exists() else default


def _failure(value):
    if not isinstance(value,dict):return value
    result={k:value[k] for k in ('stage','reason','time_s','status','first_failure') if k in value}
    if 'detail' in value:result['detail']=_failure(value['detail'])
    if 'qp' in value:
        qp=value['qp'];result['qp']={k:qp[k] for k in ('status','delta_peak_Nm','truth_reasons') if k in qp}
        diag=qp.get('diagnostics',{})
        result['qp']['solver']={k:diag[k] for k in ('level1_status','level2_status','level2_status_code') if k in diag}
    return result


def audit_folder(folder,*,torque_epsilon_Nm=.01,native_step_s=.00025):
    folder=Path(folder);rows=_read(folder,'ticks.json',[]);events=_read(folder,'events.json',[])
    inputs=_read(folder,'inputs.json',[]);attempts=_read(folder,'attempts.json',[])
    config=_read(folder,'config.json',{}).get('config',{})
    summary=_read(folder,'summary.json',{});checkpoint=_read(folder,'checkpoint.json',{})
    applied=[r for r in rows if r.get('mode') in ('Track','Recover') and not r.get('pending_command',False)]
    corrections=[r for r in applied if r.get('qp_delta_peak_Nm',0)>torque_epsilon_Nm]
    interesting={'candidate_failure','human_guard_brake','controller_guard_terminal_latch',
        'controller_funding_terminal_latch','strict_fixed_yield_entry','verified_recover_started',
        'verified_recover_handoff_track','halted_failed_fixture'}
    transitions=[dict(time_s=e['time'],kind=e['kind'],reason=e.get('reason'),
                      failure=e.get('first_failure')) for e in events if e['kind'] in interesting]
    compact=[]
    for transition in transitions:
        if compact and all(compact[-1].get(k)==transition.get(k) for k in ('kind','reason','failure')):
            compact[-1]['repeat_count']=compact[-1].get('repeat_count',1)+1
            compact[-1]['last_time_s']=transition['time_s']
        else:compact.append(dict(transition))
    result=dict(folder=str(folder),finished='passed' in summary,passed=summary.get('passed'),
        first_failure=_failure(summary.get('first_failure')),checkpoint=checkpoint,
        fast_rows=len(rows),last_tick_s=rows[-1]['t_s'] if rows else None,
        modes=sorted({r['mode'] for r in rows}),applied_corrections=len(corrections),
        correction_epsilon_Nm=torque_epsilon_Nm,
        correction_peak_Nm=max([r.get('qp_delta_peak_Nm',0) for r in applied],default=0.),
        pending_rows=sum(bool(r.get('pending_command',False)) for r in rows),
        inputs=[dict(name=i.get('name'),time_s=i.get('time_s')) for i in inputs],
        transitions=compact,episodes={})
    for index,episode in enumerate(inputs):
        start=episode['time_s'];end=episode.get('end_s',
            inputs[index+1]['time_s'] if index+1<len(inputs) else float('inf'))
        active=[r for r in corrections if start<=r['t_s']<end]
        branch=[e for e in transitions if start-1e-9<=e['time_s']<end
                and e['kind'] in ('candidate_failure','human_guard_brake','controller_guard_terminal_latch')]
        attempt=next((a for a in attempts if start-1e-9<=a.get('time_s',-1)<end
                      and a.get('reason')=='proposal_rejected_stored_fallback'),None)
        result['episodes'][episode['name']]=dict(applied_corrections=len(active),
            window_end_s=end if np.isfinite(end) else None,
            scope='declared_input_window' if 'end_s' in episode else 'until_next_input_no_end_logged',
            first_correction_s=active[0]['t_s'] if active else None,
            first_guard_or_fault=branch[0] if branch else None,
            first_proposal_rejection=_failure(attempt))
    times=np.asarray([r['t_s'] for r in rows]);qp=np.asarray([r['theta_qp_J'] for r in rows if 'theta_qp_J' in r])
    if len(times)==len(qp) and len(rows)>1:
        gamma=np.array([config.get('gamma_E_J_s',float('nan')),config.get('gamma_H_J_s',float('nan'))])
        if np.all(np.isfinite(gamma)):
            excess=np.abs(np.diff(qp,axis=0))-np.diff(times)[:,None]*gamma
            result['shaping_rate_excess_max_J']=np.max(excess,axis=0).tolist()
    priority=[]
    for r in rows:
        raw=r.get('raw_theta_J');balance=r.get('actual_balances_J')
        if raw is not None and balance is not None and balance[0]<=raw[0] and r.get('guard')!='controller':
            priority.append(r['t_s'])
    result['E_guard_priority_violations_s']=priority
    transfers=_read(folder,'transfers.json',[])
    result['transfers']=dict(count=len(transfers),amount_J=sum(r['delta_J'] for r in transfers),
        during_contact=sum(bool(r.get('contact_active')) for r in transfers),
        conservation_max_J=max([abs(r.get('sum_error_J',0.)) for r in transfers],default=0.))
    path=folder/'physical_log.npz'
    if path.exists():
        with np.load(path) as log:
            pH=log['p_H'];dt=native_step_s
            result['physical']=dict(native_rows=len(log['t']),last_native_end_s=float(log['t_end'][-1]),
                minimum_balances_J=[float(log['b_E'].min()),float(log['B_H'].min())],
                closure_max_J=float(np.abs(log['ledger_error']).max()),
                human_signed_work_J=float(pH.sum()*dt),
                human_outgoing_work_J=float(np.maximum(pH,0).sum()*dt),
                human_incoming_work_J=float(np.maximum(-pH,0).sum()*dt),
                human_force_peak_N=float(np.linalg.norm(log['human_force'],axis=1).max()),
                sample_dt_max_error_s=float(np.max(abs(log['t_end']-log['t']-dt))))
            result['coherent_saved_prefix']=(len(log['t'])==4*len(rows) and bool(rows)
                and abs(float(log['t_end'][-1])-rows[-1]['t_s']-.001)<1e-8)
    return result


def main(argv=None):
    p=argparse.ArgumentParser();p.add_argument('folder');a=p.parse_args(argv)
    print(json.dumps(audit_folder(a.folder),sort_keys=True,allow_nan=False))


if __name__=='__main__':main()
