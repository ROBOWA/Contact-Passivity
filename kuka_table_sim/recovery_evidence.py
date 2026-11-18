"""Independent read-only numeric review of saved Stage4A fixtures; no simulation.

python -m kuka_table_sim.recovery_evidence --results results/NEW --out docs/review.json
"""
import argparse
import hashlib
import json
from pathlib import Path

import numpy as np

from .dual_candidate_study import write
from .energy_state import HybridSnapshot,controller_from_bytes


def collect(root):
    root=Path(root);outer=json.loads((root/'summary.json').read_text())
    checks={};summary={};artifacts=[]
    for name in ['rejoin','insufficient','recontact_fill','recontact_connector']:
        folder=root/name;d=json.loads((folder/'summary.json').read_text())
        ticks=json.loads((folder/'ticks.json').read_text())
        jumps=json.loads((folder/'transfer_jumps.json').read_text())
        audits=json.loads((folder/'funding_audits.json').read_text())
        with np.load(folder/'physical_log.npz') as z:
            a={k:z[k].copy() for k in ['P_a','p_H','E_c','B_H','spill_E_J','spill_H_J','c_T','c_R','t','task_force','human_force','human_point']}
        paid=sum(j['delta_J'] for j in jumps);wa=float(a['P_a'].sum()*.00025);wh=float(a['p_H'].sum()*.00025)
        E0=d['initial_balances_J'][0]+1.;H0=d['initial_balances_J'][1]
        closure=np.array([a['E_c'][-1]-(E0-wa-paid-a['spill_E_J'].sum()),
            a['B_H'][-1]-(H0-wh+paid-a['spill_H_J'].sum())])
        checks[name+'_actual_case_checks']=d['completed'] and all(d['checks'].values())
        checks[name+'_independent_work_and_jump_closure']=bool(np.max(abs(closure))<=1e-10)
        checks[name+'_no_unverified_dissipation_credit']=not np.any(a['c_T']) and not np.any(a['c_R'])
        checks[name+'_paid_jump_directions']=all(j['delta_J']>=0 and abs((j['before_J'][0]-j['after_J'][0])-j['delta_J'])<=1e-12 and abs((j['after_J'][1]-j['before_J'][1])-j['delta_J'])<=1e-12 for j in jumps)
        checks[name+'_paid_joint_proofs']=all(p['joint_post_certificate'] and min(p['post_route_minimum_J'])>=0 and min(p['all_paid_upfront_minimum_J'])>=0 for p in audits)
        threshold_bound=True
        for p in audits:
            end=d['recontact_time_s']
            future=[r for r in ticks if r['t_s']>=p['time_s']-1e-9 and (end is None or r['t_s']<end-1e-9)]
            if future:
                actual=np.maximum(np.array([r['raw_theta_J'] for r in future]),np.array([r['qp_theta_J'] for r in future])).max(axis=0)
                threshold_bound=threshold_bound and bool(np.all(actual<=np.array(p['theta_upper_bound_J'])+1e-10))
        checks[name+'_funding_threshold_bounds_cover_actual_nominal_future']=threshold_bound
        summary[name]=dict(completed=d['completed'],final_mode=d['final_mode'],duration_s=d['duration_s'],
            paid_J=paid,transfer_count=len(jumps),minimum_balances_J=d['minimum_balances_J'],
            work_a_J=wa,work_h_signed_J=wh,work_jump_closure_J=closure,
            maximum_positive_Yield_power_W=d['max_positive_p_H_Yield_W'],positive_Yield_work_J=d['positive_human_work_Yield_J'],
            qp_steps=d['qp_steps'],qp_intervention_steps=d['qp_intervention_steps'],
            handoff_s=d['physical_handoff_s'],recontact_s=d['recontact_time_s'],
            latch_s=d['latch_time_s'],wall_s=d['wall_seconds'],performance=d['performance'],
            human_force_peak_N=float(np.linalg.norm(a['human_force'],axis=1).max()),
            force_range_N=[float(a['task_force'][:,2].min()),float(a['task_force'][:,2].max())])
        if d['recontact_time_s'] is not None:
            tcontact=d['recontact_time_s'];i=int(np.flatnonzero(a['t']>=tcontact-1e-9)[0])
            entry=next(t['actual_balances_J'] for t in ticks if abs(t['t_s']-tcontact)<1e-8)
            reserves=np.maximum(0.,np.max(np.asarray(entry)-np.column_stack((a['E_c']-1.,a['B_H']))[i:],axis=0))
            events=json.loads((folder/'events.json').read_text())
            message=next(e for e in events if e['kind']=='reserve_received' and abs(e['sampled_at']-tcontact)<1e-8)
            predicted=np.array(message['theta_sw_J'])-[.001,.00005]
            checks[name+'_fresh_paired_reserves_match_realized_prefixes']=bool(np.max(abs(predicted-reserves))<=1e-10)
            mode=np.repeat(np.array([r['mode']=='Brake' for r in ticks if r.get('applied')]),4)
            summary[name]['recontact']=dict(predicted_common_reserves_J=predicted,realized_common_reserves_J=reserves,
                positive_Brake_human_work_J=float(np.maximum(a['p_H'][mode],0).sum()*.00025),
                point_at_input_m=a['human_point'][i],initial_anchor_m=a['human_point'][i]+[0,0,.005],
                final_anchor_m=a['human_point'][i]+[0,0,.007],K_N_m=40.,D_Ns_m=5.,
                ramp_s=.15,hold_s=.45,anchor_motion_s=[tcontact+.3,tcontact+.5],scope='one known smooth upward profile on link5 local(0,.04,.12), not a force-ball certificate')
        for file in ['initial.npz','summary.json','ticks.json','physical_log.npz','transfer_jumps.json','funding_audits.json','events.json','contact_events.json']:
            path=folder/file;artifacts.append(dict(path=str(path),bytes=path.stat().st_size,sha256=hashlib.sha256(path.read_bytes()).hexdigest()))
    # Actual start jet; analytic independent endpoint circle differential.
    plan=json.loads((root/'recovery_plan.json').read_text());r=plan['reference']
    source=HybridSnapshot.load(Path(outer['seed'])/'entry.npz')
    ctrl=controller_from_bytes(source.controller,None)
    radius,angle=ctrl.circle.radius_m,ctrl.circle.orientation_rad
    phi,nu,alpha=r['phase_end'],r['rate_end'],r['accel_end']
    e1=np.array([np.cos(angle),np.sin(angle),0.]);e2=np.array([-np.sin(angle),np.cos(angle),0.])
    radial=np.cos(phi)*e1+np.sin(phi)*e2;tangent=-np.sin(phi)*e1+np.cos(phi)*e2
    origin=ctrl.x_ref.copy();origin[2]=r['start_x'][2]
    endpoint=[origin+radius*(radial-e1),radius*nu*tangent,radius*(alpha*tangent-nu*nu*radial)]
    endpoint_errors=[float(np.linalg.norm(np.array(r[k])-v)) for k,v in zip(['end_x','end_v','end_a'],endpoint)]
    closest=min(plan['kinematics'],key=lambda x:abs(x['t_s']-r['t0']))
    start_errors=[float(np.linalg.norm(np.array(r[key])-closest[actual])) for key,actual in zip(['start_x','start_v','start_a'],['actual_x','actual_v','actual_a'])]
    checks['actual_connector_start_jet']=abs(closest['t_s']-r['t0'])<1e-8 and max(start_errors)<=1e-10
    checks['analytic_on_circle_endpoint_jet']=max(endpoint_errors)<=1e-10
    ticks=json.loads((root/'rejoin/ticks.json').read_text())
    handoff=summary['rejoin']['handoff_s'];window=[t for t in ticks if handoff-.1000001<=t['t_s']+.001<=handoff+1e-9 and 'handoff_errors' in t]
    errors=np.array([t['handoff_errors'] for t in window]);bounds=np.array([.005,.003,.01,.25])
    checks['measured_100ms_handoff']=len(window)>=100 and bool(np.all(errors<=bounds+1e-12))
    with np.load(root/'rejoin/physical_log.npz') as z:
        mode=np.repeat(np.array([t['mode']=='Recover' for t in ticks if t.get('applied')]),4)
        zero_s=float(np.sum((z['task_force'][:,2]==0)&mode)*.00025)
    return dict(passed=all(checks.values()),checks=checks,cases=summary,artifacts=artifacts,
        connector=dict(actual_start_jet_error=start_errors,analytic_end_jet_error=endpoint_errors,
            handoff100ms_max_errors=errors.max(axis=0),bounds=bounds,Recover_zero_force_duration_s=zero_s),
        base_commit='7dc7608684ec85c834ce2ff8950f2bbee4d08c6d',
        scope='Discrete0.25ms deterministic evidence; conditional no-human planned route, fresh native verification at known smooth recontact. One-second Stage4 termination Yield coverage, not indefinite protection.',
        preserved_failures=['Stage3 low terminal-budget nohand pilot retained','Stage4 first connector acceleration field was unevaluated; corrected to previous ACTUAL-command native qacc, bad probe retained'],
        next_stage='Full integrated multi-push clip deferred; Stage4A supervisor review first')


def main(argv=None):
    p=argparse.ArgumentParser(description=__doc__);p.add_argument('--results',type=Path,required=True);p.add_argument('--out',type=Path,required=True)
    a=p.parse_args(argv);d=collect(a.results);write(a.out,d)
    print(json.dumps(dict(passed=d['passed'],checks=d['checks']),indent=2))
    return 0 if d['passed'] else 2


if __name__=='__main__':raise SystemExit(main())
