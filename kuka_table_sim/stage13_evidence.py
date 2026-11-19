"""Saved native evidence for the Stage13 matched port/direction sweep.

This module never advances dynamics, changes a bank or infers a guard from a
plot. A safe executed prefix and a completed scenario are separate outcomes.
"""
from __future__ import annotations

import argparse
import csv
import json
from pathlib import Path

import numpy as np

from .stage12_evidence import sha,load,intervals,guard_records,rejection_records


def active_samples(t,t_end,force,inputs,tolerance_N=1e-6):
    """Complete actually applied substeps inside a window, with nonzero force.

    The force recorded at native start is the force actually held over that
    integration substep. Zero-force scheduled endpoints are never video frames.
    """
    t,te,F=map(np.asarray,(t,t_end,force))
    if t.ndim!=1 or te.shape!=t.shape or F.shape!=(len(t),3):
        raise ValueError('aligned native time/end/3D force required')
    if not np.isfinite(t).all() or not np.isfinite(te).all() or not np.isfinite(F).all():
        raise ValueError('finite actually applied samples required')
    if np.any(te<=t) or np.any(np.diff(t)<=0) or tolerance_N<0 or not np.isfinite(tolerance_N):
        raise ValueError('strict native clock and finite nonnegative force tolerance required')
    window=np.zeros(len(t),bool)
    for episode in inputs:
        lo,hi=float(episode['time_s']),float(episode['end_s'])
        if not np.isfinite([lo,hi]).all() or hi<=lo:raise ValueError('valid input window required')
        window|=(t>=lo-1e-10)&(t<hi-1e-10)&(te<=hi+1e-10)
    return window&(np.linalg.norm(F,axis=1)>tolerance_N)


def active_bouts(mask,t,t_end):
    result=intervals(mask,t,t_end)
    groups=np.split(np.flatnonzero(mask),np.flatnonzero(np.diff(np.flatnonzero(mask))>1)+1)
    groups=[g for g in groups if len(g)]
    for record,ids in zip(result,groups):
        record.update(first_native_index=int(ids[0]),last_native_index=int(ids[-1]),
            native_stop_exclusive=int(ids[-1]+1))
    return result


def closest_H(ticks,modes=('Track',)):
    """Use one actual settled fast tick, never independently selected extrema."""
    ids=[i for i,row in enumerate(ticks) if modes is None or row['mode'] in modes]
    if not ids:return None
    j=min(ids,key=lambda i:float(ticks[i]['actual_balances_J'][1]-ticks[i]['raw_theta_J'][1]))
    row=ticks[j];bh=float(row['actual_balances_J'][1]);raw=float(row['raw_theta_J'][1]);R=float(row['reserves_J'][1])
    return dict(time_s=float(row['t_s']),mode=row['mode'],BH_J=bh,raw_switch_J=raw,
        R_H_J=R,eta_H_J=raw-R,shaped_QP_H_J=float(row['theta_qp_J'][1]),margin_J=bh-raw,
        reserve_order=row.get('reserve_order'),reserve_age_s=row.get('reserve_age_s'),
        definition='same settled actual fast-tick BH minus same-time RAW switch')


def stop_cause(events,attempts,summary):
    """Preserve the causal proposal stage behind generic fallback labels."""
    guards=[x for x in events if x.get('kind') in ('human_guard_brake','controller_guard_terminal_latch')]
    rejections=rejection_records(attempts)
    possibilities=[]
    for event in guards:
        possibilities.append(dict(time_s=float(event['time']),category='H_guard' if event['kind']=='human_guard_brake' else 'E_guard',event=event))
    for row in rejections:
        category=row['category'];reason=str(row.get('reason','')).lower()
        if category=='nominal_reference_domain_failure':category='SEARCH_nominal_contact_quality_domain'
        elif 'infeasible' in reason:category='QP_infeasibility_requires_independent_hard_diagnostic'
        elif 'timeout' in reason:category='QP_timeout'
        elif 'solve' in reason and category=='other_rejected_proposal':category='QP_numeric_or_solve_failure'
        possibilities.append(dict(time_s=float(row['actual_dispatch_time_s']),category=category,proposal=row))
    if possibilities:return min(possibilities,key=lambda x:x['time_s'])
    if summary.get('first_failure') is not None:
        return dict(time_s=summary.get('end_time_s'),category='halt_or_admission_failure',reason=summary['first_failure'])
    return dict(time_s=summary.get('end_time_s'),category='observation_horizon',reason='no stop event observed')


def _site_record(config,sites_path=None):
    if sites_path is None:return None
    doc=json.loads(Path(sites_path).read_text());sites=doc.get('sites',doc.get('candidates',[]))
    values=sites.values() if isinstance(sites,dict) else sites
    for site in values:
        body=site.get('body');local=site.get('local_m',site.get('local'))
        if body==config['human_body'] and local is not None and np.allclose(local,config['human_local'],atol=1e-12,rtol=0):return site
    raise ValueError('declared physical port not present in audited sites manifest')


def port_readback(model_path,a,config,inputs):
    """Independent FK/JH checks of actual point and applied generalized power."""
    import mujoco
    model=mujoco.MjModel.from_binary_path(str(model_path));data=mujoco.MjData(model)
    body=config['human_body'];local=np.asarray(config['human_local'],float);bid=model.body(body).id
    J=np.empty((3,model.nv));errors=dict(point_m=0.,velocity_m_s=0.,generalized_power_W=0.)
    initial=None;peak_i=int(np.argmax(np.linalg.norm(a['human_force'],axis=1)))
    peak=None
    for i,(q,v,F) in enumerate(zip(a['q'],a['qvel'],a['human_force'])):
        data.qpos[:]=q;data.qvel[:]=v;mujoco.mj_kinematics(model,data);mujoco.mj_comPos(model,data)
        point=data.xpos[bid]+data.xmat[bid].reshape(3,3)@local
        mujoco.mj_jac(model,data,J,None,point,bid);velocity=J@v;generalized=J.T@F
        errors['point_m']=max(errors['point_m'],float(abs(point-a['human_point'][i]).max()))
        errors['velocity_m_s']=max(errors['velocity_m_s'],float(abs(velocity-a['human_velocity'][i]).max()))
        errors['generalized_power_W']=max(errors['generalized_power_W'],abs(float(generalized@v)-float(a['human_generalized_power'][i])))
        if i==0:initial=dict(world_point_m=point.tolist(),J_H=J.tolist(),J_H_sha256=__import__('hashlib').sha256(J.tobytes()).hexdigest())
        if i==peak_i:peak=dict(native_index=i,force_world_N=F.tolist(),generalized_torque_Nm=generalized.tolist(),generalized_norm_Nm=float(np.linalg.norm(generalized)))
    mapping=float(abs(a['jacobian_mapping_error']).max()) if 'jacobian_mapping_error' in a else None
    binding=all(ep.get('body')==body and np.array_equal(np.asarray(ep.get('local')),local) for ep in inputs)
    return dict(body=body,local_m=local.tolist(),errors=errors,initial=initial,at_peak_force=peak,
        actual_recorded_generalized_mapping_error=mapping,input_body_local_binding=binding,
        passed=bool(binding and max(errors.values())<=1e-10 and mapping is not None and mapping<=1e-10),
        scope='actual native observer checked whole applied qfrc vector against JH^T F; independent saved FK/JH verifies point/velocity/generalized power, not animation labels')


def audit(source,out,*,sites_path=None,force_tolerance_N=1e-6,video_force_tolerance_N=.001):
    from .stage12_evidence import audit as base_audit,native_geometry,actual_qp
    source,out=map(Path,(source,out))
    if out.exists():raise FileExistsError(out)
    model=source/'native_model.mjb';config,ticks,events,inputs,a=load(source)
    original_path=out.with_name(out.stem+'_planar.json')
    prior=base_audit(source,original_path,model_path=model)
    native=json.loads(Path(prior['native_audit']['path']).read_text())
    site=_site_record(config,sites_path);port=port_readback(model,a,config,inputs)
    site_doc=None if sites_path is None else json.loads(Path(sites_path).read_text())
    mask=active_samples(a['t'],a['t_end'],a['human_force'],inputs,force_tolerance_N)
    video_mask=active_samples(a['t'],a['t_end'],a['human_force'],inputs,video_force_tolerance_N)
    geometry=native_geometry(model,a,config,inputs);surface=geometry['surface_force_dot'][mask]
    modes=np.repeat(np.asarray([x['mode'] for x in ticks]),4);track=modes=='Track'
    phase=np.repeat(np.asarray([x.get('phase',np.nan) for x in ticks]),4)
    orientation=float(json.loads((source/'config.json').read_text()).get('circle',{}).get('orientation_rad',0.))
    tangent=np.c_[-np.sin(phase+orientation),np.cos(phase+orientation),np.zeros(len(phase))]
    vt=np.einsum('ij,ij->i',geometry['TCP_velocity'],tangent)
    delta,eligible,error=actual_qp(ticks,a['tau_a']);eligible=np.repeat(eligible,4);delta=np.repeat(delta,4)
    Fn=a['task_force']@geometry['normal'];contact=Fn>.001
    qual=mask&track&eligible&(delta>.01)&(vt>.2*(2*np.pi*.1/30))&contact
    attempts=json.loads((source/'attempts.json').read_text()) if (source/'attempts.json').exists() else []
    summary=json.loads((source/'summary.json').read_text());force=np.linalg.norm(a['human_force'],axis=1)
    nonzero_ids=np.flatnonzero(mask);bouts=active_bouts(mask,a['t'],a['t_end'])
    finite=np.isfinite(force).all() and np.isfinite(vt).all()
    checks=dict(independent_native_planar_audit=bool(prior['passed']),
        physical_material_point_actor=port['passed'],all_values_finite=bool(finite),
        source_Track_lower_disabled=config.get('Track_force_low_N',6.) is None,
        actual_full_H_admission=abs(float(config['B_H0_J'])-.008)<=1e-12,
        model_surface_site_bound=sites_path is None or bool(site is not None and
            site_doc.get('model_sha256')==sha(model) and
            site.get('visual_surface_ray_check',{}).get('passed') is True and
            site.get('native_collision_normal_probe',{}).get('outward_increases_signed_distance') is True and
            np.allclose(site['normal_local'],config['human_surface_normal_local'],atol=1e-12,rtol=0)),
        actual_force_plane=bool(abs(a['human_force']@geometry['normal']).max(initial=0.)<=1e-9),
        post_limit_QP_readback=error<=1e-9)
    active_contact=mask&contact
    first=stop_cause(events,attempts,summary)
    result=dict(schema='stage13-independent-native-case-v1',passed=all(checks.values()),checks=checks,
        reader=dict(path=str(Path(__file__).resolve()),sha256=sha(__file__)),
        source=str(source.resolve()),config=config,case_summary=summary,
        site_geometry_record=site,sites_manifest=None if sites_path is None else dict(path=str(Path(sites_path).resolve()),sha256=sha(sites_path)),
        independent_planar_audit=dict(path=str(original_path.resolve()),sha256=sha(original_path)),
        native_audit=prior['native_audit'],port=port,first_stop=first,
        active_definition=dict(force_norm_greater_than_N=force_tolerance_N,window='recorded scheduled activity, complete native substep, actual applied nonzero force',native_step_s=.00025),
        active_bouts=bouts,active_native_samples=int(mask.sum()),active_duration_s=float(mask.sum()*.00025),
        video_active_definition=dict(force_norm_greater_than_N=video_force_tolerance_N,scope='readback crop only, no force/controller change'),
        video_active_bouts=active_bouts(video_mask,a['t'],a['t_end']),video_active_native_samples=int(video_mask.sum()),
        video_active_duration_s=float(video_mask.sum()*.00025),
        active_force_peak_N=float(force[mask].max()) if mask.any() else None,
        active_force_RMS_N=float(np.sqrt(np.mean(force[mask]**2))) if mask.any() else None,
        actual_peak_force_direction_world=None if not mask.any() else (a['human_force'][nonzero_ids[np.argmax(force[mask])]]/force[mask].max()).tolist(),
        maximum_force_dot_table_normal_N=float(abs(a['human_force']@geometry['normal']).max(initial=0.)),
        surface_projection_range_N=[float(surface.min()),float(surface.max())] if len(surface) else None,
        inward_fraction=float(np.mean(surface<-1e-9)) if len(surface) else None,
        outward_fraction=float(np.mean(surface>1e-9)) if len(surface) else None,
        surface_scope='audited surface normal rotates with actual named body; bilateral virtual hand may pull, no unilateral claim',
        Fn_active_range_N=[float(Fn[mask].min()),float(Fn[mask].max())] if mask.any() else None,
        Fn_active_Track_range_N=[float(Fn[mask&track].min()),float(Fn[mask&track].max())] if (mask&track).any() else None,
        active_positive_task_contact_samples=int(active_contact.sum()),active_positive_task_contact_duration_s=float(active_contact.sum()*.00025),
        active_task_contact_fraction=float(active_contact.sum()/mask.sum()) if mask.any() else None,
        actual_QP_progress_contact_samples=int(qual.sum()),actual_QP_progress_contact_duration_s=float(qual.sum()*.00025),
        actual_QP_progress_contact_bouts=active_bouts(qual,a['t'],a['t_end']),
        actual_QP_peak_Nm=float(delta[mask&track].max(initial=0.)),
        qualifying_TCP_tangent_range_m_s=[float(vt[qual].min()),float(vt[qual].max())] if qual.any() else None,
        closest_Track_H_margin=closest_H(ticks),closest_all_modes_H_margin=closest_H(ticks,None),
        H_guard=prior['actual_H_guard'],actual_guard_events=prior['actual_guard_events'],
        minimum_BE_J=float(a['b_E'].min()),minimum_BH_J=float(a['B_H'].min()),
        active_signed_outgoing_work_J=float(a['p_H'][mask].sum()*.00025),
        total_signed_outgoing_work_J=float(a['p_H'].sum()*.00025),
        positive_outgoing_work_J=float(np.maximum(a['p_H'],0).sum()*.00025),
        E_to_H_paid_J=native['paid_J'],E_spill_J=native['spill_E_J'],H_spill_J=native['spill_H_J'],
        logged_closure_max_J=float(abs(a['ledger_error']).max()),independent_closure_max_J=native['max_chronological_closure_J'],
        physical=native['physical']['metrics'],
        source_hashes={name:sha(source/name) for name in ('config.json','inputs.json','physical_log.npz','ticks.json','events.json','initial.npz','summary.json')},
        native_steps=len(a['t']),actual_interval_s=[float(a['t'][0]),float(a['t_end'][-1])],
        scope='new actually applied independent finite trial; prefix audit pass is not scenario completion or a formal/unknown-input/hardware guarantee')
    out.parent.mkdir(parents=True,exist_ok=True);out.write_text(json.dumps(result,indent=2,allow_nan=False)+'\n');return result


def summarize(plan_path,out,*,sites_path=None):
    plan=json.loads(Path(plan_path).read_text());rows=[];initials=[];admission=[]
    for cell in plan['cases']:
        run=Path(cell['run_path']);meta=dict(case_id=cell['case_id'],site_id=cell['site_id'],direction_id=cell['direction_id'],phase_id=cell.get('phase_id','main'),run_path=str(run.resolve()))
        if not (run/'physical_log.npz').exists() or not (run/'ticks.json').exists():
            failure=next((json.loads((run/f).read_text()) for f in ('summary.json','first_failure.json') if (run/f).exists()),None)
            rows.append(dict(**meta,status='no_actual_native_prefix',failure=failure,active_native_samples=0));continue
        dst=run/'independent_stage13_audit.json'
        if dst.exists() and json.loads(dst.read_text()).get('reader',{}).get('sha256')!=sha(__file__):
            dst=run/'independent_stage13_final_audit.json'
        result=json.loads(dst.read_text()) if dst.exists() else audit(run,dst,sites_path=sites_path)
        summary=result['case_summary'];pulse=json.loads((run/'inputs.json').read_text())
        meta.update(status='complete_bounded_observation' if summary.get('first_failure') is None else 'failed_fixture_prefix_retained',
            audit_passed=result['passed'],active_native_samples=result['active_native_samples'],active_duration_s=result['active_duration_s'],
            video_active_native_samples=result['video_active_native_samples'],video_active_duration_s=result['video_active_duration_s'],
            actual_interval_s=result['actual_interval_s'],body=result['port']['body'],local_m=result['port']['local_m'],
            initial_world_point_m=result['port']['initial']['world_point_m'],initial_J_H_sha256=result['port']['initial']['J_H_sha256'],
            requested_direction_world=cell['direction_world'],actual_peak_force_direction_world=result['actual_peak_force_direction_world'],
            measured_force_peak_N=result['active_force_peak_N'],measured_force_RMS_N=result['active_force_RMS_N'],
            max_abs_force_dot_table_normal_N=result['maximum_force_dot_table_normal_N'],
            inward_fraction=result['inward_fraction'],outward_fraction=result['outward_fraction'],
            Fn_active_range_N=result['Fn_active_range_N'],Fn_active_Track_range_N=result['Fn_active_Track_range_N'],
            active_contact_fraction=result['active_task_contact_fraction'],active_contact_samples=result['active_positive_task_contact_samples'],
            active_contact_duration_s=result['active_positive_task_contact_duration_s'],
            first_stop=result['first_stop'],H_guard=result['H_guard'],
            minimum_H_mJ=result['minimum_BH_J']*1e3,minimum_E_J=result['minimum_BE_J'],closest_Track_H=result['closest_Track_H_margin'],
            QP_progress_contact_ms=result['actual_QP_progress_contact_duration_s']*1e3,QP_peak_Nm=result['actual_QP_peak_Nm'],
            signed_WH_J=result['total_signed_outgoing_work_J'],active_signed_WH_J=result['active_signed_outgoing_work_J'],
            E_paid_J=result['E_to_H_paid_J'],H_spill_J=result['H_spill_J'],closure_J=result['independent_closure_max_J'],
            physical=result['physical'],source_admission_E_J=result['config']['b_E0_J'],source_admission_H_J=result['config']['B_H0_J'],
            planned_input_interval_s=[pulse[0]['time_s'],pulse[0]['end_s']] if pulse else None,
            actual_first_failure=summary.get('first_failure'),audit=dict(path=str(dst.resolve()),sha256=sha(dst)))
        rows.append(meta)
        if cell.get('phase_id','main')=='main':initials.append((cell['case_id'],run/'initial.npz'))
    matched=dict(compared_cases=[x[0] for x in initials],initial_array_byte_equal={},scope='main-grid physical/controller/previous-applied command/banks before changed site/direction; excludes intentionally changed phase control')
    if initials:
        with np.load(initials[0][1],allow_pickle=False) as z:reference={k:z[k].copy() for k in z.files}
        for case,path in initials:
            with np.load(path,allow_pickle=False) as z:matched['initial_array_byte_equal'][case]=set(z.files)==set(reference) and all(z[k].tobytes()==reference[k].tobytes() for k in reference)
    site_first={r['site_id']:r for r in rows if r.get('initial_world_point_m') is not None and r['phase_id']=='main'}
    pairs=[]
    for i,(left,a) in enumerate(site_first.items()):
        for right,b in list(site_first.items())[i+1:]:
            pairs.append(dict(sites=[left,right],world_point_distance_m=float(np.linalg.norm(np.asarray(a['initial_world_point_m'])-b['initial_world_point_m'])),Jacobian_hashes_distinct=a['initial_J_H_sha256']!=b['initial_J_H_sha256']))
    result=dict(schema='stage13-matched-native-sweep-v1',cases=rows,matched_main_admission=matched,distinct_port_pairs=pairs,
        intended_cases=len(plan['cases']),native_cases=sum('audit_passed' in x for x in rows),
        H_guard_cases=[r['case_id'] for r in rows if r.get('H_guard') is not None],
        reader=dict(path=str(Path(__file__).resolve()),sha256=sha(__file__)),plan=dict(path=str(Path(plan_path).resolve()),sha256=sha(plan_path)),
        scope='one genuine executed trial per declared cell; safe native-prefix audits and scenario failures remain separate; no uniform envelope or hardware/continuous theorem')
    out=Path(out);out.parent.mkdir(parents=True,exist_ok=True);out.write_text(json.dumps(result,indent=2,allow_nan=False)+'\n')
    fields=('case_id','site_id','direction_id','phase_id','status','measured_force_peak_N','max_abs_force_dot_table_normal_N','minimum_H_mJ','QP_progress_contact_ms','active_contact_fraction')
    with out.with_suffix('.csv').open('w',newline='') as f:
        writer=csv.DictWriter(f,fields);writer.writeheader();writer.writerows({k:r.get(k) for k in fields} for r in rows)
    summary_plot(result,out.with_suffix('.png'))
    return result


def summary_plot(result,out):
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    rows=[r for r in result['cases'] if 'audit_passed' in r]
    labels=[r['case_id'] for r in rows];x=np.arange(len(rows))
    fig,axes=plt.subplots(4,1,figsize=(12,11),sharex=True,constrained_layout=True)
    axes[0].bar(x,[r['measured_force_peak_N'] or 0 for r in rows],color='#bd4d83');axes[0].set(ylabel='Actual peak |FH| [N]')
    axes[1].bar(x,[r['minimum_H_mJ'] for r in rows],color='#7752a5');axes[1].axhline(0,color='black',lw=.7);axes[1].set(ylabel='Native H minimum [mJ]')
    margins=[None if r['closest_Track_H'] is None else r['closest_Track_H']['margin_J']*1e3 for r in rows]
    axes[2].bar(x,[np.nan if q is None else q for q in margins],color='#dc8c2a');axes[2].axhline(0,color='black',lw=.7);axes[2].set(ylabel='Actual Track BH−RAW [mJ]')
    axes[3].bar(x,[r['QP_progress_contact_ms'] for r in rows],color='#228b97');axes[3].set(ylabel='QP + progress + contact [ms]',xticks=x,xticklabels=labels)
    for ax in axes:ax.grid(axis='y',alpha=.2)
    axes[-1].tick_params(axis='x',rotation=30)
    fig.suptitle('Stage13 actual matched ports / horizontal directions\nRaw same-time margins; distinct phase control labeled P50; no guard inferred from a bar')
    fig.savefig(out,dpi=145);plt.close(fig)


def main(argv=None):
    p=argparse.ArgumentParser(description=__doc__);sub=p.add_subparsers(dest='command',required=True)
    q=sub.add_parser('audit');q.add_argument('--results',required=True,type=Path);q.add_argument('--out',required=True,type=Path);q.add_argument('--sites',type=Path)
    q=sub.add_parser('summarize');q.add_argument('--plan',required=True,type=Path);q.add_argument('--out',required=True,type=Path);q.add_argument('--sites',type=Path)
    a=p.parse_args(argv)
    result=audit(a.results,a.out,sites_path=a.sites) if a.command=='audit' else summarize(a.plan,a.out,sites_path=a.sites)
    print(json.dumps({k:result.get(k) for k in ('passed','active_duration_s','active_force_peak_N','minimum_BH_J','first_stop','intended_cases','native_cases','H_guard_cases')}))


if __name__=='__main__':main()
