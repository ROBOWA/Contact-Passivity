"""Readback-only followup: common Track clocks, exact rejected node and force chronology.

No study run, tuning, execution-policy change or controller source mutation.
Private native advances only replay stored commands or the exact recorded
one-step uncommitted proposal. Row deletion is explicitly a diagnostic LP.
"""
from pathlib import Path
from dataclasses import asdict
import csv
import json
import numpy as np
from scipy.optimize import linprog
from scripts.audit_c_behavior_pairs import OUT,write,sha
from scripts.diagnose_c_behavior_pairs import restore_actual
from kuka_table_sim.continuous_demo import state,physical_nominal,advance_private,Predictor
from kuka_table_sim.common_brake import CommonBrakeRollout,BrakeConfig
from kuka_table_sim.dual_fast_step import FastReplay,snapshot_signature
from kuka_table_sim.compliant_yield import apply_torque_limits
from kuka_table_sim.stage9_candidate import realized_candidate
from kuka_table_sim.dual_candidate_qp import advance_shaping
from kuka_table_sim.force_field import canonical
from kuka_table_sim.stage5_feasibility import HardProblem,expanded_rows
from kuka_table_sim.energy_state import HybridSnapshot
from kuka_table_sim.demo_runtime import controller_state_hash

DEST=OUT/'final_evidence_audit'


def spans(mask,t,dt):
    ids=np.flatnonzero(mask)
    if not len(ids):return []
    groups=np.split(ids,np.flatnonzero(np.diff(ids)>1)+1)
    return [dict(start_s=float(t[g[0]]),end_exclusive_s=float(t[g[-1]]+dt),samples=len(g),duration_s=len(g)*dt) for g in groups]


def load(key):
    with np.load(OUT/'runs'/key/'physical_log.npz',allow_pickle=False) as z:a={k:z[k].copy() for k in z.files}
    with np.load(OUT/'derived'/str(key+'.npz'),allow_pickle=False) as z:d={k:z[k].copy() for k in z.files}
    assert np.array_equal(a['t'],d['t']) and np.array_equal(a['human_velocity'],d['velocity'])
    assert np.array_equal(a['human_force'],d['force'])
    norm=np.linalg.norm(a['human_force'],axis=1)
    unit=np.divide(a['human_force'],norm[:,None],out=np.zeros_like(a['human_force']),where=norm[:,None]>0)
    parallel=np.sum(unit*a['human_velocity'],axis=1)
    assert np.array_equal(parallel,d['parallel'])
    # Verify the diagnostic reference independently, including OFF.
    u=np.clip((norm-.1)/.9,0,1);activation=u**3*(10-15*u+6*u*u)
    gain=np.divide(activation*.04*np.tanh(.01*norm/.04),norm,out=np.zeros_like(norm),where=norm>0)
    assert np.max(abs(d['target']-gain[:,None]*a['human_force']))<1e-15
    return a,d


def mask_metrics(a,d,mask,direction):
    ids=np.flatnonzero(mask);dt=.00025
    if not len(ids):return dict(samples=0,duration_s=0.)
    assert ids[-1]+1<len(d['t'])
    delta=d['point'][ids+1]-d['point'][ids]
    tcp_delta=d['TCP'][ids+1]-d['TCP'][ids]
    return dict(samples=len(ids),duration_s=len(ids)*dt,clock_spans=spans(mask,d['t'],dt),
        instantaneous_force_direction_travel_mm=float(d['parallel'][ids].sum()*dt*1000),
        fixed_input_direction_point_displacement_mm=float((delta@direction).sum()*1000),
        point_displacement_world_mm=delta.sum(axis=0)*1000,
        target_RMS_error_mm_s=float(1000*np.sqrt(np.mean(np.sum((d['velocity'][ids]-d['target'][ids])**2,axis=1)))),
        positive_force_direction_fraction=float(np.mean(d['parallel'][ids]>0.)),
        TCP_displacement_world_mm=tcp_delta.sum(axis=0)*1000,
        reference_phase_sample_change_rad=float(d['reference_phase'][ids[-1]]-d['reference_phase'][ids[0]]),
        reference_phase_first_last_sample_s=[float(d['t'][ids[0]]),float(d['t'][ids[-1]])],
        actual_table_Fn_peak_N=float(a['task_force'][ids,2].max()),
        mode_counts=dict(zip(*np.unique(d['mode'][ids],return_counts=True))))


def common_track(plan):
    result={};flat=[]
    for pair in ['S4_oblique','S3_normal']:
        a0,d0=load(pair+'_OFF');a1,d1=load(pair+'_ON')
        cut=int(np.flatnonzero(d1['mode']!='Track')[0]);end=float(d1['t'][cut]);start=float(d1['t'][0])
        assert np.array_equal(d0['t'][:cut+1],d1['t'][:cut+1])
        assert np.all(d0['mode'][:cut]=='Track') and np.all(d1['mode'][:cut]=='Track')
        cfg=next(x['config'] for x in plan['runs'] if x['key']==pair+'_ON')
        direction=np.asarray(cfg['planar_direction_world']);direction=direction/np.linalg.norm(direction)
        own0=d0['active'];own1=d1['active'];intersection=own0[:cut]&own1[:cut]
        full=np.arange(len(d0['t']))<cut
        start_input=json.loads((OUT/'runs'/str(pair+'_ON')/'inputs.json').read_text())[0]['time_s']
        intervals={}
        for label,left in [('source_to_first_ON_exit',start),('input_onset_to_first_ON_exit',start_input)]:
            common=full&(d0['t']>=left-1e-9)
            mask0=common&own0
            # Arrays can have different final lengths; only their common prefix
            # is used. Explicitly preserve identical native clock indices.
            mask1=np.zeros(len(d1['t']),bool);mask1[:cut]=common[:cut]&own1[:cut]
            shared0=np.zeros(len(d0['t']),bool);shared0[:cut]=common[:cut]&intersection
            shared1=np.zeros(len(d1['t']),bool);shared1[:cut]=shared0[:cut]
            all1=np.zeros(len(d1['t']),bool);all1[:cut]=common[:cut]
            values={}
            for arm,a,d,masks in [('OFF',a0,d0,{'all_common_clock':common,'own_active':mask0,'both_active_intersection':shared0}),
                                  ('ON',a1,d1,{'all_common_clock':all1,'own_active':mask1,'both_active_intersection':shared1})]:
                values[arm]={name:mask_metrics(a,d,m,direction) for name,m in masks.items()}
                for name,m in values[arm].items():
                    flat.append(dict(pair=pair,interval=label,arm=arm,mask=name,start_s=left,end_exclusive_s=end,
                        duration_s=m['duration_s'],travel_mm=m.get('instantaneous_force_direction_travel_mm'),
                        fixed_displacement_mm=m.get('fixed_input_direction_point_displacement_mm'),
                        target_RMS_mm_s=m.get('target_RMS_error_mm_s'),Fn_peak_N=m.get('actual_table_Fn_peak_N')))
            assert values['ON']['both_active_intersection']['samples']==values['OFF']['both_active_intersection']['samples']
            tcp_gap=d1['TCP'][cut]-d0['TCP'][cut]
            intervals[label]=dict(start_s=left,end_exclusive_s=end,clock_duration_s=int(common.sum())*.00025,
                values=values,TCP_ON_minus_OFF_at_end_mm=tcp_gap*1000,
                TCP_ON_minus_OFF_end_norm_mm=float(np.linalg.norm(tcp_gap)*1000),
                reference_phase_ON_minus_OFF_last_Track_sample_rad=float(d1['reference_phase'][cut-1]-d0['reference_phase'][cut-1]))
        np.savez_compressed(DEST/(pair+'_common_masks.npz'),common_clock=d0['t'][:cut],
            OFF_active=own0[:cut],ON_active=own1[:cut],both_active=intersection,
            OFF_parallel=d0['parallel'][:cut],ON_parallel=d1['parallel'][:cut])
        result[pair]=dict(normal_label_scope='S3_normal denotes world-normal ANCHOR OFFSET; the full-3D realized spring force may rotate',
            intervals=intervals,first_ON_non_Track_time_s=end,
            active_definition='current actual force norm >0.1N; separate arm masks versus same-clock intersection',
            displacement_definition='sum of actual native material-point position increments projected onto fixed input-offset direction; for gapped masks increments are summed, not bridged',
            phase_definition='last minus first selected native reference-phase sample; not extrapolated past the final Track sample')
    write(DEST/'COMMON_TRACK.json',result)
    with (DEST/'COMMON_TRACK.csv').open('w',newline='') as f:
        writer=csv.DictWriter(f,fieldnames=list(flat[0]));writer.writeheader();writer.writerows(flat)
    return result


def chronology():
    key='S3_normal_ON';a,d=load(key);ticks=json.loads((OUT/'runs'/key/'ticks.json').read_text())
    cut=int(np.flatnonzero(d['mode']!='Track')[0]);over=a['task_force'][:,2]>15.;first=int(np.flatnonzero(over)[0]);peak=int(np.argmax(a['task_force'][:,2]))
    def sample(i):return dict(native_index=i,time_s=float(a['t'][i]),mode=str(d['mode'][i]),
        table_Fn_N=float(a['task_force'][i,2]),human_force_world_N=a['human_force'][i],
        human_force_norm_N=float(np.linalg.norm(a['human_force'][i])),actuator_torque_Nm=a['tau_a'][i],
        E_available_J=float(a['b_E'][i]),H_J=float(a['B_H'][i]))
    transitions=[sample(i) for i in range(len(a['t'])) if i==0 or d['mode'][i]!=d['mode'][i-1]]
    result=dict(last_accepted_Track_control_tick=sample(cut-4),last_actual_Track_native_row=sample(cut-1),
        actual_rejection_root=sample(cut),first_actual_Brake_row=sample(cut),
        sample_before_first15N_crossing=sample(first-1),first_sample_above15N=sample(first),actual_peak=sample(peak),
        actual_over15_spans=spans(over,a['t'],.00025),actual_over15_duration_s=float(over.sum()*.00025),
        actual_mode_transitions=transitions,final_actual_state=sample(len(a['t'])-1),
        Track_resumed_after_rejection=bool(np.any(d['mode'][cut:]=='Track')),
        crossing_scope='first sampled Fn>15N; no continuous-time crossing interpolation claimed',
        policy='A native task upper-force verdict advisory in truth/backup/actual dispatch; affine predictor force upper rows remain hard; prefix_verified does not certify Fn<=15N')
    assert first==peak and result['actual_peak']['mode']=='Brake'
    assert result['sample_before_first15N_crossing']['table_Fn_N']<=15.
    assert all(str(m)=='Brake' for m in np.unique(d['mode'][over]))
    write(DEST/'S3_FORCE_CHRONOLOGY.json',result);return result


def feasible_subset(A,b,tolerance,scales,ids):
    ids=np.asarray(ids,int)
    if not len(ids):return dict(feasible=True,status=0,delta=np.zeros(A.shape[1]))
    lp=linprog(np.zeros(A.shape[1]),A_ub=A[ids]/scales[ids,None],b_ub=b[ids]/scales[ids],
        bounds=[(None,None)]*A.shape[1],method='highs',options={'primal_feasibility_tolerance':1e-10,'dual_feasibility_tolerance':1e-10})
    if lp.status==2:return dict(feasible=False,status=2)
    assert lp.success,lp.message
    residual=A[ids]@lp.x-b[ids]
    assert np.all(residual<=tolerance[ids]),dict(max_violation=float(residual.max()))
    return dict(feasible=True,status=0,delta=lp.x,max_residual=float(residual.max()))


def rejected_proposal(plan):
    key='S3_normal_ON';p=OUT/'runs'/key;rows=json.loads((p/'ticks.json').read_text())
    rejected=next(x for x in json.loads((p/'attempts.json').read_text()) if x.get('reason')=='proposal_rejected_stored_fallback')
    root=rejected['time_s'];failed=rejected['detail'];stored=failed['qp']
    index=next(i for i,r in enumerate(rows) if abs(r['t_s']-root)<1e-10)
    sim,s,hand,cfg,limits,nominal,last,errors,parent=restore_actual(key,index-1)
    common=CommonBrakeRollout(sim,hand=hand,config=BrakeConfig(yield_duration_s=cfg.yield_s,limits=limits))
    truth=FastReplay(sim,hand=hand,sim_truth=True,limits=limits)
    request,ctrl=physical_nominal(sim,s,common);command=np.asarray(last['qp']['torque_Nm']);v=truth.replay(s,command)
    ctrl.filter_intervened=bool(abs(command-request).max()>1e-10);advance_private(sim,command,v,ctrl)
    with np.load(p/'physical_log.npz',allow_pickle=False) as z:
        for j,r in enumerate(sim.power_observer.rows[-4:]):
            for name in errors:assert np.array_equal(r[name],z[name][4*(index-1)+j])
        assert np.array_equal(sim.data.qpos,z['q'][4*index])
        assert np.array_equal(sim.data.qvel,z['qvel'][4*index])
    root_snapshot=state(sim);root_sha=snapshot_signature(root_snapshot)
    root_controller_sha=controller_state_hash(sim.controller)
    HybridSnapshot.capture(sim,root_snapshot.E_c,root_snapshot.previous,sim.power_observer.human.base).save(DEST/'S3_actual_root.npz',
        B_H=root_snapshot.B_H,E_min=root_snapshot.E_min,E_cap=root_snapshot.E_cap,H_cap=root_snapshot.H_cap,q_home=sim.q_home)
    request,ctrl=physical_nominal(sim,root_snapshot,common)
    nominal=apply_torque_limits(request,root_snapshot.previous,sim.arm.torque_limit,np.array(limits.slew_Nm_s),.001)
    predictor=Predictor(sim,hand=hand,limits=limits,normal_time_scale=1.05,config=cfg)
    root_theta=np.array(rows[index]['theta_qp_J']);raw_theta=np.array(rows[index]['raw_theta_J'])
    next_theta=advance_shaping(root_theta,raw_theta,np.array([cfg.gamma_E_J_s,cfg.gamma_H_J_s]),.001)
    assert np.array_equal(next_theta,stored['theta_qp_J'])
    native,first_qp,reason=realized_candidate(sim,root_snapshot,nominal,hand,root_theta,predictor,truth)
    assert reason is None and first_qp['status']=='solved_nominal' and native.accepted
    hypothetical_command=np.array(first_qp['torque_Nm'])
    ctrl.filter_intervened=bool(abs(hypothetical_command-request).max()>1e-10)
    advance_private(sim,hypothetical_command,native,ctrl)
    node=state(sim);assert snapshot_signature(node)==stored['objective']['snapshot_sha256']
    with np.load(p/'physical_log.npz',allow_pickle=False) as raw:
        actual_Brake_command=raw['tau_a'][4*index].copy()
        hypothetical_vs_actual_next_q=float(np.max(abs(sim.data.qpos-raw['q'][4*(index+1)])))
        hypothetical_vs_actual_next_v=float(np.max(abs(sim.data.qvel-raw['qvel'][4*(index+1)])))
    request,_=physical_nominal(sim,node,common)
    failed_nominal=apply_torque_limits(request,node.previous,sim.arm.torque_limit,np.array(limits.slew_Nm_s),.001)
    assert np.array_equal(failed_nominal,stored['objective']['nominal_Nm'])
    _,reproduced,reason=realized_candidate(sim,node,failed_nominal,hand,next_theta,predictor,truth)
    assert reason=='qp_hard_infeasible' and reproduced['status']==stored['status']=='hard_affine_infeasible'
    for name in ['field','H0','GH','vH0_plus','H','g','constant','nominal_Nm','snapshot_sha256']:
        assert canonical(reproduced['objective'][name])==canonical(stored['objective'][name]),name
    assert np.array_equal(reproduced['soft_intercepts'],stored['soft_intercepts'])
    assert canonical(reproduced['soft_model'])==canonical(stored['soft_model'])
    for name in ['box_delta_lower','box_delta_upper','hard_tolerances','soft_enabled']:
        if name in stored['diagnostics']:assert canonical(reproduced['diagnostics'][name])==canonical(stored['diagnostics'][name])
    linear=predictor.linearize(node,failed_nominal)
    problem=HardProblem(failed_nominal,node.previous,sim.arm.torque_limit,np.array(limits.slew_Nm_s),.001,
        linear['hard_A'],linear['hard_upper'],tuple(linear['hard_names']),linear['hard_tolerances'])
    A,b,names,groups,tol,scale=expanded_rows(problem)
    ids=list(np.flatnonzero(np.isfinite(b)));full=feasible_subset(A,b,tol,scale,ids);assert not full['feasible']
    # Numerical deletion audit, not a claim of a formal IIS.
    subset=ids.copy()
    for row_id in ids:
        trial=[i for i in subset if i!=row_id]
        if not feasible_subset(A,b,tol,scale,trial)['feasible']:subset=trial
    removals=[]
    for row_id in subset:
        kept=[i for i in subset if i!=row_id];w=feasible_subset(A,b,tol,scale,kept);assert w['feasible']
        removals.append(dict(removed_row=names[row_id],remaining_subset_feasible=True,witness_delta_Nm=w['delta']))
    # Independent nonnegative-combination certificate for the retained rows.
    As=A[subset]/scale[subset,None];bs=b[subset]/scale[subset]
    farkas=linprog(bs,A_eq=np.vstack((As.T,np.ones((1,len(subset))))),b_eq=np.r_[np.zeros(7),1.],
        bounds=[(0.,None)]*len(subset),method='highs',options={'primal_feasibility_tolerance':1e-10,'dual_feasibility_tolerance':1e-10})
    assert farkas.success and farkas.fun<0
    multipliers=farkas.x/scale[subset]
    assert abs(multipliers@A[subset]).max()<1e-10
    assert multipliers@(b[subset]+tol[subset])<0
    conflicts=[dict(index=int(i),name=names[i],group=groups[i],coefficients=A[i],upper=b[i],original_tolerance=tol[i],
        contradiction_multiplier=multipliers[j]) for j,i in enumerate(subset)]
    HybridSnapshot.capture(sim,node.E_c,node.previous,sim.power_observer.human.base).save(DEST/'S3_rejected_hypothetical_node.npz',
        B_H=node.B_H,E_min=node.E_min,E_cap=node.E_cap,H_cap=node.H_cap,q_home=sim.q_home)
    np.savez_compressed(DEST/'S3_original_hard_affine.npz',A=A,upper=b,tolerances=tol,scales=scale,names=np.array(names),
        subset=np.array(subset),multipliers=multipliers,nominal=failed_nominal,previous=node.previous)
    result=dict(actual_root_time_s=root,actual_root_snapshot_sha256=root_sha,
        actual_root_controller_state_sha256=root_controller_sha,
        actual_root_parent_snapshot=parent['path'],actual_root_parent_sha256=parent['sha256'],actual_replay_errors_exact_zero=errors,
        first_hypothetical_Track_command_Nm=hypothetical_command,first_hypothetical_Track_candidate_status=first_qp['status'],
        actual_first_Brake_command_Nm=actual_Brake_command,
        first_hypothetical_vs_actual_command_max_difference_Nm=float(np.max(abs(hypothetical_command-actual_Brake_command))),
        hypothetical_vs_actual_at_failed_clock_q_max_difference_rad=hypothetical_vs_actual_next_q,
        hypothetical_vs_actual_at_failed_clock_v_max_difference_rad_s=hypothetical_vs_actual_next_v,
        first_hypothetical_candidate_executed_in_actual_study=False,
        failed_hypothetical_time_s=float(sim.data.time),failed_snapshot_sha256=snapshot_signature(node),
        failed_controller_state_sha256=controller_state_hash(sim.controller),known_input_fingerprint=hand.fingerprint(),
        stored_failed_snapshot_sha256=stored['objective']['snapshot_sha256'],exact_failed_objective_and_nominal_match=True,
        root_theta_J=root_theta,failed_theta_J=next_theta,raw_theta_J=raw_theta,config=asdict(cfg),
        reproduced_status=reproduced['status'],reproduced_reason=reason,full_hard_affine_infeasible=True,
        retained_conflicting_rows=conflicts,subset_single_row_deletions=removals,
        Farkas_original_coefficient_residual_max=float(abs(multipliers@A[subset]).max()),
        Farkas_weighted_upper=float(multipliers@b[subset]),
        Farkas_weighted_upper_including_original_tolerances=float(multipliers@(b[subset]+tol[subset])),
        subset_scope='numerically deletion-irreducible conflicting row set; original rows unrelaxed; not labeled a formal IIS',
        simulation_source=plan['source_commit'],input_and_source_hashes_reference='PLAN.json',
        stored_attempts_sha256=sha(p/'attempts.json'),actual_raw_npz_sha256=sha(p/'physical_log.npz'))
    write(DEST/'S3_REJECTION_REPLAY.json',result)
    # Independent original-unit readback of saved matrices, multipliers and
    # row-removal witnesses; original controller tolerances are retained.
    with np.load(DEST/'S3_original_hard_affine.npz',allow_pickle=False) as q:
        kept=q['subset'];weights=q['multipliers'];assert np.all(weights>=0)
        assert np.max(abs(weights@q['A'][kept]))<1e-10
        assert weights@(q['upper'][kept]+q['tolerances'][kept])<0
        for removal in removals:
            removed=int(np.flatnonzero(q['names']==removal['removed_row'])[0]);others=kept[kept!=removed]
            delta=np.asarray(removal['witness_delta_Nm'])
            assert np.all(q['A'][others]@delta-q['upper'][others]<=q['tolerances'][others])
            assert q['A'][removed]@delta-q['upper'][removed]>q['tolerances'][removed]
    return result


def main():
    DEST.mkdir(exist_ok=True);plan=json.loads((OUT/'PLAN.json').read_text())
    assert plan['source_commit']=='ee50a5c0c86e44f20886e9a541b4cbd2cf964bf3'
    for name,expected in plan['sources'].items():assert sha(Path(__file__).resolve().parents[1]/name)==expected
    prior=json.loads((OUT/'MANIFEST.json').read_text())
    for name,record in prior['files'].items():
        if name.startswith(('runs/','derived/','executed_states/','frozen_source/','inputs/')):assert sha(OUT/name)==record['sha256']
    common_track(plan);actual=chronology();failure=rejected_proposal(plan)
    comparisons=json.loads((DEST/'COMMON_TRACK.json').read_text())
    # Read back the clock/mask files and each table's travel from actual rows.
    for pair,r in comparisons.items():
        off_a,off_d=load(pair+'_OFF');on_a,on_d=load(pair+'_ON')
        cfg=next(x['config'] for x in plan['runs'] if x['key']==pair+'_ON')
        direction=np.asarray(cfg['planar_direction_world']);direction/=np.linalg.norm(direction)
        with np.load(DEST/(pair+'_common_masks.npz'),allow_pickle=False) as masks:
            n=len(masks['common_clock'])
            assert np.array_equal(masks['common_clock'],off_a['t'][:n]) and np.array_equal(masks['common_clock'],on_a['t'][:n])
            assert np.array_equal(masks['OFF_active'],np.linalg.norm(off_a['human_force'][:n],axis=1)>.1)
            assert np.array_equal(masks['ON_active'],np.linalg.norm(on_a['human_force'][:n],axis=1)>.1)
            assert np.array_equal(masks['both_active'],masks['OFF_active']&masks['ON_active'])
            for w in r['intervals'].values():
                clock=masks['common_clock']>=w['start_s']-1e-9
                for arm,a,d in [('OFF',off_a,off_d),('ON',on_a,on_d)]:
                    for label,chosen in [('all_common_clock',clock),('own_active',clock&masks[arm+'_active']),('both_active_intersection',clock&masks['both_active'])]:
                        expected=w['values'][arm][label]
                        assert expected['samples']==int(chosen.sum())
                        assert expected['instantaneous_force_direction_travel_mm']==float(d['parallel'][:n][chosen].sum()*.00025*1000)
                        ids=np.flatnonzero(chosen)
                        assert expected['actual_table_Fn_peak_N']==float(a['task_force'][ids,2].max())
                        assert expected['target_RMS_error_mm_s']==float(1000*np.sqrt(np.mean(np.sum((a['human_velocity'][ids]-d['target'][ids])**2,axis=1))))
                        step=d['point'][ids+1]-d['point'][ids]
                        assert expected['fixed_input_direction_point_displacement_mm']==float((step@direction).sum()*1000)
                        assert np.array_equal(expected['TCP_displacement_world_mm'],(d['TCP'][ids+1]-d['TCP'][ids]).sum(axis=0)*1000)
                        assert expected['reference_phase_sample_change_rad']==float(d['reference_phase'][ids[-1]]-d['reference_phase'][ids[0]])
    with (DEST/'COMMON_TRACK.csv').open() as f:
        for row in csv.DictReader(f):
            m=comparisons[row['pair']]['intervals'][row['interval']]['values'][row['arm']][row['mask']]
            for column,key in [('duration_s','duration_s'),('travel_mm','instantaneous_force_direction_travel_mm'),
                               ('fixed_displacement_mm','fixed_input_direction_point_displacement_mm'),
                               ('target_RMS_mm_s','target_RMS_error_mm_s'),('Fn_peak_N','actual_table_Fn_peak_N')]:
                assert float(row[column])==m[key]
    plot_source=(Path(__file__).parent/'audit_c_behavior_pairs.py').read_text()
    assert "fn_axis.axhline(15" in plot_source and "d['a']['task_force'][:,2]" in plot_source
    write(DEST/'READBACK.json',dict(status='PASS',no_new_behavior_runs=True,source_simulation_hash=plan['source_commit'],
        paired_native_clocks_and_Track_modes_exact=True,separate_and_intersection_active_masks=True,
        common_intervals={k:v['first_ON_non_Track_time_s'] for k,v in comparisons.items()},
        original_hypothetical_hard_affine_failure_reproduced=True,
        actual_first15N_crossing_s=actual['first_sample_above15N']['time_s'],actual_peak_time_s=actual['actual_peak']['time_s'],
        plots_show_actual_table_Fn_and15N_reference=True,
        files={p.name:sha(p) for p in DEST.iterdir() if p.is_file() and p.name!='READBACK.json'}))
    print('COMMON TRACK',json.dumps({k:v['first_ON_non_Track_time_s'] for k,v in comparisons.items()}))
    print('CONFLICT',[(x['name'],x['upper']) for x in failure['retained_conflicting_rows']])
    print('ACTUAL CROSSING/PEAK',actual['first_sample_above15N']['time_s'],actual['actual_peak']['table_Fn_N'])


if __name__=='__main__':main()
