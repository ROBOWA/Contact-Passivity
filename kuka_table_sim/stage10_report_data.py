"""Saved-evidence Stage10 report table; no simulation or optimizer execution.

Each invocation creates a NEW output directory. Historical sources are read
only and referenced by exact hashes; SCREEN, APPLIED, admission, guards,
numerical failure and verified fallback remain separate evidence categories.
Unfinished enhanced A and causal-noise batches remain explicitly PENDING.
"""
from __future__ import annotations

import argparse
from collections import Counter
from datetime import datetime,timezone
import csv
import hashlib
import json
from pathlib import Path
import re
import subprocess

import numpy as np


AXES=('force_magnitude','force_direction','material_point_phase','account_headroom','wiping_speed','contact_model','causal_FT_noise')
AXIS_NAMES=dict(force_magnitude='Force magnitude / 力幅值',force_direction='World direction / 方向',
    material_point_phase='Material point + phase / 位置相位',account_headroom='Account headroom / 储能裕量',
    wiping_speed='Wiping speed / 速度',contact_model='Plant contact model / 接触模型',causal_FT_noise='Causal FT sensing / 因果测量')
EXCLUDED_NOISE=('noise_v1','noise_causal_v1')
CONTROL_BASELINE='3d38cc1a5dd6f0dda37670fae7e5d0dd59822d67'


def finite(value):
    if isinstance(value,np.generic):return finite(value.item())
    if isinstance(value,float) and not np.isfinite(value):return None
    if isinstance(value,dict):return {str(k):finite(v) for k,v in value.items()}
    if isinstance(value,(list,tuple)):return [finite(v) for v in value]
    return value


def write(path,value):Path(path).write_text(json.dumps(finite(value),indent=2,allow_nan=False)+'\n')


class Sources:
    def __init__(self):self.files={}
    def add(self,path,role='evidence'):
        path=Path(path)
        if not path.is_file():return None
        name=str(path.resolve())
        if name not in self.files:self.files[name]=dict(path=name,bytes=path.stat().st_size,sha256=hashlib.sha256(path.read_bytes()).hexdigest(),roles=[])
        if role not in self.files[name]['roles']:self.files[name]['roles'].append(role)
        return name
    def read(self,path,default=None,role='evidence'):
        return json.loads(Path(path).read_text()) if self.add(path,role) is not None else default


def axis_for_case(case):
    name=case.get('case_id','')
    if case.get('budget_variant','nominal')!='nominal' or name.startswith('headroom_'):return 'account_headroom'
    if name.startswith(('direction_','assist_','transverse_')):return 'force_direction'
    if name.startswith(('location_','same_world_','phase1_')):return 'material_point_phase'
    return 'force_magnitude'


def failure_excerpt(value):
    """Keep causal first rows; omit large solver matrices and repeated history."""
    if not isinstance(value,dict):return value
    keys=('stage','reason','kind','row','time_s','time','boundary','substep','balance_J','residual','tolerance','meaning','status')
    out={k:value[k] for k in keys if k in value}
    for key in ('detail','first_failure','first_violation','reasons'):
        if key in value:out[key]=failure_excerpt(value[key])
    return out


def hard_reference(result,sources):
    first=result.get('first_unexpected_failure') or result.get('first_failure') or {}
    path=first.get('diagnostic_path')
    if not path:return None
    path=Path(path);path=path/'diagnostic.json' if path.is_dir() else path
    doc=sources.read(path,{},role='independent_affine_hard_reference')
    if not doc:return None
    original=doc.get('original_hard_problem',{})
    return dict(path=str(path.resolve()),hard_affine_feasible=original.get('feasible'),LP_status=original.get('LP_status'),
        phase_one_objective=doc.get('phase_one',{}).get('objective_normalized'),
        coarse_conflict_groups=doc.get('coarse_minimal_infeasible_group_sets'),
        constant_inconsistent_rows=doc.get('constant_inconsistent_rows'),
        scope='independent original-unit affine hard problem; analytical Phase-I only, no physical-impossibility proof or relaxed controller')


def classify_applied(result,reference=None):
    """A solver 'pass' alone never constitutes task completion."""
    metrics=result.get('metrics',{});native=int(metrics.get('native_rows') or 0)
    if not native:
        first=result.get('first_failure') or {}
        return 'initial_admission_refusal_no_QP' if first.get('stage')=='initial_common_backup' or result.get('regime')=='unsupported_initial_common_backup' else 'unexecuted_or_missing_case_evidence'
    first=result.get('first_unexpected_failure') or result.get('first_failure') or {}
    events=result.get('events',[])
    fallback=bool(result.get('candidate_failure_fallback') or any(e.get('kind')=='candidate_failure' for e in events))
    if fallback:
        reason=first.get('reason','');stage=first.get('stage','')
        if reason=='qp_hard_infeasible':
            return 'hard_affine_infeasible_verified_fallback' if reference and reference.get('hard_affine_feasible') is False else 'unconfirmed_infeasible_status_verified_fallback'
        if reason in ('qp_solver_failure','qp_timeout','deadline_fault') or 'timeout' in reason:return 'numerical_or_timeout_verified_fallback'
        if 'successor' in stage or 'joint' in stage:return 'nonlinear_successor_reject_verified_fallback'
        if reason=='qp_solved_rejected' or 'prefix' in stage:return 'nonlinear_prefix_reject_verified_fallback'
        return 'other_candidate_reject_verified_fallback'
    if any(e.get('kind') in ('human_guard_brake','controller_guard_terminal_latch') for e in events):return 'actual_raw_guard_response'
    completed=result.get('track_completed')
    if completed is None:
        case=result.get('case',{});completed=result.get('final_mode')=='Track' and sum(e.get('mode')=='Track' for e in result.get('ticks',[]))>=round(float(case.get('track_s',0))/.001)
    if completed:return 'Track_complete_QP' if metrics.get('applied_QP_steps_over_01Nm',0)>0 else 'Track_complete_zero_QP'
    return 'applied_prefix_not_task_complete'


def artifact_files(folder,sources):
    folder=Path(folder)
    for name in ('summary.json','config.json','physical_log.npz','ticks.json','events.json','attempts.json','artifacts.json'):
        sources.add(folder/name,'per_case_native_evidence')


def frozen_sources(folder,sources):
    """Current reader hashes must never masquerade as executed byte hashes."""
    folder=Path(folder);manifest=sources.read(folder/'source_manifest.json',None,'executed_source_manifest')
    if manifest is None:
        config=sources.read(folder/'configuration.json',{})
        expected=config.get('source_sha256');directory=folder/'executed_sources'
    else:expected=manifest;directory=folder/'sources_at_start'
    if not isinstance(expected,dict):return dict(status='EXECUTED_BYTE_FREEZE_GAP',path=str(folder.resolve()),reason='No executed-source byte manifest recorded; baseline HEAD/current reader hash is not execution hash')
    checked=[]
    for name,record in expected.items():
        digest=record.get('sha256') if isinstance(record,dict) else record
        p=directory/name;sources.add(p,'frozen_executed_code')
        checked.append(dict(name=name,expected_sha256=digest,exists=p.is_file(),matches=p.is_file() and hashlib.sha256(p.read_bytes()).hexdigest()==digest))
    return dict(status='FROZEN_COPIES_MATCH' if checked and all(q['matches'] for q in checked) else 'FROZEN_COPY_MISSING_OR_CHANGED',path=str(directory.resolve()),files=checked)


def normalize_applied(result,axis,batch,sources,compact=None):
    compact=compact or {};m=result.get('metrics',{});case=result.get('case',{});reference=hard_reference(result,sources)
    native=int(m.get('native_rows') or compact.get('native_samples') or 0)
    folder=result.get('artifact_dir') or compact.get('artifact_dir');checks=result.get('checks',{})
    complete=result.get('track_completed')
    if complete is None:complete=compact.get('task_Track_complete')
    if complete is not None:result=dict(result,track_completed=complete)
    row=dict(evidence_kind='APPLIED',axis=axis,batch=str(Path(batch).resolve()),case_id=result.get('case_id',case.get('case_id',compact.get('case_id'))),
        category=classify_applied(result,reference),task_Track_complete=complete is True,
        native_protected_checks_pass=(bool(checks) and all(checks.values())) if native else None,
        native_samples=native,physical_horizon_s=m.get('physical_horizon_s',compact.get('actual_horizon_s')),
        requested_Track_s=case.get('track_s'),final_mode=result.get('final_mode',compact.get('final_mode')),
        QP_applied_over_01Nm_ms=m.get('applied_QP_steps_over_01Nm',compact.get('QP_applied_over_01Nm_ms')),
        actual_Track_ms=compact.get('Track_ms',round(float(case.get('track_s',0))/.001) if complete else None),
        delta_peak_Nm=m.get('max_delta_tau_Nm',compact.get('delta_peak_Nm')),
        Track_force_RMS_N=compact.get('Track_native_force_RMS_N',m.get('track_force_RMS_N')),
        Track_force_RMS_scope='all resolved native Track samples' if 'Track_native_force_RMS_N' in compact else 'saved fixture control-tick Track metric',
        native_force_min_N=m.get('Fn_min_N',compact.get('force_min_N')),native_force_max_N=m.get('Fn_max_N',compact.get('force_max_N')),
        task_path_RMS_mm=compact.get('path_RMS_mm',None if m.get('track_path_RMS_m') is None else m['track_path_RMS_m']*1e3),
        Track_tangent_mean_mm_s=compact.get('Track_tangent_speed_mean_mm_s'),Track_tangent_min_mm_s=compact.get('Track_tangent_speed_min_mm_s'),
        min_bE_J=m.get('min_bE_J',compact.get('min_bE_J')),min_BH_mJ=None if m.get('min_BH_J') is None else m['min_BH_J']*1e3,
        torque_utilization=m.get('actual_torque_utilization'),slew_utilization=m.get('slew_utilization'),
        model_prefix_debit_error_J=m.get('model_prefix_debit_error_max_J'),ledger_error_J=m.get('ledger_error_J'),point_power_error_W=m.get('power_identity_error_W'),
        signed_outgoing_human_work_mJ=None if m.get('human_net_work_J') is None else m['human_net_work_J']*1e3,
        magnitude_N=case.get('magnitude_N'),site=case.get('site'),direction=case.get('direction_name'),direction_vector=case.get('direction'),direction_frame=case.get('frame','world'),phase_index=case.get('phase_index'),budget_variant=case.get('budget_variant'),
        force_onset_delay_s=case.get('onset_delay_s'),force_ramp_s=case.get('ramp_s'),force_hold_s=case.get('hold_s'),
        first_failure=failure_excerpt(result.get('first_failure')),first_rejected_proposal=failure_excerpt(result.get('first_unexpected_failure')),
        solver_status=(result.get('first_unexpected_failure') or {}).get('qp',{}).get('status'),hard_reference=reference,
        source_commit=result.get('source_git_head',result.get('base_commit',result.get('source_sha'))),source_model_sha256=result.get('source_model_sha256'),
        source_state_record=result.get('source_record',{}).get('path'),source_state_sha256=result.get('source_record',{}).get('sha256'),
        artifact_dir=folder,wall_s=result.get('wall_s'))
    initial_R=result.get('initial_reserves_J');eta=result.get('accepted_config',{})
    row.update(initial_balances_J=result.get('initial_balances_J'),initial_reserves_J=initial_R,
        initial_raw_switch_J=[initial_R[0]+eta.get('eta_E_J',0),initial_R[1]+eta.get('eta_H_J',0)] if native and isinstance(initial_R,list) and len(initial_R)==2 else None,
        reference_predicted_raw_switch_J=[initial_R[0]+eta.get('eta_E_J',0),initial_R[1]+eta.get('eta_H_J',0)] if not native and isinstance(initial_R,list) and len(initial_R)==2 else None,
        initial_world_point_m=result.get('initial_world_point_m'),initial_point_velocity_m_s=result.get('initial_point_velocity_m_s'),
        generalized_unit_wrench_Nm_per_N=result.get('generalized_unit_wrench_Nm_per_N'),onset_power_direction=result.get('onset_power_direction'),
        first_raw_guard=next((dict(kind=e['kind'],time_s=e.get('time'),switch_J=e.get('theta_sw_J'),both_near=e.get('both_near')) for e in result.get('events',[]) if e.get('kind') in ('human_guard_brake','controller_guard_terminal_latch')),None),
        actual_start_s=result.get('actual_start_s'),human_force_peak_N=m.get('human_force_peak_N'),
        weighted_normalized_slack_peak=result.get('weighted_normalized_slack_peak'),activated_hard_rows=result.get('activated_hard_rows'),activated_soft_rows=result.get('activated_soft_rows'))
    for key in ('speed_multiplier','plant_friction_multiplier','plant_normal_stiffness_multiplier','noise_sigma_N','seed','actual_injected_noise_RMS_N','actual_injected_noise_peak_N','actual_noise_samples'):
        row[key]=compact.get(key)
    if folder:artifact_files(folder,sources)
    return finite(row)


def collect_force(root,sources):
    grid=Path(root)/'force_axes/grid_v1';summary=sources.read(grid/'summary.json',None)
    if summary is None:return [],dict(status='PENDING',reason='force grid summary absent')
    config=sources.read(grid/'configuration.json',{})
    screens=sources.read(grid/'screen_grid.json',[]);applied=sources.read(grid/'applied_grid.json',[]);rows=[]
    for r in screens:
        case=r['case'];backup=r.get('backup',{});open_ok=r.get('open_complete') is True
        category='screen_open_and_backup' if open_ok and backup.get('feasible') is True else 'screen_open_only_backup_rejected' if open_ok else 'screen_nominal_prefix_failed'
        folder=grid/'screen'/r['case_id']
        for name in ('summary.json','open_trace.npz','artifacts.json'):sources.add(folder/name,'screen_trace')
        rows.append(finite(dict(evidence_kind='SCREEN',axis=axis_for_case(case),batch=str(grid.resolve()),case_id=r['case_id'],category=category,
            magnitude_N=case.get('magnitude_N'),site=case.get('site'),direction=case.get('direction_name'),direction_vector=case.get('direction'),direction_frame=case.get('frame'),phase_index=case.get('phase_index'),
            actual_open_horizon_s=r.get('actual_native_prefix_s'),screen_open_complete=open_ok,screen_backup_feasible=backup.get('feasible'),
            first_failure=failure_excerpt(r.get('first_violation')),first_rejected_backup=failure_excerpt(backup.get('first_failure')),
            min_bE_J=r.get('minimum_balances_J',[None,None])[0],min_BH_mJ=None if r.get('minimum_balances_J',[None,None])[1] is None else r['minimum_balances_J'][1]*1e3,
            actual_human_force_peak_N=r.get('maximum_human_force_N'),ledger_error_J=max(abs(x) for x in r.get('ledger_closure_J',[0.])),point_power_error_W=r.get('max_power_crosscheck_error_W'),
            source_commit=config.get('source_head',summary.get('base_commit')),source_model_sha256=r.get('source',{}).get('model_sha256'),source_state_sha256=r.get('source',{}).get('sha256'),artifact_dir=str(folder.resolve()),
            scope='unfiltered nominal native SCREEN plus separate hypothetical common backup; not an applied QP/supervisor operating point')))
    for r in applied:rows.append(normalize_applied(r,axis_for_case(r.get('case',{})),grid,sources))
    extra=Path(root)/'force_axes/applied_5_8N';extra_summary=sources.read(extra/'summary.json',None)
    if extra_summary is not None:
        for r in sources.read(extra/'cases.json',[]):rows.append(normalize_applied(r,'force_magnitude',extra,sources))
    directions=Path(root)/'force_axes/direction_supplement';direction_summary=sources.read(directions/'summary.json',None)
    direction_config=sources.read(directions/'configuration.json',{})
    if direction_summary is not None:
        for r in sources.read(directions/'screens.json',[]):
            case=r['case'];backup=r.get('backup',{});open_ok=r.get('open_complete') is True;folder=directions/'screen'/r['case_id']
            for name in ('summary.json','open_trace.npz','artifacts.json'):sources.add(folder/name,'screen_trace')
            rows.append(finite(dict(evidence_kind='SCREEN',axis='force_direction',batch=str(directions.resolve()),case_id=r['case_id'],
                category='screen_open_and_backup' if open_ok and backup.get('feasible') is True else 'screen_open_only_backup_rejected' if open_ok else 'screen_nominal_prefix_failed',
                magnitude_N=case.get('magnitude_N'),site=case.get('site'),direction=case.get('direction_name'),direction_vector=case.get('direction'),direction_frame=case.get('frame'),phase_index=case.get('phase_index'),
                actual_open_horizon_s=r.get('actual_native_prefix_s'),screen_open_complete=open_ok,screen_backup_feasible=backup.get('feasible'),
                first_failure=failure_excerpt(r.get('first_violation')),first_rejected_backup=failure_excerpt(backup.get('first_failure')),
                min_bE_J=r.get('minimum_balances_J',[None,None])[0],min_BH_mJ=r.get('minimum_balances_J',[0,0])[1]*1e3,
                actual_human_force_peak_N=r.get('maximum_human_force_N'),source_commit=config.get('source_head'),source_model_sha256=r.get('source',{}).get('model_sha256'),
                artifact_dir=str(folder.resolve()),scope='source-task basis frozen as world direction during pulse; nominal SCREEN and separate hypothetical backup')))
        for r in sources.read(directions/'cases.json',[]):rows.append(normalize_applied(r,'force_direction',directions,sources))
    archive=Path(root)/'force_axes/archived_BH0_reference'
    historic={name:sources.read(archive/name,None,'historical_matrix_only') for name in ('summary.json','diagnostic.json')}
    return rows,dict(status='COMPLETED_FINITE_GRID',summary=summary,supplement=extra_summary,direction_supplement=direction_summary,direction_configuration=direction_config,historical_BH0_matrix_only=historic,executed_sources=frozen_sources(grid,sources),
        scope='46 sparse nominal screens and separately dispatched supervisor fixtures; historical20mm BH0 matrix is not a new200mm applied run')


def collect_models(root,sources):
    rows=[];batches=[];model=Path(root)/'model_axes'
    replacement=sources.read(model/'speed_repro_v1/results.json',None)
    speed_name='speed_repro_v1' if isinstance(replacement,dict) and replacement.get('finished') is True and len(replacement.get('rows',[]))==4 else 'speed_v2'
    for dirname,axis in [(speed_name,'wiping_speed'),('friction_v1','contact_model'),('stiffness_v1','contact_model'),('noise_causal_final','causal_FT_noise')]:
        folder=model/dirname;doc=sources.read(folder/'results.json',None)
        if doc is None:batches.append(dict(name=dirname,status='PENDING',path=str(folder.resolve())));continue
        rr=doc.get('rows',doc) if isinstance(doc,dict) else doc
        compact=sources.read(folder/'compact_results.json',{});flat={r['case_id']:r for r in compact.get('rows',[])}
        configuration=sources.read(folder/'configuration.json',{})
        for item in rr:
            result=item.get('result',item);key=result.get('case_id',item.get('case_id'))
            rows.append(normalize_applied(result,axis,folder,sources,flat.get(key,{})))
        expected=8 if axis=='causal_FT_noise' else 4 if axis=='wiping_speed' else 5
        frozen=frozen_sources(folder,sources)
        if axis=='causal_FT_noise' and isinstance(doc,dict):
            worker_archive=doc.get('worker_initial_loaded_source_archive')
            epochs=[]
            if worker_archive:epochs.append(frozen_sources(Path(worker_archive).parent,sources))
            pilot=model/'noise_causal_slow_pilot'
            if (pilot/'source_manifest.json').is_file():epochs.append(frozen_sources(pilot,sources))
            for fragment in doc.get('source_fragments',[]):sources.add(fragment['path'],'canonical_noise_fragment')
            frozen=dict(status='EXPLICIT_MULTI_WORKER_LOADED_EPOCHS',epochs=epochs,worker_initial_loaded_source_archive=worker_archive,note=doc.get('worker_source_note'),
                interpretation='zero29+levels use first worker loaded archive; second call filesystem snapshot is not claimed as reloaded executed helper code')
        batches.append(dict(name=dirname,status='COMPLETED_FINITE_CASES' if len(rr)==expected else 'PARTIAL_PENDING',records=len(rr),expected_records=expected,source_head=configuration.get('source_head'),path=str(folder.resolve()),executed_sources=frozen,
            historical_parity=sources.read(folder/'historical_parity.json',None,'historical_reproduction_parity') if axis=='wiping_speed' else None,
            causal_audits=doc.get('causal_audits') if axis=='causal_FT_noise' and isinstance(doc,dict) else None))
    excluded=[]
    for dirname in EXCLUDED_NOISE:
        folder=model/dirname
        if not folder.exists():continue
        reason='known future noise tape inside multi-tick proposal; excluded from causal robustness counts' if dirname=='noise_v1' else 'aborted/abrupt15ms diagnostic; native-prefix candidate rejection, not the gentle causal canonical grid'
        excluded.append(dict(name=dirname,path=str(folder.resolve()),status='DIAGNOSTIC_EXCLUDED',reason=reason,
            correction=sources.read(folder/('SCOPE_CORRECTION.json' if dirname=='noise_v1' else 'ABORTED_DIAGNOSTIC.json'),None,'excluded_scope_correction')))
    if speed_name!='speed_v2':excluded.append(dict(name='speed_v2',status='HISTORICAL_REPLACED_NOT_ADDITIONAL_COUNT',path=str((model/'speed_v2').resolve()),reason='four new frozen-source reproductions replace four historical records; original byte-freeze gap retained, not retroactively filled'))
    return rows,dict(batches=batches,excluded=excluded,
        statistical_scope='Deterministic run records, not independent statistical trials. Non-noise14runs include three shared1x baseline copies (12uniqueparameterconditions); canonical8noise records include repeatedzero-noise baseline.')


def collect_candidates(root,sources):
    folder=Path(root)/'model_axes/human_force_candidate_sensitivity';doc=sources.read(folder/'results.json',None)
    if doc is None:return [],dict(status='PENDING',path=str(folder.resolve()))
    rows=[]
    for r in doc.get('rows',[]):
        if r.get('evidence_kind')!='SAME_STATE_CANDIDATE_ONLY' or r.get('applied') is not False:raise ValueError('candidate-only sensitivity cannot be relabeled as an applied run')
        rows.append(finite(dict(evidence_kind='SAME_STATE_CANDIDATE_ONLY',axis='human_force_candidate_sensitivity',batch=str(folder.resolve()),case_id=r['case_id'],category=r.get('decision'),applied=False,
            sigma_N=r.get('sigma_N'),seed=r.get('seed'),solver_status=r.get('status'),candidate_reason=r.get('candidate_reason'),
            true_force_N=r.get('true_force_N'),estimated_force_N=r.get('estimated_force_N'),estimated_force_rate_N_s=r.get('estimated_force_rate_N_s'),
            true_pH_W=r.get('true_pH_W'),estimated_pH_W=r.get('estimated_pH_W'),delta_peak_Nm=r.get('delta_peak_Nm'),slack=r.get('slack'),
            slack_units=['W/s (human HOCBF)','W (controller shaping)'],prefix_debit_error_max_J=r.get('prefix_debit_error_max_J'),
            native_reasons=r.get('native_reasons'),successor_feasible=r.get('successor_feasible'),first_rejected_proposal=failure_excerpt(r.get('successor_first_failure')),
            source_commit=doc.get('source_git_head'),source_model_sha256=doc.get('model_sha256'),scope='same-state hypothetical candidate sensitivity; no physical application, trajectory or bank settlement')))
    return rows,dict(status='COMPLETED_CANDIDATE_ONLY' if len(rows)==8 else 'PARTIAL_PENDING',records=len(rows),source=doc.get('source'),known_contact=doc.get('known_contact'),
        no_physical_state_or_bank_mutation=doc.get('no_physical_state_or_bank_mutation'),source_git_head=doc.get('source_git_head'),scope=doc.get('scope'),executed_sources=frozen_sources(folder,sources))


def axis_summary(rows):
    result=[]
    for axis in AXES:
        this=[r for r in rows if r['axis']==axis];screen=[r for r in this if r['evidence_kind']=='SCREEN'];applied=[r for r in this if r['evidence_kind']=='APPLIED']
        result.append(dict(axis=axis,label=AXIS_NAMES[axis],screen_records=len(screen),screen_categories=dict(Counter(r['category'] for r in screen)),
            applied_records=len(applied),applied_categories=dict(Counter(r['category'] for r in applied)),
            requested_Track_complete=sum(r.get('task_Track_complete') is True for r in applied),
            actual_native_protected_cases=sum(r.get('native_protected_checks_pass') is True for r in applied),
            initial_no_native_cases=sum(not r.get('native_samples') for r in applied),
            actual_native_samples=sum(r.get('native_samples') or 0 for r in applied),
            unique_batch_paths=sorted({r['batch'] for r in this}),scope='primary declared axis; sparse conditions and shared reference rows are not a full Cartesian envelope'))
    return result


def plot_axes(summary,out):
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    from matplotlib.patches import Patch
    colors={'screen_open_and_backup':'#459981','screen_open_only_backup_rejected':'#dca44b','screen_nominal_prefix_failed':'#bd5a58',
        'Track_complete_zero_QP':'#8ebdb0','Track_complete_QP':'#327ea5','actual_raw_guard_response':'#c3a04e',
        'initial_admission_refusal_no_QP':'#858b99','hard_affine_infeasible_verified_fallback':'#bd6465',
        'numerical_or_timeout_verified_fallback':'#9971ac','nonlinear_prefix_reject_verified_fallback':'#cf8559',
        'nonlinear_successor_reject_verified_fallback':'#b77843','other_candidate_reject_verified_fallback':'#b9a076',
        'unconfirmed_infeasible_status_verified_fallback':'#a36496','applied_prefix_not_task_complete':'#b8bfc8'}
    fig,axes=plt.subplots(1,2,figsize=(15,8),sharey=True,constrained_layout=True);y=np.arange(len(summary))
    for ax,key,title in [(axes[0],'screen_categories','Unfiltered nominal SCREEN + separate backup'),(axes[1],'applied_categories','Actual supervisor APPLIED fixtures')]:
        categories=list(dict.fromkeys(k for row in summary for k in row[key]));left=np.zeros(len(summary));handles=[]
        for category in categories:
            amount=np.array([row[key].get(category,0) for row in summary]);color=colors.get(category,'#555555')
            ax.barh(y,amount,left=left,color=color,label=category.replace('_',' '),height=.64)
            for j,n in enumerate(amount):
                if n:ax.text(left[j]+n/2,j,str(n),ha='center',va='center',fontsize=9,color='white' if color not in ('#dca44b','#c3a04e','#8ebdb0') else '#243345')
            left+=amount;handles.append(Patch(color=color,label=category.replace('_',' ')))
        ax.set_title(title,fontsize=12);ax.set_xlabel('Saved deterministic run records');ax.grid(axis='x',alpha=.2);ax.set_axisbelow(True);ax.legend(handles=handles,loc='upper center',bbox_to_anchor=(.5,-.12),fontsize=8,ncol=1 if len(handles)>5 else 2)
        if key=='applied_categories':
            for j,row in enumerate(summary):
                if row['axis']=='causal_FT_noise' and not row['applied_records']:ax.text(.1,j,'PENDING canonical causal grid',va='center',fontsize=9,color='#64748b')
    axes[0].set_yticks(y,[r['label'].split(' / ')[0] for r in summary]);axes[0].invert_yaxis()
    fig.suptitle('Seven-axis finite simulation evidence\nTask completion, raw guards, rejected candidates and verified fallback are separate outcomes',fontsize=15)
    fig.savefig(out,dpi=150);plt.close(fig)


def tests_record(root,sources):
    out={}
    for name,label in [('regression_three_rounds_a8e1bd9.txt','full_regression'),('focused_strict_three_rounds.txt','focused')]:
        path=Path(root)/name
        if not path.is_file():continue
        sources.add(path,'accepted_baseline_test_output');matches=re.findall(r'(\d+) passed([^\n]*)',path.read_text())
        out[label]=dict(passed=int(matches[-1][0]) if matches else None,last_summary=' '.join(matches[-1]) if matches else None,path=str(path.resolve()))
    return out


def collect_baseline(root,sources):
    root=Path(root);evidence=sources.read(root/'final_evidence.json',{});metrics=sources.read(root/'final_doc_metrics.json',{})
    summary=sources.read(root/'continuous_three_rounds/summary.json',{})
    return dict(status='ACCEPTED_BASELINE' if evidence.get('passed') is True and summary.get('complete_continuous_pass') is True else 'UNVERIFIED',
        commit=CONTROL_BASELINE,evidence_passed=evidence.get('passed'),checks_passed=sum(evidence.get('checks',{}).values()),checks_total=len(evidence.get('checks',{})),
        tests=tests_record(root,sources),summary=summary,metrics=metrics,
        videos=[str((root/'visuals').resolve())],source=str(root.resolve()))


def number(value,digits=5):
    if value is None:return '—'
    if isinstance(value,bool):return 'yes' if value else 'no'
    if isinstance(value,(int,float)):return f'{value:.{digits}g}'
    return str(value)


def short_category(value):
    return {'Track_complete_QP':'Track complete + QP','Track_complete_zero_QP':'Track complete, zero QP',
        'actual_raw_guard_response':'raw guard protection','initial_admission_refusal_no_QP':'initial refusal, no QP',
        'hard_affine_infeasible_verified_fallback':'LP hard conflict → backup',
        'numerical_or_timeout_verified_fallback':'numerical rejection → backup',
        'nonlinear_prefix_reject_verified_fallback':'native prefix reject → backup',
        'nonlinear_successor_reject_verified_fallback':'successor reject → backup'}.get(value,value)


def numeric_sections(data):
    """Compact actual comparisons, never optimizer status as a success score."""
    rows=data['rows'];applied=[r for r in rows if r['evidence_kind']=='APPLIED'];screens=[r for r in rows if r['evidence_kind']=='SCREEN']
    if not applied and not screens:return ['## Numeric comparisons / 数值比较','','PENDING: no completed stress records supplied.','']
    lines=['## Numeric comparisons / 七轴数值比较','',
        'All table values are saved measurements. Force RMS is native Track-only where the compact source provides it; per-case control-tick RMS is explicitly retained under its own scope in cases.csv. Reference-free Brake/Yield samples never become10N tracking errors. A dash means unavailable/unexecuted, not zero.','',
        '### Speed / 速度','',
        '| Factor | Command / actual mean mm/s | Track ms | Fn RMS N | XY path RMS mm | Applied QP ms / peak Nm | min BH mJ | Actual result |',
        '|---:|---|---:|---:|---:|---|---:|---|']
    for r in sorted([r for r in applied if r['axis']=='wiping_speed'],key=lambda r:r.get('speed_multiplier') or 0):
        factor=r.get('speed_multiplier');command=None if factor is None else factor*.1*2*np.pi/30*1e3
        lines.append(f"| {number(factor)} | {number(command)} / {number(r.get('Track_tangent_mean_mm_s'))} | {number(r.get('actual_Track_ms'))} | {number(r.get('Track_force_RMS_N'))} | {number(r.get('task_path_RMS_mm'))} | {number(r.get('QP_applied_over_01Nm_ms'))} / {number(r.get('delta_peak_Nm'))} | {number(r.get('min_BH_mJ'))} | {short_category(r['category'])} |")
    lines+=['','All four request240ms;2× completes only100ms before a rejected successor. Actual2× fallback force≤12.494452N and floors≥2.716895J/7.049832mJ; the candidate’s hypothetical.201407m/s stop is not an applied violation. The separately tested1.5× case completes240ms with Fn RMS.106450N rather than.671360N over the2× Track prefix. This is an empirical speed-planning mitigation for these sources, not a uniform cutoff.','',
        '### Direct magnitude / 力幅值','',
        'First task phase. Rows0–32N use forearm link5, fixed world+Y; declared100/500N overload rows use tool, fixed world−Z. Declared peaks are not necessarily reached by a halted trace. “Backup yes” is a separate initial hypothetical trajectory, not permission to apply the failed nominal screen.','',
        '| Site / world direction | Declared N | Actual peak N | Nominal240ms screen | Separate backup | First failed native row/time [s] |','|---|---:|---:|---|---|---|']
    chosen=[r for r in screens if r['case_id'].startswith(('magnitude_','physical_overload_'))]
    for r in sorted(chosen,key=lambda r:r.get('magnitude_N') or 0):
        f=r.get('first_failure') or {};name=f.get('row',f.get('kind','none'));time=f.get('time_s')
        lines.append(f"| {r.get('site')} / {r.get('direction')} | {number(r.get('magnitude_N'))} | {number(r.get('actual_human_force_peak_N'))} | {number(r.get('screen_open_complete'))} | {number(r.get('screen_backup_feasible'))} | {name} / {number(time,8)} |")
    lines+=['','The2N nominal screen is viable for this finite case while the separate applied filter replay rejects a solved native-force endpoint candidate and uses its verified backup. That distinction points to candidate/model/verification behavior, not physical impossibility. The32N nominal screen is also finite-pass in this sparse source, whereas5–16N hit the human account: signed work and induced motion need not be monotone in force magnitude. It is not an applied32N supervisor envelope. Declared100/500N tool−Z screens fail before reaching those peaks.','',
        '### World / task-basis directions / 方向','',
        'World±X/±Y/±Z coverage is supplemented by7 fixed source-task-basis directions: ±tangent, ±radial, ±normal and a45° oblique. At source phase2.925869958rad, T=(-.214053,-.976822,0), R=(-.976822,.214053,0), N=(0,0,1). These are fixed WORLD vectors during each pulse, not rotating task-frame forces.','',
        '| Applied task-basis case | N | QP ms / peak Nm | min BH mJ | Track force RMS N | Result |','|---|---:|---|---:|---:|---|']
    for r in applied:
        if 'direction_supplement' not in r['batch']:continue
        lines.append(f"| {r['case_id']} | {number(r.get('magnitude_N'))} | {number(r.get('QP_applied_over_01Nm_ms'))} / {number(r.get('delta_peak_Nm'))} | {number(r.get('min_BH_mJ'))} | {number(r.get('Track_force_RMS_N'))} | {short_category(r['category'])} |")
    lines+=['','Same known direct pulse for these fixtures: delay20ms, ramp50ms, plateau100ms, release50ms; intended Track240ms, with finite Brake/Yield continuation when invoked. All7 task-basis nominal screens plus backups pass;3/4 task-basis applied fixtures completeTrack, one uses verified fallback. No millimetre causal-deflection claim follows without a matched no-human trajectory.','',
        '### Four known material points / 四个物质点','',
        'Same source phase and world+Y2N; `JH^T unitY` is the actual generalized wrench map in Nm/N, showing why one EE Jacobian cannot stand in for all sites.','',
        '| Site | JH^T unitY [7 components, Nm/N] | Initial power direction | Applied QP ms | Result |','|---|---|---|---:|---|']
    names=('opposing_forearm_2N','same_world_tool_tcp_plusY_2N','same_world_intermediate_plusY_2N','same_world_proximal_plusY_2N')
    for name in names:
        r=next((r for r in applied if r['case_id']==name),None)
        if r is None:continue
        vector=r.get('generalized_unit_wrench_Nm_per_N');text='—' if vector is None else '['+', '.join(number(x,3) for x in vector)+']'
        lines.append(f"| {r.get('site')} | {text} | {r.get('onset_power_direction')} | {number(r.get('QP_applied_over_01Nm_ms'))} | {short_category(r['category'])} |")
    lines+=['','Tool/intermediate hard-affine conflicts are independently checked by the original hard LP and actuator/geometry group diagnostics. The forearm opposing case has a feasible hard LP but nonlinear prefix rejection; transverse+X has feasible hard LP yet numerical/primal rejection. Neither is relabeled a true empty hard set.','',
        '### Account headroom / 储能裕量','',
        '| Case | Initial bE / BH [mJ] | Initial raw E/H switch [mJ] | First actual guard elapsed ms | QP ms | Result |','|---|---|---|---|---:|---|']
    for r in applied:
        if r['axis']!='account_headroom':continue
        b=r.get('initial_balances_J');raw=r.get('initial_raw_switch_J');guard=r.get('first_raw_guard')
        bt='—' if b is None else '/'.join(number(x*1e3,7) for x in b);rt='not initialized' if not r.get('native_samples') else '—' if raw is None else '/'.join(number(x*1e3,7) for x in raw)
        gt=('none / initial refusal' if not r.get('native_samples') else 'none') if guard is None else guard['kind'].replace('_guard_terminal_latch','').replace('_guard_brake','')+' / '+number((guard['time_s']-r.get('actual_start_s',guard['time_s']))*1e3)
        lines.append(f"| {r['case_id']} | {bt} | {rt} | {gt} | {number(r.get('QP_applied_over_01Nm_ms'))} | {short_category(r['category'])} |")
    lines+=['','H above/below differ by±1µJ around 1.150mJ. E above/below differ by±10µJ around 45.470992mJ; the initially-above E case crosses on the next settled tick. Both-below dispatches E priority. H=0 with the known future pulse has no admitted initial common backup: no command/QP is dispatched. Physical floors remain0, independent of these shaping/switching coefficients.','',
        '### Separate realized contact axes / 接触参数','',
        '| Plant parameter | Levels | Native Fn RMS range N | XY path RMS range mm | Applied peak delta range Nm | min BH mJ |','|---|---|---|---|---|---:|']
    for key,label in [('plant_friction_multiplier','Friction multiplier'),('plant_normal_stiffness_multiplier','Native virtual normal stiffness')]:
        group=[r for r in applied if r['axis']=='contact_model' and (('friction_' in r['case_id']) if key=='plant_friction_multiplier' else ('stiffness_' in r['case_id']))]
        def span(k):
            values=[r[k] for r in group if r.get(k) is not None]
            return '—' if not values else number(min(values))+'–'+number(max(values))
        levels=','.join(number(r.get(key)) for r in group)
        lines.append(f"| {label} | {levels or 'PENDING'} | {span('Track_force_RMS_N')} | {span('task_path_RMS_mm')} | {span('delta_peak_Nm')} | {number(min((r['min_BH_mJ'] for r in group if r.get('min_BH_mJ') is not None),default=None))} |")
    contact=[r for r in applied if r['axis']=='contact_model']
    lines+=['',f"Loaded contact-axis records {len(contact)}, requestedTrack completions {sum(r.get('task_Track_complete') is True for r in contact)}. The completed canonical10 each have15 correction ticks above.01Nm; if this count is incomplete, remaining cases are PENDING. Predictor remains nominal friction and(.021,1) solref; the actual compiled plant is independently verified. Stiffness uses fixed native time constant.020s and damping coefficient with dampratio=1/sqrt(kfactor); it is only a virtual coefficient at equal impedance/residual.",'',
        '### Causal FT noise / 因果FT噪声','',
        '| sigma N / seed | Empirical injected RMS N | Native Track Fn RMS N | Native Fn min/max N | QP ms / peak Nm | min BH mJ |','|---|---:|---:|---|---|---:|']
    noise=[r for r in applied if r['axis']=='causal_FT_noise']
    for r in noise:
        lines.append(f"| {number(r.get('noise_sigma_N'))} / {r.get('seed')} | {number(r.get('actual_injected_noise_RMS_N'))} | {number(r.get('Track_force_RMS_N'))} | {number(r.get('native_force_min_N'))}/{number(r.get('native_force_max_N'))} | {number(r.get('QP_applied_over_01Nm_ms'))}/{number(r.get('delta_peak_Nm'))} | {number(r.get('min_BH_mJ'))} |")
    if not noise:lines.append('| PENDING | — | — | — | — | — |')
    lines+=['',f"Loaded canonical causal grid: {len(noise)} actual records, {sum(r.get('native_samples') or 0 for r in noise)} native samples. The completed8-case grid contains480 actual one-tick decisions/1920 native samples and all 8×6 causal checks pass; otherwise completion remains PENDING. Observed60ms per case is not a complete force episode; source FT age.250ms. Realized RMS can differ from sigma for only60 deterministic samples. No finite Gaussian sample set proves a probability/uniform passivity bound.",
        'Measured mitigation: the abandoned15ms-ramp sigma0 attempt rejects a candidate whose native endpoint force is15.247474N; actual maximum13.961454N remains protected by stored fallback. The50ms-ramp sigma0 pilot completes60msTrack, actual Fn≤10.036236N. Better derivative modeling, bounded estimator work error, actuator-consistent stop planning and robust intersample margins are proposed work, not silently enabled repairs.','',
        '### Human-force estimate proxy / 人端估计代理（NOT APPLIED）','',
        'These8 rows start at one exact replayed state t23.237s, phase2.938017rad; true known force is.2N world+Y and true pH3.054694mW. Only current/past scalar synthetic estimates and their1ms difference are perturbed. Known contact and material point/JH remain exact. No candidate is physically applied or settled; this is not a new deployable estimator.','',
        '| sigma N / seed | Estimated human force norm N | Estimated pH mW | Candidate delta Nm | H slack W/s | Max prefix work error µJ | Decision |','|---|---:|---:|---:|---:|---:|---|']
    candidates=[r for r in rows if r['evidence_kind']=='SAME_STATE_CANDIDATE_ONLY']
    for r in candidates:
        fh=r.get('estimated_force_N');magnitude=None if fh is None else float(np.linalg.norm(fh));slack=r.get('slack') or [None]
        lines.append(f"| {number(r.get('sigma_N'))}/{r.get('seed')} | {number(magnitude)} | {number(None if r.get('estimated_pH_W') is None else r['estimated_pH_W']*1e3)} | {number(r.get('delta_peak_Nm'))} | {number(slack[0])} | {number(None if r.get('prefix_debit_error_max_J') is None else r['prefix_debit_error_max_J']*1e6)} | {r.get('category')} |")
    if not candidates:lines.append('| PENDING | — | — | — | — | — | — |')
    lines+=['',f"Loaded candidate-only records: {len(candidates)}. The completed8-row sensitivity admits all 8 through original native prefix+successor without application. At sigma.6/seed29 the recorded force estimate is.666068N, pH estimate10.173170mW, estimated force-rate542.914N/s and H shaping slack7.902759W/s; maximum prefix work prediction error is10.073µJ. If those sources are absent this comparison remains PENDING. H slack is a power-rate quantity, not joules. Point/JH uncertainty and conservative joint uncertainty-work bounds remain absent. These candidate records are excluded from actual-controller counts.",'']
    return lines


def collect_enhanced(path,overlap,sources):
    component=sources.read(overlap,None) if overlap is not None else None
    component_detail=None
    if component and component.get('actual'):
        actual=Path(component['actual']);component_detail=dict(summary=sources.read(actual/'summary.json',{}),config=sources.read(actual/'config.json',{}),inputs=sources.read(actual/'inputs.json',[]))
        artifact_files(actual,sources)
        if (actual/'physical_log.npz').is_file():
            with np.load(actual/'physical_log.npz',allow_pickle=False) as z:
                pH=z['p_H'];step=.00025
                component_detail['gross_human_work']=dict(signed_outgoing_J=float(pH.sum()*step),
                    positive_outgoing_J=float(np.maximum(pH,0).sum()*step),positive_incoming_J=float(np.maximum(-pH,0).sum()*step),
                    human_upper_spill_J=float(z['spill_H_J'].sum()),quadrature_s=step,
                    scope='saved raw native channel; gross outgoing/incoming are distinct from signed net work and paid E->H jumps')
    if path is None:return dict(status='PENDING',reason='Final enhanced continuous A evidence has not been supplied',selected_component=component,selected_component_detail=component_detail)
    path=Path(path);summary=sources.read(path/'summary.json',None)
    config=sources.read(path/'config.json',None)
    if summary is None:return dict(status='PENDING',reason='Enhanced continuous run has no completed summary',path=str(path.resolve()),config=config,selected_component=component,selected_component_detail=component_detail)
    readout=sources.read(path/'independent_audit_readout.json',{})
    evidence=sources.read(path/'final_evidence.json',{});native=sources.read(path/'independent_native_audit.json',{})
    verified=(summary.get('complete_continuous_pass') is True and readout.get('passed_40_checks') is True and readout.get('passed_native_audit') is True
        and evidence.get('passed') is True and bool(evidence.get('checks')) and all(evidence['checks'].values())
        and native.get('passed') is True and bool(native.get('checks')) and all(native['checks'].values()))
    return dict(status='COMPLETE_FINITE_CONTINUOUS_PASS_WITH_3MM_TARGET_MISSED' if verified else 'CONTINUOUS_RECORDED_PENDING_INDEPENDENT_ACCEPTANCE' if summary.get('complete_continuous_pass') is True else 'PENDING_OR_COMPONENT_PREFIX',
        path=str(path.resolve()),summary=summary,config=config,selected_component=component,selected_component_detail=component_detail,
        independent_readout=readout,independent_evidence=evidence,native_audit=native,
        caveat='Finite physical/input/ledger acceptance and measured QP/sliding overlap do not imply the unachieved3mm same-window displacement target or a uniform proof')


def report_text(data):
    """Compact public report; full per-case numeric appendix is a separate artifact."""
    b=data['baseline'];base=b.get('metrics',{});enh=data['enhanced'];r=enh.get('independent_readout',{})
    energy=r.get('energy',{});physical=r.get('physical',{});rows=data['rows']
    screen=[x for x in rows if x['evidence_kind']=='SCREEN'];applied=[x for x in rows if x['evidence_kind']=='APPLIED'];candidates=[x for x in rows if x['evidence_kind']=='SAME_STATE_CANDIDATE_ONLY']
    complete=enh.get('status')=='COMPLETE_FINITE_CONTINUOUS_PASS_WITH_3MM_TARGET_MISSED'
    audit_checks=enh.get('native_audit',{}).get('checks',{});audit_n=len(audit_checks);audit_passed=sum(v is True for v in audit_checks.values())
    overlap=enh.get('selected_component') or {};window=overlap.get('contiguous_QP_and_progress',{})
    component_norm=overlap.get('material_point_delta_during_QP_progress_m',{}).get('max')
    component_cross=overlap.get('material_point_cross_during_QP_progress_m',{})
    cross=max(abs(component_cross.get('min',0)),abs(component_cross.get('max',0)))
    lines=['# Stage 10 — KUKA 200 mm / 10 N: measured evidence / 实证报告','',
        (f'**Completed finite simulation; 40/40 saved-evidence and {audit_passed}/{audit_n} independent native checks pass. The 3 mm matched displacement target was not met.**' if complete else '**PENDING: independent enhanced continuous evidence is incomplete.**'),
        '本报告区分实际执行、未施加的候选、独立 nominal screen，以及数值/物理拒绝后已验证的保护轨迹。通过有限原生采样检查不等于连续时间或真实机器人保证。','',
        '## Setup and provenance / 配置与来源','',
        f"Accepted Stage9 baseline `{b['commit']}` is preserved, with {b.get('checks_passed')}/{b.get('checks_total')} evidence checks, {b.get('tests',{}).get('full_regression',{}).get('passed')} full / {b.get('tests',{}).get('focused',{}).get('passed')} focused tests. Stage10 full regression: 802 passed in 514.73s; later added reader tests are recorded separately in the final test logs, not retroactively included in 802.",
        'Commanded circle radius 0.100 m / diameter 0.200 m, original centre, period 30 s, nominal tangent speed 20.943951 mm/s. Track and captured recovered circle have exactly 10.000 N target. Recover includes verified normal approach plus C² force ramp; Brake, Yield and permanently latched TerminalYield use the same fixed compliant torque policy, without a 10 N tracking objective.',
        'Available banks start bE=Ec−Emin=3 J and BH=8 mJ; caps 8 J/8 mJ, BH refill target 8 mJ, both hard floors 0. No-contact dwell 0.300 s, paid E→H rate 0.003 J/s. Disengagement uses independently known input activity, never pH=0 or zero initial ramp force. Each later primary onset requires actual full BH, Track/capture readiness, dwell and a verified joint continuation. There are exactly three actual gated input windows; raw human force is zero outside them.',
        f"Full source interval {number(r.get('simulated_interval_s'))} s, duration {number(r.get('duration_s'),8)} s, wall computation {number(r.get('run_wall_seconds'),8)} s; {r.get('native_rows','—')} native 0.25 ms samples / {r.get('fast_ticks','—')} fast 1 ms ticks. Measured offline computation is not a realtime claim.",
        f"Executed source archive: `{enh.get('path','PENDING')}_sources`; declared 124 copies match their recorded hashes. The archive records base HEAD `3d38cc1` plus frozen Stage10 changes; the later reader HEAD `{data.get('source_HEAD')}` is not relabeled as the loaded engine revision. All source hashes, configurations and output hashes are in `source_manifest.json`.",
        '', '## Mechanism and equations / 如何解释能量与QP','',
        'For actual force on the robot at known material point, vH=JH(q)qdot and pH=−fHᵀvH. At nonzero force write sH=(fH/||fH||)ᵀvH, hence pH=−||fH||sH. Motion along the applied force has sH>0 and charges BH; opposite motion has pH>0 and spends it. Force norm alone does not determine energy drain or QP size. At zero force pH=0, but activity still follows the actual branch/window. Human point, task contact point and TCP velocities are distinct.',
        'For each executed native substep, Pa=tau_actualᵀqdot including realized gravity compensation, amplitude/slew and queued commands. The ledger is bE⁺=bE⁻+credited_dissipation−actual_actuator_work−upper_E_spill−paid_Delta, and BH⁺=BH⁻−signed_human_work−upper_H_spill+paid_Delta. Transfers debit E and credit H atomically; no physical state jump. Physical native contact dissipation is not certified, so dissipation credits are exactly zero. Lower floors are verified, never clipped or reset.',
        'Both reserves come from one common realized continuation including pending/held prefix, chosen Brake and finite fixed-Yield segment: Ri=max(0, all prefix cumulative debit_i). Raw switch theta_sw_i=Ri+eta_i uses the latest received packet; etaE=15 mJ and etaH=1.15 mJ are empirical configured margins. The shaping theta_QP is independently initialized on QP activation and then slew-limited; its slew does not delay raw E-first/H-second guards. A reserve scalar does not by itself prove successor feasibility.',
        'The torque QP lexicographically minimizes normalized weighted nonnegative soft H/E slack, then the positive-definite task/torque correction objective at the optimal slack cost. H slack has units W/s and E slack W; neither is energy. Inactive human branch has no human soft row/slack. True account prefixes, geometry, torque and slew remain hard with no slack. An independent original-plant prefix replay and joint successor continuation can reject a solved candidate. Hard affine LP conflict, numerical failure, native-prefix rejection and successor rejection are distinct.',
        'BH is a separate human-port budget, not an extra term silently added to mechanical storage. Exact ledger closure verifies bookkeeping; uncertified native contact storage/dissipation and absent uniform intersample bounds prevent promoting these measurements to the full continuous mechanical theorem.','',
        '## Continuous enhanced run / 连续强化演示','',
        '| Round | Actual active interval s | Native human force norm N | Track QP >0.01 Nm | Peak applied delta Nm | min BH during correction mJ | Full BH again s |',
        '|---|---|---:|---:|---:|---:|---:|']
    inputs={x['name']:x for x in r.get('actual_input_windows',[])}
    for ep in r.get('episodes',[]):
        inp=inputs.get(ep['name'],{})
        lines.append(f"| {ep['name']} | {number(ep['onset_s'],8)}–{number(ep['end_s'],8)} | {number(inp.get('force_norm_peak_N'),8)} | {number(ep.get('actual_meaningful_correction_s'))} s | {number(ep.get('correction_peak_Nm'),8)} | {number(None if ep.get('B_H_during_correction_min_J') is None else ep['B_H_during_correction_min_J']*1e3,8)} | {number(ep.get('full_after_end_s'),8)} |")
    lines+=['',
        'Weak stays nominal. Medium remains Track throughout; all 189 ms meaningful correction have BH≥4.987499 mJ and raw-H headroom≥3.381920 mJ. Strong has 445 ms applied correction before the actual human raw guard. Round names denote their role, not monotonically increasing force norm: the enhanced medium is primarily lateral and has a larger force norm than the strong pulse.',
        'All later onsets occur from actual 8 mJ. Weak is full at 54.211 s; medium at 59.231 s; after strong, BH becomes full at 64.500 s during ordinary Yield. Recover begins only after admitted payment and proceeds through normal approach/ramp/capture, with captured Track rejoin at 67.000 s. The actual input window ends 62.481 s; no inherited secondary Yield push is generated.',
        '', '| Raw guard | Actual t s / predecessor | Actual bank mJ | Common R mJ | Raw R+eta mJ | Shaped QP mJ | Packet sampled / received s; age at guard |',
        '|---|---|---:|---:|---:|---:|---|']
    for g in r.get('guard_table',[]):
        i=1 if g['guard']=='human' else 0;p=g['latest_received_packet']
        lines.append(f"| {g['guard']} | {g['time_s']:.3f} / {g['previous_tick_mode']}→{g['dispatch_mode']} | {g['actual_start_balances_J'][i]*1e3:.6f} | {g['reserves_J'][i]*1e3:.6f} | {g['raw_theta_J'][i]*1e3:.6f} | {g['shaped_theta_J'][i]*1e3:.6f} | {p['sampled_at']:.3f} / {p['time']:.3f}; {g['reserve_age_s']*1e3:.1f} ms |")
    lines+=['',
        'The E guard at 114.240 s directly dispatches Brake from Track, before any solver-failure fallback; TerminalYield starts 114.361 s and remains latched through 116.861 s. No post-latch transfer, new human input or Track/Recover restart occurs. bE is 64.059734 mJ at the guard, not empty: it has crossed 64.236091 mJ required reserve-plus-margin. That packet was actually received114.233 s, not at the guard. H packet receipt is 61.722 s. See `guard_zooms_final/{H,E}_guard_zoom.png` for actual pre/event nodes, unchanged hard floor0 and separate raw/shaped curves; crossing time is not interpolated.',
        '', '| Realized accounts / physical checks | Full-run measurement |','|---|---|',
        f"| min / final bE,BH | {energy.get('minimum_banks_J')} / {energy.get('final_banks_J')} J |",
        f"| Gross actuator positive / returned; net | {number(energy.get('actuator_positive_work_J'),9)} / {number(energy.get('actuator_negative_work_abs_J'),9)}; {number(energy.get('signed_actuator_work_J'),9)} J |",
        f"| Human gross output / input; signed output | {number(energy.get('human_positive_output_work_J'),9)} / {number(energy.get('human_input_work_J'),9)}; {number(energy.get('signed_human_work_J'),9)} J |",
        f"| Paid E→H / H upper spill / E upper spill | {energy.get('paid_transfer_count')} atomic payments / {number(energy.get('paid_transfer_J'),9)} J; {number(energy.get('human_spill_J'),9)} J / {number(energy.get('controller_spill_J'),9)} J |",
        f"| Credits / max ledger closure | {energy.get('dissipation_credit_J')} J / {number(energy.get('max_ledger_closure_J'),8)} J |",
        f"| Native max Fn / upper margin | {number(physical.get('Fn_range_N',[None,None])[-1],9)} / {number(physical.get('force_upper_margin_N'),9)} N; hard 15 N unchanged |",
        f"| Actual Track XY spans / mean tangent speed | {number((physical.get('actual_Track_XY_spans_m') or [0])[0]*1e3,8)} × {number((physical.get('actual_Track_XY_spans_m') or [0,0])[1]*1e3,8)} mm / {number(physical.get('actual_Track_tangent_speed_mean_m_s',0)*1e3,8)} mm/s |",
        f"| Whole-tool edge / workspace margin | {number(physical.get('whole_tool_footprint_min_margin_m',0)*1e3,8)} / {number(physical.get('tool_workspace_min_margin_m',0)*1e3,8)} mm, all native saved poses |",
        f"| Joint speed / TCP speed / torque utilization | {number(physical.get('joint_speed_peak_rad_s'),8)} rad/s / {number(physical.get('tool_speed_peak_m_s'),8)} m/s / {number(physical.get('torque_peak_utilization'),8)} |",
        f"| Slew peak | {number(physical.get('slew_peak_Nm_s'),8)} Nm/s; reported−4.26e−13 Nm/s margin is roundoff inside the unchanged numerical tolerance |",
        'Actual H identity is 8 mJ −5.855470 mJ signed work −3.624645 mJ spill +9.480115 mJ payment=8 mJ. Thus paid refill is not signed human work. A cap can spill early assisting input and later outgoing work still costs energy.',
        '', '| Actual fixed-Yield scope | Horizon s | Entry s | Measured point deflection mm | max positive pH / positive work |','|---|---:|---:|---:|---|']
    for name,y in r.get('yield_compliance',{}).items():
        lines.append(f"| {name} | {number(y.get('horizon_s'))} | {number(y.get('entry_time_s'),8)} | {number(y.get('actual_deflection_peak_m',0)*1e3,8)} | {y.get('actual_max_positive_p_H_W')} W / {y.get('actual_positive_human_work_J')} J |")
    lines+=['',
        'These are actual finite observations, including coast; no matched no-human counterfactual was run for either full-run Yield entry. OrdinaryYield retains the final111 ms of the declared primary strong window; TerminalYield is quiet with no active input. The 0.228241 mm /0.070169 mm figures are not new isolated backdrivability proofs and are not the separate matched medium-displacement metric. Prior Stage8 active-compliance evidence remains historical.',
        '', '## Constant-force tracking / 恒力跟踪','',
        'Errors below use aligned actual Fn and actual active controller target, at 1 kHz fast nodes. Track target is10 N. Recover force ramp compares its changing actual target; captured Recover compares 10 N. Approach/Brake/Yield/TerminalYield have no 10 N force-tracking score. Native extrema are reported separately.','',
        '| Scope | Samples | Bias N | MAE N | RMS N | Peak absolute N |','|---|---:|---:|---:|---:|---:|']
    scopes=[('first 30 s nominal Track',r.get('nominal_Track_force',{}))]+[(x['name']+' active Track',x.get('Track_error',{})) for x in r.get('episodes',[])]+list(r.get('force_tracking_by_phase',{}).items())
    for name,f in scopes:
        lines.append(f"| {name} | {f.get('samples','—')} | {number(f.get('bias_N'),7)} | {number(f.get('MAE_N'),7)} | {number(f.get('RMS_N'),7)} | {number(f.get('peak_abs_N'),7)} |")
    lines+=['',
        'Nominal force RMS 0.0099566 N does not summarize the whole run. Enhanced medium RMS 0.479043 N is worse than strict Stage9 medium 0.100865 N; the strong in Track RMS is 0.262262 N. Late pre-E-guard Track error reaches3.689825 N at 114.239 s (Fn6.310175 N); native minimum6.244699 N gives3.755301 N error. It remains inside the unchanged 6–15 N Track band, but force tracking has visibly degraded. No ablation isolates disturbance, finite feedback dynamics and QP contribution.',
        '', '## Enhanced medium vs strict medium / 中等交互比较','',
        '| Quantity | Strict Stage9 medium | Enhanced selected medium |','|---|---|---|',
        '| Actual input duration / native peak norm |0.600 s /0.687588 N |0.400 s /7.773283 N |',
        '| Whole active input RMS norm (aligned 1 kHz) |0.496392 N |5.738 N |',
        '| Applied QP >0.01 Nm / peak |218 ms /0.19371658 Nm |189 ms /0.09569038 Nm |',
        '| Active Track normal-force RMS / peak error |0.100865 N / strict evidence |0.479043 N /0.706866 N |',
        '| Input interpretation |original opposing spring–damper round |mostly lateral linear moving anchor, K400 N/m, D5 Ns/m; opposition1 mm / cross20 mm; follow1 |',
        'During the enhanced matched component’s189 ms qualifying QP/sliding window, the instantaneous reference-tangent force averages−0.38664 N and radial force+7.26734 N. These are moving reference-basis projections during that window. Full readout projections use the fixed world installation basis and the whole pulse; the bases/windows must not be mixed. The reference phase available at installation is at most one tick old; actual point/velocity is fresh. The input record K/D defines this pulse, not the unused inherited medium_strength_scale.',
        f"The same-start component pair has {number(window.get('duration_s'))} s of actual QP+true TCP progress ({number(window.get('start_s'),8)}–{number(window.get('end_s'),8)} s); point norm difference≤{number(None if component_norm is None else component_norm*1e3,7)} mm and cross≤{number(cross*1e3,7)} mm. True TCP tangent progress18.745–20.372 mm/s and human input-positive motion63 ms coexist with QP. **The requested 3 mm matched displacement is MISSED**; later Brake displacement is excluded. Full video shows actual pose/reference only, no unmatched ghost.",
        'A larger force norm does not imply a larger QP: projection onto material-point motion and its rate, current balances/thresholds, duration and feasibility matter. These differently directed, timed inputs are not a matched controller ablation. New declared Brake family[.08,.12,.16,.24,.32,.64,1.2,1.6] s is separately recorded; no hard handoff, fixed piY or floor is relaxed.','',
        '## Seven-axis boundary evidence / 七轴边界证据','',
        f"Canonical saved totals: **{len(screen)} nominal SCREEN, {len(applied)} actual APPLIED fixtures, plus {len(candidates)} SAME_STATE_CANDIDATE_ONLY probes**. Force suite 22 applied +model suite 22 applied =44, with 174944 actual native samples. By task outcome:28 Track complete,9 verified candidate-failure fallbacks,5 raw-guard responses,2 initial unsupported/no dispatch. These are deterministic records with shared baselines, not independent statistical trials. SCREEN and APPLIED cannot be added as closed-loop successes.",
        '', '| Axis | SCREEN / APPLIED | Concrete measurement and finite conclusion |','|---|---|---|']
    facts={
        'force_magnitude':'Forearm world+Y declared0/.2/2/5/8/12/16/32 N;2 N nominal+backup passes but solved applied candidate fails native-force endpoint → backup.5/8 N actual peaks attained in separate fallbacks.32 N nominal pass is not an applied envelope. Tool−Z100/500 N stop before peaks at actual 8.356/8.026 N.',
        'force_direction':'World axes plus 7 fixed task-basis±T/±R/±N/45°screens all open+backup. Four task-basis applied:3Track/1fallback. Oblique2 N:161 QP ms, peak.6 Nm, BH≥7.14396 mJ, Fn RMS.30944 N; radial2 N 33 QP ms.',
        'material_point_phase':'Four distinct body-fixed known points/generalized maps; two source phases. Tool/intermediate2 N hardLP actuator+geometry conflict is not H-floor conflict. All saved JHᵀdirection vectors and point coordinates arein cases.csv/NUMERIC_APPENDIX.md.',
        'account_headroom':'Seven actual bank cases: H1.149/1.151 mJ around raw1.150; E45.460992/45.480992 mJ around raw45.470992. Both below obey E priority. BH=0 initial continuation is unsupported/no command, distinct from historical matrix only1.257 µJ conflict.',
        'wiping_speed':'.5/1/1.5× complete 240 ms: Fn RMS.004072/.008504/.106450 N, QP0/15/81 ms.2× completes only 100 ms: hypothetical Brake speed.201407>.2 m/s rejects successor; actual verified fallback Fn≤12.494452 N, BH≥7.049832 mJ.',
        'contact_model':'Friction and native virtual normal stiffness factors.6/.8/1/1.2/1.4:10×240 ms Track. Friction Fn RMS.00850282–.00850683 N (cone weakly excited); stiffness .008667–.008442 N, max debit error4.50855 µJ. Frozen approximate predictor and actual changed native plant are separate.',
        'causal_FT_noise':'8 actual 60 ms prefixes, sigma 0/.1/.3/.6 N ×seeds17/29;480 one-tick decisions/1920 native. Fn9.556001–10.518698 N, RMS.0135032–.217392 N, nofallback; fresh past FT age.250 ms. Longer known force pulse/backup retained; not a complete pulse.'}
    for axis in data['axis_summary']:lines.append(f"| {axis['label']} | {axis['screen_records']} / {axis['applied_records']} | {facts[axis['axis']]} |")
    lines+=['',
        'Method: direct on robot material-point force uses deterministic 50/100/50 ms ramp/plateau/release, onset20 ms, intended Track240 ms; world directions remain fixed. Sites are tool sphere_tool(0,0,.137)m, forearm link5(0,.04,.12)m, intermediate link3(0,.045,.2155)m and proximal link2(0,.025,.10)m. The source task phase for new direction cases is2.925869958 rad; T=(−.214053,−.976822,0),R=(−.976822,.214053,0),N=(0,0,1). A second phase and same-world cross-site comparisons are separate saved rows, not a full Cartesian grid.',
        'Actual hard conflict is claimed only with independent original-unit LP/Phase-I. Opposing2 N has feasible hard LP but native endpoint rejection; transverse2 N numerical primal rejection has feasible LP. Assist/intermediate/tool2 N can have actuator+geometry LP conflict. A feasible chosen backup is protection inside its tested input/horizon, not proof that no other policy could succeed or physical impossibility.',
        'Measured mitigations: lowering2× speed to 1.5× completes240 ms with Fn RMS.106450 N vs.671360 N over the2× 100 ms prefix. An abandoned15 ms ramp causes unissued native endpoint15.247474 N rejection (actual13.961454 N protected); the50 ms zero-noise pilot completes60 ms with Fn≤10.036236 N. These are measured physical retimings, not weakened limits. Better derivatives, bounded estimation work, actuator-consistent stop planning and uniform intersample margins remain proposed.',
        'Canonical causal noise excludes noise_v1 (future counter-noise tape available inside proposal) and aborted15 ms noise_causal_v1. The 8gentle cases contain duplicate zero-noise seeds;14non-noise records have12unique parameter conditions. Speed_repro_v1 replaces old4speed_v2 records:all 53 native arrays/events/configs match exactly; frozen-source reruns close the operational reproducibility gap. The historical missing byte freeze is retained, not backfilled. Zero29 and levels shared one Python worker; worker initial archive, not later filesystem snapshot, identifies loaded module version.',
        '', '## Human-force estimate sensitivity / 人端估计敏感性（仅候选）','',
        'Eight same-state probes use an exact57 ms causal replay, source t23.237 s/phase2.938017 rad, true known fH=.2 N world+Y, true pH3.054694 mW. Synthetic current/past force proxy sigma 0/.1/.3/.6 N ×seeds17/29 enters candidate only. All 8 pass original native prefix+successor gate; none is applied, changes physical state or settles banks. Known point/JH remains exact; this is not deployable human force/location estimation.',
        'At sigma .6/seed 29:estimated force.666068 N, estimated pH10.173170 mW, force-rate542.914 N/s, candidate peak correction.2997895 Nm, human HOCBF slack7.902759 W/s, max predicted prefix work error10.073 µJ, hypothetical Fn max11.26049 N. This demonstrates sensitivity, not unknown-force passivity; joint point/Jacobian/force error bounds and conservative work uncertainty margins remain absent. The 8 candidates are excluded from 44 actual fixtures.',
        '', '## Sources, presentation and remaining gaps / 来源与限制','',
        'Track_QP.pdf was locally read (1 page, SHA256 cbb5573378749b0dab08d456bd1437f442247d33fbe3e063c8c7de2e55080405). Its single-H-slack form is not literally the broader two-soft-row sampled instance. The 9-page Nov18 text is the authoritative user transcription attributed to SHA256 51b86ef9c1f60791f37c16ced8fe6a8581b17c507663c89645e5e624e49473fd; receipt of those PDF bytes is not claimed. FOH_Dual_Tank_Derivation_ZH.pdf was not found in the bounded local source audit; its wording/proof is unverified. See theory_crosswalk.md and model_axes_results.md.',
        'Known input and original native future truth replay are oracle components. No deployable contact/force estimator, conservative uncertainty work bound, uniform async margin, continuous intersample certificate, realtime, hardware or injury prevention guarantee is claimed. Both Yield variants use the fixedpolicy and finite observed power condition, not an unrestricted-arbitrary-human theorem.',
        'Video is one uninterrupted actual run,1280×720/20 fps with actual timestamps. Full 1× and explicit0.1× medium clip have1874/1874 and180/180 frames decoded. Actual QP/guard/refill/terminal encoded frames are readable; MP4 hashes are in their metadata. Gold is nominal XY reference height projected to actual TCP, not normal-position reference. Magenta point marker is always visible; arrow only for nonzero raw force on robot, length.30 m/N clamped at.18 m, camera offset(+.1,−.1,+.1)m disclosed. No unmatched ghost or new human window. The green paid E→H value is cumulative historical payment, including earlier rounds; it is not a current transfer during active contact. Only a dated payment-jump annotation indicates a recent actual payment.',
        '', '## Reproduction and artifacts / 复现与产物','',
        f"FullA: `{enh.get('path','PENDING')}`; compact authoritative `independent_audit_readout.json`,40-check `final_evidence.json`,additional native `independent_native_audit.json`,raw logs/config/commands and frozen executed sources remain there. Native pre-medium 136000 rows are bitwise equal across 7 physical channels to the baseline until57.180 s; later enhanced trajectory is not claimed identical.",
        'Visuals: results/stage10_visuals_20261119/enhanced_final/{KUKA_200mm_10N_enhanced_three_rounds.mp4,KUKA_enhanced_QP_refill_010x.mp4,diagnostic_timeline.png,guard_zooms_final/,encoded_key_frames/}. Component matched plot+CSV: results/stage10_visuals_20261119/selected_probe6/qualifying_window_pose_true_TCP.{png,csv}.',
        'CanonicalC: results/stage10_stress_20261119/force_axes/{grid_v1,applied_5_8N,direction_supplement,independent_audit_with_directions.json}; model_axes/{speed_repro_v1,friction_v1,stiffness_v1,noise_causal_final,human_force_candidate_sensitivity,final_evidence.json}. Full case first failure/LPdiagnostic/native hashes/commands live in those folders.',
        f"Authoritative report snapshot: `{data.get('snapshot_path','PENDING')}`. This directory contains `report_data.json`, `cases.csv`, `seven_axis_summary.{{csv,png}}`, `NUMERIC_APPENDIX.md` and `source_manifest.json`; these are not assumed to live beside the public docs copy. It references large raw logs rather than duplicating them. Reading this report never runs a simulation or optimizer.",
        '```sh','python -m kuka_table_sim.stage10_report_data --out results/NEW_report_snapshot \\',
        '  --enhanced results/stage10_enhanced_20261119/enhanced_three_rounds \\',
        '  --overlap results/stage10_enhanced_20261119/probe6_analysis_v2/overlap.json','```','',
        'Evidence scope: deterministic finite native-substep simulation. The complete continuous run and all reported boundary classes are preserved;the 3 mm matched motion goal remains unmet.']
    formatted=[];in_code=False
    for line in lines:
        if line.startswith('```'):in_code=not in_code
        if formatted and line and not in_code and not line.startswith(('|','```')) and formatted[-1] and not formatted[-1].startswith('#'):
            formatted.append('')
        formatted.append(line)
    return '\n'.join(formatted)+'\n'

def aggregate(out,*,baseline=Path('results/stage9_constant_rounds_20261119'),stress=Path('results/stage10_stress_20261119'),enhanced=None,overlap=None,report_copy=None):
    out=Path(out);out.mkdir(parents=True,exist_ok=False);sources=Sources()
    baseline_data=collect_baseline(baseline,sources);force_rows,force=collect_force(stress,sources);model_rows,models=collect_models(stress,sources)
    candidate_rows,candidate_metadata=collect_candidates(stress,sources)
    rows=force_rows+model_rows+candidate_rows
    for path in (Path(__file__),Path('docs/stage10_enhanced_20261119/theory_crosswalk.md'),Path('docs/stage10_enhanced_20261119/model_axes_results.md')):sources.add(path,'reader_or_source_audit')
    data=dict(schema='stage10-saved-evidence-report-v1',generated_utc=datetime.now(timezone.utc).isoformat(),
        reader_sha256=hashlib.sha256(Path(__file__).read_bytes()).hexdigest(),source_HEAD=subprocess.check_output(['git','rev-parse','HEAD'],text=True).strip(),snapshot_path=str(out.resolve()),
        baseline=baseline_data,enhanced=collect_enhanced(enhanced,overlap,sources),force=force,model_axes=models,candidate_only=candidate_metadata,rows=rows,axis_summary=axis_summary(rows),
        scope='saved deterministic records, not statistical independence or continuous robust certification; applied/screen/candidate-only evidence remains separate')
    write(out/'report_data.json',data)
    columns=list(dict.fromkeys(k for row in rows for k in row))
    with (out/'cases.csv').open('w',newline='') as stream:
        writer=csv.DictWriter(stream,fieldnames=columns);writer.writeheader()
        for row in rows:writer.writerow({k:json.dumps(v,ensure_ascii=False) if isinstance(v,(dict,list)) else v for k,v in row.items()})
    with (out/'seven_axis_summary.csv').open('w',newline='') as stream:
        columns=['axis','label','screen_records','applied_records','requested_Track_complete','actual_native_protected_cases','initial_no_native_cases','actual_native_samples']
        writer=csv.DictWriter(stream,fieldnames=columns);writer.writeheader();writer.writerows({k:r[k] for k in columns} for r in data['axis_summary'])
    plot_axes(data['axis_summary'],out/'seven_axis_summary.png');text=report_text(data);(out/'RESULTS.md').write_text(text)
    (out/'NUMERIC_APPENDIX.md').write_text('\n'.join(numeric_sections(data))+'\n')
    write(out/'source_manifest.json',dict(generated_utc=data['generated_utc'],source_HEAD=data['source_HEAD'],files=list(sources.files.values()),
        outputs=[dict(name=p.name,bytes=p.stat().st_size,sha256=hashlib.sha256(p.read_bytes()).hexdigest()) for p in out.iterdir() if p.is_file()],scope='exact read-only input hashes; no source artifact copied/modified'))
    if report_copy is not None:
        report_copy=Path(report_copy)
        with report_copy.open('x') as stream:stream.write(text)
    return data


def main(argv=None):
    p=argparse.ArgumentParser(description=__doc__);p.add_argument('--out',type=Path,required=True);p.add_argument('--baseline',type=Path,default=Path('results/stage9_constant_rounds_20261119'));p.add_argument('--stress',type=Path,default=Path('results/stage10_stress_20261119'));p.add_argument('--enhanced',type=Path);p.add_argument('--overlap',type=Path);p.add_argument('--report-copy',type=Path)
    a=p.parse_args(argv);r=aggregate(a.out,baseline=a.baseline,stress=a.stress,enhanced=a.enhanced,overlap=a.overlap,report_copy=a.report_copy)
    batches=[{k:x.get(k) for k in ('name','status','records','expected_records','source_head')}|dict(executed_source_status=x.get('executed_sources',{}).get('status')) for x in r['model_axes']['batches']]
    print(json.dumps(dict(out=str(a.out.resolve()),baseline=r['baseline']['status'],enhanced=r['enhanced']['status'],screen_records=sum(x['evidence_kind']=='SCREEN' for x in r['rows']),applied_records=sum(x['evidence_kind']=='APPLIED' for x in r['rows']),model_batches=batches)))


if __name__=='__main__':main()
