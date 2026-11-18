"""Read-only native-sample audit of Stage8's authorized reference changes."""
import argparse
from dataclasses import asdict
import hashlib
import json
from pathlib import Path

import numpy as np

from .continuous_demo import DemoConfig
from .stage6_evidence import audit as native_audit, read
from .stage7_evidence import conformance


def audit(run, *, accepted=Path('results/stage6_solver_20261118/continuous_default_repaired')):
    run,accepted=Path(run),Path(accepted)
    evidence=native_audit(accepted,run,kinematics=True)
    evidence['comparison']['interpretation']='Stage8 intentionally starts from a separately controlled enlarged-circle state; initial physical divergence is expected, and is not attributed to the solver.'
    evidence['known_input_scope']='Original force gains, material point and pulse templates; equivalent nominal phase onsets and actual-geometry anchor recomputation. Geometry/recovery changes are authorized; force arrays need not match Stage6.'
    cfg=read(run/'config.json');parameters=cfg['config']
    ticks=read(run/'ticks.json');events=read(run/'events.json')
    with np.load(run/'physical_log.npz') as z:
        arrays={k:z[k].copy() for k in ('t','p_H','q','task_point')}
    stage7=conformance(ticks,events,parameters,arrays)
    checks=dict(evidence['checks'])
    checks['complete_requested_continuous_sequence']=checks.pop('complete_uninterrupted_run')
    checks['actual_uninterrupted_native_timeline']=bool(len(arrays['t'])>1 and
        np.all(abs(np.diff(arrays['t'])-.00025)<1e-10))
    # Equality to Stage6's smaller initial trajectory is intentionally false.
    # Retain that comparison in evidence; replace just these two frozen-source
    # gates with explicit authorized-change tests and normal physical checks.
    legacy={k:checks.pop(k) for k in
        ('initial_and_config_unchanged','frozen_main_runner_AST_unchanged')}
    permitted={'circle_scale','recovery_policy','maximum_s',
               'weak_start_s','medium_start_s','strong_start_s'}
    base=read(accepted/'config.json')['config']
    unexpected={k:[base.get(k),v] for k,v in parameters.items()
                if k not in permitted and base.get(k)!=v}
    invocation=read(run.with_name(run.name+'_invocation.json'),{})
    alignment=invocation.get('alignment',{})
    old=alignment.get('old_circle',{});new=alignment.get('new_circle',{})
    semantic=read(run.parent/'semantic_source_preservation.json',{})
    core_hashes=bool(semantic.get('passed')) and all(Path(v['path']).is_file() and
        hashlib.sha256(Path(v['path']).read_bytes()).hexdigest()==v['stage8_sha256']
        for v in semantic.get('files',[]))
    controls={Path(v['path']).name for v in semantic.get('files',[])} | {
        'continuous_demo.py','demo_recovery.py','recover_reference.py','stage8_circle.py'}
    saved_sources=run.with_name(run.name+'_sources')
    executed_hashes=bool(controls) and all((saved_sources/name).is_file() and
        (saved_sources/name).read_bytes()==(Path('kuka_table_sim')/name).read_bytes()
        for name in controls)
    radius=cfg['circle']['radius_m'];period=cfg['circle']['period_s']
    footprint=whole_tool_margin(arrays['q'])
    phase_alignment=[]
    for item in read(run/'inputs.json',[]):
        key=item['name']+'_start_s'
        old_offset=alignment.get('original_onset_offsets_s',{}).get(key)
        if old_offset is None:continue
        expected=alignment['old_phase_rad']+2*np.pi/old['period_s']*old_offset
        actual=alignment['new_phase_rad']+2*np.pi/new['period_s']*(item['time_s']-cfg['initial_time_s'])
        tick=next((r for r in ticks if abs(r['t_s']-item['time_s'])<1e-8),None)
        measured=None if tick is None else tick.get('phase')
        expected_tick=expected+2*np.pi/old['period_s']*.001
        phase_alignment.append(dict(name=item['name'],time_s=item['time_s'],
            old_equivalent_reference_phase_rad=expected,new_reference_phase_rad=actual,
            error_rad=actual-expected,ramp_s=item['ramp_s'],hold_s=item['hold_s'],
            K=item['K'],D=item['D'],actual_tick_reference_phase_rad=measured,
            old_equivalent_tick_phase_rad=expected_tick,
            actual_tick_error_rad=None if measured is None else measured-expected_tick))
    checks.update(stage7['checks'])
    checks.update(only_authorized_scenario_parameters_changed=not unexpected,
        independent_core_semantics_audit_current=core_hashes,
        executed_control_sources_match_current=executed_hashes,
        enlarged_radius=radius>.02,
        unchanged_linear_reference_speed=abs(radius/period-.02/6.)<1e-14,
        original_center_preserved=bool(alignment) and np.linalg.norm(
            np.asarray(alignment['old_reference_origin_m'])[:2]-old['radius_m']*np.array([1.,0.])-
            np.asarray(alignment['new_reference_origin_m'])[:2]+new['radius_m']*np.array([1.,0.]))<1e-12,
        finite_whole_tool_footprint_inside_table=footprint['minimum_margin_m']>=0.,
        original_configured_budgets=parameters['b_E0_J']==3. and parameters['B_H0_J']==.0042,
        explicit_verified_recovery_policy=parameters['recovery_policy']=='verified_capture',
        onset_phase_equivalence_within_one_fast_tick=len(phase_alignment)==3 and
            all(abs(v['error_rad'])<=2*np.pi/period*.001+1e-10 for v in phase_alignment),
        actual_onset_tick_phase_equivalence=len(phase_alignment)==3 and
            all(v['actual_tick_error_rad'] is not None and abs(v['actual_tick_error_rad'])<=2*np.pi/6.*.001+1e-8 for v in phase_alignment),
        no_unexpected_candidate_failure_dispatch=not any(e['kind']=='candidate_failure' for e in events),
        original_push_gains_and_durations=len(phase_alignment)==3 and all(
            (v['K'],v['D'],v['ramp_s'],v['hold_s'])==
            {'weak':(4.,.5,.1,.4),'medium':(24.,3.,.1,.4),'strong':(40.,5.,.25,.8)}[v['name']]
            for v in phase_alignment),
        complete_phase_alignment_metadata=bool(alignment) and all(k in alignment.get('mapped_onset_offsets_s',{})
            for k in ('weak_start_s','medium_start_s','strong_start_s')))
    checks={k:bool(v) for k,v in checks.items()}
    return dict(schema='stage8-saved-evidence-v1',passed=all(checks.values()),
        checks=checks,first_failed_check=next((k for k,v in checks.items() if not v),None),
        legacy_frozen_equality_gates=legacy,unexpected_config_changes=unexpected,
        native=evidence,stage7_conformance=stage7,footprint=footprint,
        onset_phase_alignment=phase_alignment,
        semantic_source_preservation=semantic,
        invocation=invocation,scope='finite native-sample evidence and independent whole-tool FK geometry; continuous intersample/uncertainty/realtime guarantees deferred')


def whole_tool_margin(q):
    import mujoco
    from .scene import load_model, ArmIndex
    from .stage8_circle import tool_footprint_margin
    model=load_model();data=mujoco.MjData(model);arm=ArmIndex.from_model(model)
    minimum=float('inf');where=None
    for i,value in enumerate(q):
        data.qpos[arm.qpos_adr]=value
        mujoco.mj_kinematics(model,data)
        margins=tool_footprint_margin(model,data)
        m=float(margins.min())
        if m<minimum:minimum=m;where=i
    return dict(minimum_margin_m=minimum,limiting_native_index=where,
        sample_count=len(q),geometry='all physical sphere/cylinder/capsule tool geoms and both visual mesh convex hulls projected onto four actual oriented table edge halfplanes',
        scope='saved native poses; not a continuous intersample bound')


def main(argv=None):
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('--run',type=Path,required=True);p.add_argument('--out',type=Path,required=True)
    a=p.parse_args(argv)
    if a.out.exists():raise FileExistsError(a.out)
    result=audit(a.run)
    a.out.parent.mkdir(parents=True,exist_ok=True)
    a.out.write_text(json.dumps(result,indent=2,allow_nan=False)+'\n')
    print(json.dumps(dict(passed=result['passed'],first_failed_check=result['first_failed_check'],
        checks=len(result['checks']),footprint=result['footprint'])))


if __name__=='__main__':main()
