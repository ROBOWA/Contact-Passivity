"""Frozen task-tangent/radial/normal/45deg direct-force supplement.

Directions are WORLD vectors derived once from the declared saved reference
phase. They do not rotate during a pulse; df/dt has no hidden moving-frame
term. Original source,2N profiles, native constraints and common-policy gates
are unchanged. Separate actual cases are named independently of screening.
"""
import argparse
from dataclasses import asdict
import csv
import json
from pathlib import Path
from time import perf_counter

import numpy as np

from .stage10_stress_core import (load_source,screen_case,run_applied_case,
    native_footprint_audit,write)
from .stage10_stress_inputs import StressCase


def fixed_task_directions(phase_rad,orientation_rad=0.):
    if not np.isfinite(phase_rad+orientation_rad):raise ValueError('finite declared reference phase required')
    angle=phase_rad+orientation_rad
    tangent=np.array([-np.sin(angle),np.cos(angle),0.])
    radial=np.array([np.cos(angle),np.sin(angle),0.]);normal=np.array([0.,0.,1.])
    directions=dict(tangent_plus=tangent,tangent_minus=-tangent,radial_plus=radial,
        radial_minus=-radial,normal_plus=normal,normal_minus=-normal,
        oblique45=(-tangent+radial)/np.sqrt(2.))
    return directions,dict(reference_phase_rad=float(phase_rad),orientation_rad=float(orientation_rad),
        tangent_world=tangent,radial_world=radial,normal_world=normal,
        basis_radial_tangent_normal=np.column_stack([radial,tangent,normal]),
        direction_definition='fixed world vectors at saved last-computed reference phase; frozen during pulse, not moving task-frame forces')


def projections(folder,basis,applied):
    path=Path(folder)/('physical_log.npz' if applied else 'open_trace.npz')
    with np.load(path) as z:
        if 'human_force' not in z:return dict(samples=0)
        force=z['human_force'];velocity=z['human_velocity'] if applied else z['human_v']
        t=z['t'];phase=None
    axes=np.column_stack([basis['tangent_world'],basis['radial_world'],basis['normal_world']])
    f=force@axes;v=velocity@axes
    return dict(samples=len(t),projection_order=['tangent','radial','normal'],
        force_component_min_N=f.min(axis=0) if len(f) else None,
        force_component_max_N=f.max(axis=0) if len(f) else None,
        point_velocity_component_min_m_s=v.min(axis=0) if len(v) else None,
        point_velocity_component_max_m_s=v.max(axis=0) if len(v) else None,
        signed_outgoing_work_J=float(-np.einsum('ij,ij->i',force,velocity).sum()*.00025),
        scope='actual native vector projections on the explicitly frozen initial basis')


def run(source_manifest,out):
    source_manifest,out=Path(source_manifest),Path(out);out.mkdir(parents=True,exist_ok=False);began=perf_counter()
    source=json.loads(source_manifest.read_text())['sources'][0]
    directions,basis=fixed_task_directions(source['circle_phase_rad'],source['circle']['orientation_rad'])
    sim=load_source(source)
    if not np.allclose(sim.controller.normal,basis['normal_world'],rtol=0,atol=1e-12):
        raise ValueError('this declared XY task-frame adapter requires the original horizontal table normal')
    screens=[];actual=[]
    write(out/'configuration.json',dict(source_record=source,basis=basis,
        native_input_profile=dict(onset_delay_s=.02,ramp_s=.05,hold_s=.10,release_s=.05,observation_s=.24),
        directions_world=directions,not_rotating_during_pulse=True))
    for name,direction in directions.items():
        case=StressCase('screen_'+name+'_2N',direction_name=name,direction=tuple(direction),magnitude_N=2.)
        folder=out/'screen'/case.case_id
        result=screen_case(source,case,folder)
        result['frozen_task_basis']=basis;result['actual_frozen_projections']=projections(folder,basis,False)
        result['footprint_audit']=native_footprint_audit(source,folder/'open_trace.npz')
        write(folder/'summary.json',result);screens.append(result);write(out/'screens.json',screens)
        print('DIRECTION_SCREEN',name,result['open_complete'],result['backup']['feasible'],result['first_violation'],flush=True)
    for name,magnitude in (('oblique45',.2),('oblique45',2.),('tangent_plus',2.),('radial_plus',2.)):
        case=StressCase('actual_'+name+f'_{magnitude:g}N',direction_name=name,
            direction=tuple(directions[name]),magnitude_N=magnitude)
        folder=out/'applied'/case.case_id
        result=run_applied_case(source,case,folder)
        result['frozen_task_basis']=basis;result['actual_frozen_projections']=projections(folder,basis,True)
        result['footprint_audit']=native_footprint_audit(source,folder/'physical_log.npz')
        write(folder/'summary.json',result);actual.append(result);write(out/'cases.json',actual)
        print('DIRECTION_APPLIED',case.case_id,result['regime'],result['metrics']['native_rows'],flush=True)
    with (out/'directions.csv').open('w',newline='') as f:
        cols=['evidence_kind','case_id','direction','magnitude_N','open_complete','backup_feasible','regime',
            'native_rows','QP_ticks_over_01Nm','min_BH_J','first_failure'];writer=csv.DictWriter(f,fieldnames=cols);writer.writeheader()
        for row in screens:
            writer.writerow(dict(evidence_kind='unfiltered_screen_plus_separate_backup',case_id=row['case_id'],
                direction=row['case']['direction_name'],magnitude_N=2.,open_complete=row['open_complete'],
                backup_feasible=row['backup']['feasible'],native_rows=row['actual_native_samples'],
                min_BH_J=row['minimum_balances_J'][1],first_failure=json.dumps(row['first_violation'])))
        for row in actual:
            writer.writerow(dict(evidence_kind='actual_supervisor',case_id=row['case_id'],
                direction=row['case']['direction_name'],magnitude_N=row['magnitude_N'],regime=row['regime'],
                native_rows=row['metrics']['native_rows'],QP_ticks_over_01Nm=row['metrics']['applied_QP_steps_over_01Nm'],
                min_BH_J=row['metrics']['min_BH_J'],first_failure=json.dumps(row['first_failure'])))
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    fig,axes=plt.subplots(1,2,figsize=(12,5))
    labels=list(directions);values=[2 if r['open_complete'] and r['backup']['feasible'] else 1 if r['open_complete'] else 0 for r in screens]
    axes[0].barh(labels,values,color=['#489982' if v==2 else '#d8ad53' if v==1 else '#b84b43' for v in values])
    axes[0].set_xticks([0,1,2],['open fail','open only','open + backup']);axes[0].set_title('2N native unfiltered SCREEN')
    axes[1].barh([r['case_id'] for r in actual],[r['metrics']['applied_QP_steps_over_01Nm'] for r in actual],color='#5a6ea0')
    axes[1].set_xlabel('Actual Track ticks |QP correction| > .01Nm');axes[1].set_title('Separate actual supervisor fixtures')
    fig.suptitle('Fixed world directions from task phase; finite selected cases')
    fig.tight_layout();fig.savefig(out/'task_direction_supplement.png',dpi=160);plt.close(fig)
    summary=dict(screen_cases=len(screens),open_complete=sum(r['open_complete'] for r in screens),
        open_and_backup=sum(r['open_complete'] and r['backup']['feasible'] for r in screens),
        applied_cases=len(actual),actual_Track_completed=sum(r['track_completed'] for r in actual),
        verified_candidate_failure_fallbacks=sum(r['candidate_failure_fallback'] for r in actual),
        all_actual_native_checks_pass=all(all(r['checks'].values()) for r in actual),
        actual_native_rows=sum(r['metrics']['native_rows'] for r in actual),basis=basis,
        source_manifest=str(source_manifest),wall_seconds=perf_counter()-began,
        scope='fixed initial task-basis directions in world coordinates, not moving directions; screening and actual supervisor outcomes are independent finite evidence')
    write(out/'summary.json',summary);return summary


def main(argv=None):
    p=argparse.ArgumentParser(description=__doc__);p.add_argument('--sources',type=Path,required=True)
    p.add_argument('--out',type=Path,required=True);a=p.parse_args(argv)
    r=run(a.sources,a.out);print(json.dumps({k:v for k,v in r.items() if k!='basis'}),flush=True)


if __name__=='__main__':main()
