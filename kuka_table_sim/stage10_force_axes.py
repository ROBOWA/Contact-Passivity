"""Executable finite force/direction/location/headroom stress study.

Grid rows are native UNFILTERED screens plus independent hypothetical common
backups. A separate named subset runs actual QP/supervisor/verified-continuation
dispatch. Neither finite passing cells nor a restricted backup-family failure
is a uniform envelope or a proof of physical impossibility.
"""
import argparse
from dataclasses import asdict
import csv
import hashlib
import json
from pathlib import Path
import shutil
import subprocess
from time import perf_counter

import numpy as np

from .stage10_stress_core import (prepare_sources,screen_case,run_applied_case,
    diagnose_screen_failure,native_footprint_audit,write,stress_config)
from .stage10_stress_inputs import StressCase,force_grid,WORLD_DIRECTIONS


def applied_cases():
    result=[StressCase('nominal_fullH',magnitude_N=0.,track_s=.04),
        StressCase('weak_forearm_0p2N',magnitude_N=.2),
        StressCase('opposing_forearm_2N',magnitude_N=2.),
        StressCase('assist_forearm_minusY_2N',direction_name='minusY',direction=(0.,-1.,0.),magnitude_N=2.),
        StressCase('transverse_forearm_plusX_2N',direction_name='plusX',direction=(1.,0.,0.),magnitude_N=2.)]
    for site in ('tool_tcp','intermediate','proximal'):
        result.append(StressCase('same_world_'+site+'_plusY_2N',site=site,magnitude_N=2.))
    for variant in ('H_above','H_below','E_above','E_below','both_above','both_below','H_zero'):
        result.append(StressCase('headroom_'+variant,magnitude_N=0. if variant!='H_zero' else 2.,
            budget_variant=variant,track_s=.04))
    result.append(StressCase('unsupported_tool_100N',site='tool_tcp',direction_name='minusZ',
        direction=(0.,0.,-1.),magnitude_N=100.))
    return result


def plots(out,screens,applied):
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    from matplotlib.colors import ListedColormap
    labels=sorted({(x['case']['phase_index'],x['case']['site'],x['case']['direction_name']) for x in screens})
    levels=sorted({x['case']['magnitude_N'] for x in screens})
    z=np.full((len(labels),len(levels)),np.nan)
    for row in screens:
        case=row['case'];i=labels.index((case['phase_index'],case['site'],case['direction_name']));j=levels.index(case['magnitude_N'])
        z[i,j]=(2 if row['backup']['feasible'] else 1) if row['open_complete'] else 0
    fig,ax=plt.subplots(figsize=(11,max(5,len(labels)*.24)))
    cmap=ListedColormap(['#bd493f','#e3b75c','#4b9987']);cmap.set_bad('#eeeeee')
    im=ax.imshow(z,aspect='auto',vmin=-.5,vmax=2.5,cmap=cmap)
    ax.set_xticks(range(len(levels)),[f'{v:g}' for v in levels]);ax.set_xlabel('Declared peak direct force [N]')
    ax.set_yticks(range(len(labels)),[f'p{p} / {site} / {direction}' for p,site,direction in labels],fontsize=8)
    ax.set_title('Finite native nominal SCREEN + separate hypothetical backup\nred: nominal first-prefix failure; amber: nominal only; green: both; grey: untested')
    fig.colorbar(im,ax=ax,ticks=[0,1,2],label='0 open fail / 1 open only / 2 open + backup')
    fig.tight_layout();fig.savefig(out/'screen_grid.png',dpi=150);plt.close(fig)
    if applied:
        fig,axes=plt.subplots(3,1,figsize=(13,9),sharex=True)
        x=np.arange(len(applied));names=[r['case_id'] for r in applied]
        axes[0].bar(x,[r['metrics']['applied_QP_steps_over_01Nm'] for r in applied],color='#466da6')
        axes[0].set_ylabel('Actual Track ticks\n|QP correction| > .01 Nm')
        axes[1].bar(x,[r['metrics']['min_BH_J']*1000 for r in applied],color='#318c77')
        axes[1].set_ylabel('Minimum BH [mJ]')
        axes[2].bar(x,[r['metrics']['physical_horizon_s'] for r in applied],color='#9865a4')
        axes[2].set_ylabel('Actual horizon [s]');axes[2].set_xticks(x,names,rotation=60,ha='right',fontsize=8)
        for ax in axes:ax.grid(axis='y',alpha=.2)
        fig.suptitle('Separate actual supervisor fixtures; protected fallback is not Track completion')
        fig.tight_layout();fig.savefig(out/'applied_subset.png',dpi=150);plt.close(fig)


def write_csv(out,screens,applied):
    cols=['case_id','phase_index','site','direction','magnitude_N','orientation','open_complete',
        'open_horizon_s','first_failure','backup_feasible','backup_first_failure','min_bE_J','min_BH_J',
        'force_peak_actual_N','power_crosscheck_W','ledger_error_J','phaseI_hard_feasible','phaseI_groups']
    with (out/'screen_grid.csv').open('w',newline='') as file:
        w=csv.DictWriter(file,fieldnames=cols);w.writeheader()
        for r in screens:
            case=r['case'];d=r.get('hard_diagnostic') or {}
            w.writerow(dict(case_id=r['case_id'],phase_index=case['phase_index'],site=case['site'],
                direction=case['direction_name'],magnitude_N=case['magnitude_N'],orientation=r['orientation_class'],
                open_complete=r['open_complete'],open_horizon_s=r['actual_native_prefix_s'],
                first_failure=json.dumps(r['first_violation']),backup_feasible=r['backup']['feasible'],
                backup_first_failure=json.dumps(r['backup']['first_failure']),
                min_bE_J=r['minimum_balances_J'][0],min_BH_J=r['minimum_balances_J'][1],
                force_peak_actual_N=r['maximum_human_force_N'],power_crosscheck_W=r['max_power_crosscheck_error_W'],
                ledger_error_J=max(abs(v) for v in r['ledger_closure_J']),
                phaseI_hard_feasible=d.get('hard_affine_feasible'),phaseI_groups=json.dumps(d.get('conflict_groups'))))
    cols=['case_id','regime','outcome','track_completed','final_mode','native_rows','QP_ticks_over_01Nm',
        'QP_peak_Nm','min_bE_J','min_BH_J','Fn_RMS_N','Fn_peak_N','horizon_s','first_failure']
    with (out/'applied_subset.csv').open('w',newline='') as file:
        w=csv.DictWriter(file,fieldnames=cols);w.writeheader()
        for r in applied:
            m=r['metrics'];w.writerow(dict(case_id=r['case_id'],regime=r['regime'],outcome=r['outcome'],
                track_completed=r['track_completed'],final_mode=r['final_mode'],native_rows=m['native_rows'],
                QP_ticks_over_01Nm=m['applied_QP_steps_over_01Nm'],QP_peak_Nm=m['max_delta_tau_Nm'],
                min_bE_J=m['min_bE_J'],min_BH_J=m['min_BH_J'],Fn_RMS_N=m.get('track_force_RMS_N'),
                Fn_peak_N=m.get('Fn_max_N'),horizon_s=m['physical_horizon_s'],first_failure=json.dumps(r['first_failure'])))


def run(out,source_manifest=None,*,probe=False,skip_applied=False):
    out=Path(out);out.mkdir(parents=True,exist_ok=False);began=perf_counter()
    sources=(json.loads(Path(source_manifest).read_text())['sources'] if source_manifest else prepare_sources(out/'sources'))
    config=stress_config();cases=force_grid()
    if probe:cases=[c for c in cases if c.case_id in {'magnitude_forearm_plusY_2N','magnitude_forearm_plusY_8N',
        'direction_forearm_plusZ_8N','physical_overload_tool_minusZ_100N','physical_overload_tool_minusZ_500N'}]
    source_dir=out/'executed_sources';source_dir.mkdir()
    hashes={}
    for name in ('stage10_stress_core.py','stage10_stress_inputs.py','stage10_force_axes.py',
                 'stage9_candidate.py','stage5_wrench.py','stage5_applied.py'):
        path=Path(__file__).with_name(name);shutil.copyfile(path,source_dir/name)
        hashes[name]=hashlib.sha256(path.read_bytes()).hexdigest()
    write(out/'configuration.json',dict(config=asdict(config),sources=sources,cases=[asdict(c) for c in cases],
        source_head=subprocess.check_output(['git','rev-parse','HEAD'],text=True).strip(),source_sha256=hashes,
        scope='finite deterministic direct-force grid and independent actual subset; not a uniform envelope'))
    screens=[];applied=[];diagnosed_budget=False
    for index,case in enumerate(cases):
        folder=out/'screen'/case.case_id
        result=screen_case(sources[case.phase_index],case,folder,config)
        if result['first_violation'] and (case.magnitude_N>=100 or not diagnosed_budget):
            try:result['hard_diagnostic']=diagnose_screen_failure(sources[case.phase_index],case,folder,config)
            except Exception as exc:result['hard_diagnostic']=dict(error=type(exc).__name__+': '+str(exc))
            if result['first_violation']['kind'] in ('human_floor','controller_floor'):diagnosed_budget=True
        result['footprint_audit']=native_footprint_audit(sources[case.phase_index],folder/'open_trace.npz')
        write(folder/'summary.json',result);screens.append(result)
        write(out/'screen_grid.json',screens)
        write(out/'checkpoint.json',dict(stage='screens',completed=index+1,total=len(cases),last=case.case_id))
        print('SCREEN',case.case_id,'open',result['open_complete'],'backup',result['backup']['feasible'],
            'first',result['first_violation'],flush=True)
    if not skip_applied:
        chosen=applied_cases()
        if probe:chosen=[c for c in chosen if c.case_id in ('nominal_fullH','weak_forearm_0p2N','opposing_forearm_2N','headroom_H_below')]
        for index,case in enumerate(chosen):
            folder=out/'applied'/case.case_id
            result=run_applied_case(sources[case.phase_index],case,folder,config)
            result['footprint_audit']=native_footprint_audit(sources[case.phase_index],folder/'physical_log.npz')
            write(folder/'summary.json',result);applied.append(result)
            write(out/'applied_grid.json',applied)
            write(out/'checkpoint.json',dict(stage='applied',completed=index+1,total=len(chosen),last=case.case_id))
            print('APPLIED',case.case_id,result['regime'],result['metrics']['native_rows'],
                'QP',result['metrics']['applied_QP_steps_over_01Nm'],'first',result['first_failure'],flush=True)
    write_csv(out,screens,applied);plots(out,screens,applied)
    summary=dict(base_commit='3d38cc1',screens=len(screens),
        open_complete=sum(r['open_complete'] for r in screens),
        open_and_backup=sum(r['open_complete'] and r['backup']['feasible'] for r in screens),
        open_first_failures=sum(not r['open_complete'] for r in screens),
        applied_cases=len(applied),actual_Track_completed=sum(r['track_completed'] for r in applied),
        protected_fallback_cases=sum(r['candidate_failure_fallback'] for r in applied),
        unsupported_initial_cases=sum(r['regime']=='unsupported_initial_common_backup' for r in applied),
        all_applied_native_checks_pass=all(all(r['checks'].values()) for r in applied if r['metrics']['native_rows']),
        actual_native_rows=sum(r['metrics']['native_rows'] for r in applied),wall_seconds=perf_counter()-began,
        source_records=sources,
        limitations=['Finite selected grid, not a uniform theorem or hardware envelope.',
            'Screened nominal failures are not failures of an applied supervisor.',
            'Initial backup rejection proves only inability to verify the selected known-input policy family.',
            'A simulated scenario halt cannot deny an actual external human force on hardware.',
            'Native dissipation credit remains zero; no continuous/intersample/realtime guarantee.'])
    write(out/'summary.json',summary);return summary


def main(argv=None):
    p=argparse.ArgumentParser(description=__doc__);p.add_argument('--out',type=Path,required=True)
    p.add_argument('--sources',type=Path);p.add_argument('--probe',action='store_true');p.add_argument('--skip-applied',action='store_true')
    a=p.parse_args(argv);r=run(a.out,a.sources,probe=a.probe,skip_applied=a.skip_applied)
    print(json.dumps({k:v for k,v in r.items() if k!='source_records'}),flush=True)


if __name__=='__main__':main()
