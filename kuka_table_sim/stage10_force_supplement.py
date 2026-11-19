"""Matched applied5/8N direct-force supplement to the native screening grid."""
import argparse
import csv
import json
from pathlib import Path
from time import perf_counter

import numpy as np

from .stage10_stress_inputs import StressCase
from .stage10_stress_core import run_applied_case,native_footprint_audit,write


def run(source_manifest,out):
    out=Path(out);out.mkdir(parents=True,exist_ok=False);began=perf_counter()
    records=json.loads(Path(source_manifest).read_text())['sources'];rows=[]
    for magnitude in (5.,8.):
        case=StressCase(f'opposing_forearm_{magnitude:g}N',magnitude_N=magnitude)
        folder=out/case.case_id
        result=run_applied_case(records[0],case,folder)
        result['footprint_audit']=native_footprint_audit(records[0],folder/'physical_log.npz')
        write(folder/'summary.json',result);rows.append(result)
        write(out/'cases.json',rows)
        print('APPLIED',case.case_id,result['regime'],'native',result['metrics']['native_rows'],
            'QP',result['metrics']['applied_QP_steps_over_01Nm'],'first',result['first_failure'],flush=True)
    cols=['case_id','regime','outcome','track_completed','QP_ticks_over_01Nm','QP_peak_Nm',
        'actual_force_peak_N','min_bE_J','min_BH_J','physical_horizon_s']
    with (out/'cases.csv').open('w',newline='') as f:
        writer=csv.DictWriter(f,fieldnames=cols);writer.writeheader()
        for row in rows:
            m=row['metrics'];writer.writerow(dict(case_id=row['case_id'],regime=row['regime'],
                outcome=row['outcome'],track_completed=row['track_completed'],
                QP_ticks_over_01Nm=m['applied_QP_steps_over_01Nm'],QP_peak_Nm=m['max_delta_tau_Nm'],
                actual_force_peak_N=m['human_force_peak_N'],min_bE_J=m['min_bE_J'],min_BH_J=m['min_BH_J'],
                physical_horizon_s=m['physical_horizon_s']))
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    fig,axes=plt.subplots(2,2,figsize=(11,7),sharex='col')
    for col,row in enumerate(rows):
        folder=out/row['case_id']
        with np.load(folder/'physical_log.npz') as z:
            t=z['t']-z['t'][0];force=np.linalg.norm(z['human_force'],axis=1);bh=z['B_H']*1000;fn=z['task_force'][:,2]
        axes[0,col].plot(t,force,label='actual |fH|');axes[0,col].plot(t,fn,label='native Fn')
        axes[0,col].set_title(row['case_id']+' / '+row['regime']);axes[0,col].set_ylabel('Force [N]');axes[0,col].legend()
        axes[1,col].plot(t,bh,label='actual BH');axes[1,col].axhline(0,color='k',lw=.7)
        axes[1,col].set_ylabel('BH [mJ]');axes[1,col].set_xlabel('Actual simulated elapsed time [s]')
        for ax in axes[:,col]:ax.grid(alpha=.2)
    fig.suptitle('Actual protected supervisor responses; rejected proposed force/torque paths are not applied')
    fig.tight_layout();fig.savefig(out/'applied_force_supplement.png',dpi=160);plt.close(fig)
    summary=dict(cases=len(rows),all_actual_checks_pass=all(all(r['checks'].values()) for r in rows),
        source_manifest=str(source_manifest),case_ids=[r['case_id'] for r in rows],
        native_rows=sum(r['metrics']['native_rows'] for r in rows),
        regimes={r['case_id']:r['regime'] for r in rows},wall_seconds=perf_counter()-began,
        scope='matched original source, direct +Y forearm window .02s delay/.05ramp/.1hold/.05release; only declared magnitude differs; finite actual supervisor evidence')
    write(out/'summary.json',summary);return summary


def main(argv=None):
    p=argparse.ArgumentParser(description=__doc__);p.add_argument('--sources',type=Path,required=True)
    p.add_argument('--out',type=Path,required=True);a=p.parse_args(argv);print(json.dumps(run(a.sources,a.out)),flush=True)


if __name__=='__main__':main()
