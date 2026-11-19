"""Actual matched planar input, with/without the legacy Track force floor.

Saved-data display only. Limit policy is the treatment; subsequent motion and
realized hand forces can differ. No simulation, smoothing or force editing.
"""
import argparse,json
from pathlib import Path
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
import numpy as np
from kuka_table_sim.stage12_evidence import actual_qp,sha


def main():
    p=argparse.ArgumentParser(description=__doc__);p.add_argument('--root',required=True,type=Path);p.add_argument('--out',required=True,type=Path);a=p.parse_args()
    colors=['#227caa','#b45d75'];fig,axes=plt.subplots(5,1,figsize=(12,12),sharex=True,constrained_layout=True)
    cases=[]
    for name,label,color in zip(['prior120_no_floor','prior120_floor6'],['Track lower OFF','Legacy Track lower6N'],colors):
        root=a.root/name;ticks=json.loads((root/'ticks.json').read_text());events=json.loads((root/'events.json').read_text());tt=np.asarray([r['t_s'] for r in ticks])
        with np.load(root/'physical_log.npz') as raw:z={k:raw[k].copy() for k in ('t','t_end','task_force','human_force','B_H','p_H','tau_a')}
        native=z['t'];end=z['t_end'];rawH=np.asarray([r['raw_theta_J'][1] for r in ticks]);delta,_,_=actual_qp(ticks,z['tau_a'])
        axes[0].plot(native,z['task_force'][:,2],color=color,label=label)
        axes[1].plot(native,np.linalg.norm(z['human_force'],axis=1),color=color,label=label)
        axes[2].plot(end,z['B_H']*1e3,color=color,label=label+' actualBH');axes[2].step(tt,rawH*1e3,where='post',color=color,ls='--',label=label+' rawHswitch')
        axes[3].step(tt,delta,where='post',color=color,label=label)
        axes[4].plot(end,np.cumsum(z['p_H']*.00025)*1e3,color=color,label=label)
        fallback=next(e for e in events if e['kind']=='candidate_failure');stop=float(fallback['time'])
        for ax in axes:ax.axvline(stop,color=color,ls=':',alpha=.7)
        axes[0].text(stop,11.1,f'{label}\nactual fallback {stop:.3f}s',color=color,ha='center',fontsize=8)
        cases.append(dict(name=name,actual_fallback_time_s=stop,sources={f:sha(root/f) for f in ('physical_log.npz','ticks.json','events.json','inputs.json','initial.npz')}))
    axes[0].axhline(10.,color='#d69922',ls='--',label='Nominal Track goal10N');axes[0].axhline(6.,color='#888888',ls=':',label='Legacy6N: enabled ONLY in pink case');axes[0].axhline(.001,color='#aaaaaa',ls=':',label='Positive-contact readout Fn>.001N');axes[0].set(ylabel='Native Fn [N]',ylim=(-.4,13.))
    axes[1].set(ylabel='Human |F| [N]');axes[2].axhline(0,color='#999999');axes[2].set(ylabel='BH / rawH [mJ]');axes[3].set(ylabel='Applied QP [Nm]');axes[4].axhline(0,color='#999999');axes[4].set(ylabel='Signed WH [mJ]',xlabel='Actual native simulation time [s]')
    for ax in axes:ax.grid(alpha=.2);ax.legend(loc='best',fontsize=8,ncol=2);ax.set_xlim(60.879,62.481)
    fig.suptitle('Matched actual planar input: removing6N permits a different physical/QP trajectory\nIdentical physical/controller/bank initial state + input law; no H guard in either case; raw unsmoothed data')
    a.out.parent.mkdir(parents=True,exist_ok=True);fig.savefig(a.out,dpi=145);plt.close(fig)
    metadata=dict(path=str(a.out.resolve()),bytes=a.out.stat().st_size,sha256=sha(a.out),cases=cases,
        proof=str((a.root/'prior120_floor_comparison.json').resolve()),reader=str(Path(__file__).resolve()),reader_sha256=sha(__file__),
        scope='Matched archived actual trials; controller limit policy differs. Reference-domain fallback in OFF case is separate from solved-candidate6N verifier rejection in legacy case. Neither is H guard.')
    a.out.with_suffix('.json').write_text(json.dumps(metadata,indent=2)+'\n');print(json.dumps(metadata))


if __name__=='__main__':main()
