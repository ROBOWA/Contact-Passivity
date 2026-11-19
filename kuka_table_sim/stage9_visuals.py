"""Exact recorded-pose Stage9 playback and saved-data diagnostic timeline.

python -m kuka_table_sim.stage9_visuals --results RUN --out NEW.mp4 --plot NEW.png
No dynamics or controller simulation is run.  The existing renderer decodes
the complete result and stores timestamp/QA/provenance metadata beside it.
"""
from __future__ import annotations

import argparse
import hashlib
import json
from pathlib import Path

import numpy as np
from PIL import Image,ImageDraw

from . import continuous_demo_visuals as visuals
from .stage9_evidence import field,force_references,read,records


def playback_label(rate):
    if not np.isfinite(rate) or rate<=0:
        raise ValueError('positive finite playback rate required')
    if rate==1.:return ''
    return f"CONTIGUOUS {'SLOW' if rate<1. else 'FAST'} PLAYBACK {rate:g}x"


def current_round_state(run,now):
    """Display actual past gates and payments, never future admission as fact."""
    inputs=read(run.root/'inputs.json',[])
    past=[r for r in inputs if r['time_s']<=now+1e-9]
    active=[r for r in past if now<=r['end_s']+1e-9]
    if active:
        latest=active[-1];label=f"{latest['name']}: known human window ACTIVE"
        quiet=0.
    elif past:
        latest=past[-1];quiet=max(0.,now-latest['end_s'])
        label=f"after {latest['name']}: quiet {quiet:.3f}s"
    else:latest=None;quiet=max(0.,now-run.start);label='nominal circle / awaiting first gated round'
    row=run.tick(now)
    # Runtime independently sampled dwell, when logged, supersedes just the
    # three named pulses (the certified Yield suffix may include another push).
    # Activity labels must use that complete known program too: a secondary
    # window remains active at zero ramp force or zero instantaneous power.
    windows=[(r['time_s'],r['end_s']) for r in inputs]
    for entry in run.root.glob('entry_*.json'):
        program=read(entry,{}).get('actual_program',{})
        for e in program.get('episodes',[]):
            windows.append((e['start'],e['start']+2*e['ramp']+e['hold']))
    known_active=any(lo-1e-10<=now<=hi+1e-10 for lo,hi in windows)
    if known_active and not active:
        label='bounded Yield follow-up: known human window ACTIVE'
    sampled=field(row,'no_contact_duration_s','contact_free_duration_s')
    if sampled is not None:quiet=float(sampled)
    else:
        # These entry records identify the ACTUALLY admitted fixed-policy
        # programs, including continued-push windows absent from inputs.json.
        if known_active:quiet=0.
        else:
            last_end=max((hi for _,hi in windows if hi<now),default=run.start-.00025)
            quiet=max(0.,now-max(run.start,last_end+.00025))
    payments=[r for r in read(run.root/'transfers.json',[]) if r['time_s']<=now+1e-9]
    total=sum(float(r['delta_J']) for r in payments)
    return dict(label=label,quiet_s=quiet,paid_J=total,payments=len(payments),last=latest)


class RoundLayout(visuals.Layout):
    def __init__(self,run,start,end):
        # Correct the old recovery planner's post-step target solely for
        # presentation; no source tick/log is mutated.  Position-only approach
        # and all reference-free modes have a deliberate target gap.
        import copy
        proxy=copy.copy(run);proxy.ticks=[dict(r) for r in run.ticks]
        fd,_,_=force_references(run.root,run.ticks,run.config.get('config',{}))
        for row,value in zip(proxy.ticks,fd):row['force_target_N']=float(value) if np.isfinite(value) else None
        super().__init__(proxy,start,end)

    def _chart(self,title,curves,n):
        cfg=self.run.config.get('config',{})
        if n==3:
            curves=list(curves)+[(np.array([self.start,self.end]),
                np.full(2,float(cfg.get('H_cap_J',.008))*1e3),'#a94b42','cap=target 8')]
        if n==2:
            capacity=float(cfg.get('b_E_cap_J',8.))
            curves=list(curves)+[(np.array([self.start,self.end]),np.full(2,self.run.Emin+capacity),'#a94b42','Ec cap')]
        return super()._chart(title,curves,n)

    def compose(self,*args,**kwargs):
        frame=args[1] if len(args)>1 else kwargs['frame']
        rate=kwargs.get('playback_rate',args[7] if len(args)>7 else 1.)
        image=Image.fromarray(super().compose(*args,**kwargs));d=ImageDraw.Draw(image)
        status=current_round_state(self.run,frame['t']);cfg=self.run.config.get('config',{})
        title='200 mm | Track goal 10.000 N | BH cap / refill target 8.000 mJ'
        if playback_label(rate):title+=' | '+playback_label(rate)
        if not self.run.completed:title+=' | recorded prefix'
        d.rectangle((0,0,1279,40),fill='#f3f6fa');d.text((16,8),title,font=visuals._font(19,True),fill='#233244')
        d.rectangle((10,635,729,688),fill='#f3f6fa')
        d.text((16,639),status['label'],font=visuals._font(13,True),fill='#243344')
        dwell=float(cfg.get('no_contact_dwell_s',.3))
        d.text((16,661),f"Clear dwell {status['quiet_s']:.3f}/{dwell:.3f}s | paid E->H {status['paid_J']*1e3:.3f}mJ / {status['payments']} jumps",font=visuals._font(13),fill='#243344')
        return np.asarray(image)


def plot_diagnostics(results,out):
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    from .continuous_demo_diagnostics import COLORS
    results,out=Path(results),Path(out);run=visuals.RecordedDemo(results)
    a=run.a;tt=run.tt;modes=np.array([r['mode'] for r in run.ticks]);cfg=run.config.get('config',{})
    fd,_,_=force_references(results,run.ticks,cfg)
    raw=np.array([r.get('raw_theta_J',[np.nan,np.nan]) for r in run.ticks],float)
    shaped=np.array([r.get('theta_qp_J',[np.nan,np.nan]) for r in run.ticks],float)
    delta=np.array([visuals.applied_qp_delta(r) for r in run.ticks]);transfers=read(results/'transfers.json',[])
    dt=.00025;time=a['t'];end=a.get('t_end',time)
    fig,axes=plt.subplots(7,1,figsize=(14,16),sharex=True,constrained_layout=True)
    axes[0].plot(time,a['task_force'][:,2],color='#42484e',label='Fn: actual native')
    axes[0].plot(tt,fd,color='#c47c12',label='Fd: active current target');axes[0].axhline(15,color='#b85252',ls=':',label='hard cap 15 N')
    axes[0].set(ylabel='Force [N]')
    axes[1].plot(time,np.linalg.norm(a['human_force'],axis=1),color='#c91e70',label='Known applied |fH|')
    axes[1].set(ylabel='Human [N]')
    axes[2].plot(tt,delta,color='#9e3b68',label='Executed QP |delta tau|max')
    axes[2].axhline(cfg.get('intervention_epsilon_Nm',.01),color='gray',ls=':',label='meaningful correction threshold')
    axes[2].set(ylabel='Correction [Nm]')
    axes[3].plot(end,a['B_H']*1e3,color='#6b4795',label='BH settled')
    axes[3].plot(tt,raw[:,1]*1e3,color='#d67912',label='raw H threshold')
    axes[3].plot(tt,shaped[:,1]*1e3,color='#218c7c',label='shaped H threshold')
    axes[3].axhline(float(cfg.get('H_cap_J',.008))*1e3,color='#a94b42',ls='--',label='cap = refill target 8 mJ');axes[3].axhline(0,color='gray',ls=':');axes[3].set(ylabel='Human bank [mJ]')
    axes[4].plot(end,a['b_E'],color='#1671a5',label='bE settled')
    axes[4].plot(tt,raw[:,0],color='#d67912',label='raw E threshold');axes[4].plot(tt,shaped[:,0],color='#218c7c',label='shaped E threshold')
    axes[4].axhline(0,color='gray',ls=':');axes[4].set(ylabel='Available E [J]')
    axes[5].plot(time,a['P_a'],label='Pa: realized actuator power',color='#1671a5')
    axes[5].plot(time,a['p_H'],label='pH: outgoing human power',color='#c91e70');axes[5].set(ylabel='Power [W]')
    payt=np.r_[run.start,[r['time_s'] for r in transfers],run.end]
    paid=np.r_[0.,np.cumsum([r['delta_J']*1e3 for r in transfers])]
    axes[6].step(payt,np.r_[paid,paid[-1]],where='post',color='#21865e',label='Actual cumulative paid E->H')
    axes[6].set(ylabel='Paid transfer [mJ]',xlabel='Actual simulated time [s]')
    starts=np.r_[0,np.flatnonzero(modes[1:]!=modes[:-1])+1];stops=np.r_[starts[1:],len(tt)]
    for lo,hi in zip(starts,stops):
        right=tt[hi] if hi<len(tt) else run.end
        for ax in axes:ax.axvspan(tt[lo],right,color=COLORS.get(modes[lo],'#dddddd'),alpha=.13,zorder=-10)
        axes[0].text((tt[lo]+right)/2,1.01,str(modes[lo]),ha='center',va='bottom',fontsize=8,transform=axes[0].get_xaxis_transform())
    for episode in read(results/'inputs.json',[]):
        axes[1].axvspan(episode['time_s'],episode['end_s'],color='#c91e70',alpha=.12)
        axes[1].text(episode['time_s'],1.02,episode['name'],transform=axes[1].get_xaxis_transform(),fontsize=9)
    for ax in axes:ax.grid(alpha=.22);ax.legend(loc='upper right',fontsize=8,ncol=3)
    fig.suptitle('Exact 200 mm continuous constant-force run: actual rounds, paid jumps and modes\nNative logs; raw curves, no filtering; inactive modes have no force target')
    out.parent.mkdir(parents=True,exist_ok=True);fig.savefig(out,dpi=140);plt.close(fig)
    meta=dict(results=str(results.resolve()),plot=str(out.resolve()),physical_log_sha256=hashlib.sha256((results/'physical_log.npz').read_bytes()).hexdigest(),
        actual_interval_s=[run.start,run.end],source='saved actual native measurements and exact control timestamps; no resimulation',native_dt_s=dt)
    out.with_suffix('.json').write_text(json.dumps(meta,indent=2)+'\n');return meta


def render(results,out,*,fps=20,start=None,end=None,playback_rate=1.):
    original=visuals.Layout
    try:
        visuals.Layout=RoundLayout
        result=visuals.render_video(results,out,fps=fps,backend='native',start=start,end=end,
            playback_rate=playback_rate)
    finally:visuals.Layout=original
    result['renderer_adapter_source']=dict(path=__file__,sha256=hashlib.sha256(Path(__file__).read_bytes()).hexdigest())
    result['annotation_scope']='saved actual rounds, current Track/Recover force goal, paid E->H total and 8mJ cap; mode/acceptance unchanged'
    result['requested_recorded_interval_s']=[start,end]
    result['playback_annotation']=playback_label(playback_rate) or 'CONTIGUOUS PLAYBACK 1x'
    Path(out).with_suffix('.json').write_text(json.dumps(result,indent=2)+'\n');return result


def main(argv=None):
    p=argparse.ArgumentParser(description=__doc__);p.add_argument('--results',type=Path,required=True)
    p.add_argument('--out',type=Path);p.add_argument('--plot',type=Path);p.add_argument('--fps',type=int,default=20)
    p.add_argument('--start',type=float,help='absolute saved simulation start time; no state reset')
    p.add_argument('--end',type=float,help='absolute saved simulation end time; one contiguous window')
    p.add_argument('--playback-rate',type=float,default=1.,help='simulation seconds per video second; .25 gives explicitly labeled 4x slow playback')
    a=p.parse_args(argv)
    if a.plot:print(json.dumps(plot_diagnostics(a.results,a.plot),sort_keys=True))
    if a.out:print(json.dumps(render(a.results,a.out,fps=a.fps,start=a.start,end=a.end,
        playback_rate=a.playback_rate),sort_keys=True))
    if not a.out and not a.plot:p.error('at least --out or --plot is required')


if __name__=='__main__':main()
