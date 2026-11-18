"""Read-only diagnostics for a saved continuous-demo run or failed prefix.

    python -m kuka_table_sim.continuous_demo_diagnostics --results RUN --outdir NEW

Creates diagnostics.png and diagnostics.json. Native pose/velocity kinematics
come from saved q/qvel only (mj_kinematics, mj_comPos, mj_jacSite); no simulation,
controller, dynamics prediction, tuning, or report acceptance is performed.
"""
from __future__ import annotations

import argparse
from collections import Counter
import hashlib
import json
from pathlib import Path

import numpy as np

from .continuous_demo_visuals import applied_qp_delta


COLORS = dict(Track="#77ab8a", Recover="#ddba67", Brake="#d78d6e",
              Yield="#9eb2c8", TerminalYield="#b0a0c5", Halted="#d17e83")


def read_json(path, default):
    return json.loads(path.read_text()) if path.is_file() else default


def vec(value, size=2):
    if value is None:return np.full(size, np.nan)
    out=np.asarray(value,float)
    return out if out.shape==(size,) else np.full(size,np.nan)


def native_tick_indices(t, ticks, clock_tolerance_s=1e-9):
    times=np.asarray([r["t_s"] for r in ticks],float)
    if not len(times):raise ValueError("saved actual fast-tick rows required")
    if np.any(np.diff(times)<=0):raise ValueError("fast-tick timestamps must increase")
    return np.clip(np.searchsorted(times,np.asarray(t)+clock_tolerance_s,side="right")-1,0,len(times)-1)


def cycle_slopes(t, phase, Ec, eligible, period_s, *, tolerance_rate=1e-3):
    """Full observed 2pi cycles on contiguous steady nominal samples only.

    Start/stop are actual recorded samples, not interpolated ledger values.
    Startup phase-rate ramps, human contact, QP intervention and mode changes
    are excluded through eligibility/rate checks. Incomplete spans are explicit.
    """
    t,phase,Ec=np.asarray(t,float),np.asarray(phase,float),np.asarray(Ec,float)
    good=np.asarray(eligible,bool).copy()
    if len(t)<2:return dict(cycles=[],incomplete_spans=[],selection="insufficient samples")
    dt=np.diff(t);rate=np.diff(phase)/dt;omega=2*np.pi/period_s
    steady=np.isfinite(rate)&(abs(rate-omega)<=tolerance_rate)&(dt>0)
    edges=good[:-1]&good[1:]&steady
    indices=np.flatnonzero(edges)
    groups=np.split(indices,np.flatnonzero(np.diff(indices)>1)+1)
    cycles=[];spans=[]
    for group in groups:
        if not len(group):continue
        start=int(group[0]);end=int(group[-1]+1);cursor=start
        while cursor<end:
            target=phase[cursor]+2*np.pi
            crossed=np.flatnonzero(phase[cursor+1:end+1]>=target-1e-10)
            if not len(crossed):break
            last=int(cursor+1+crossed[0]);duration=float(t[last]-t[cursor])
            delta=float(Ec[last]-Ec[cursor])
            cycles.append(dict(t_start_s=float(t[cursor]),t_end_s=float(t[last]),duration_s=duration,
                phase_advance_rad=float(phase[last]-phase[cursor]),delta_Ec_J=delta,slope_J_s=delta/duration))
            cursor=last
        if cursor<end:
            duration=float(t[end]-t[cursor])
            spans.append(dict(t_start_s=float(t[cursor]),t_end_s=float(t[end]),duration_s=duration,
                phase_advance_rad=float(phase[end]-phase[cursor]),complete_cycle=False,
                delta_Ec_J=float(Ec[end]-Ec[cursor]),
                partial_secant_J_s=float((Ec[end]-Ec[cursor])/duration) if duration>0 else None))
    return dict(cycles=cycles,incomplete_spans=spans,
        selection="contiguous Track, no applied human force, no QP correction, no pending command, valid native prefix, no active controller upper spill; phase rate near nominal; excludes phase-ramp and upper-cap startup intervals",
        phase_rate_tolerance_rad_s=tolerance_rate,
        boundary_sampling="actual samples at first 2pi crossing; no energy interpolation",
        mean_complete_cycle_slope_J_s=float(np.mean([c['slope_J_s'] for c in cycles])) if cycles else None)


def derive_tcp(a):
    import mujoco
    from .scene import load_model,ArmIndex
    model=load_model();arm=ArmIndex.from_model(model);data=mujoco.MjData(model)
    tcp=model.site("tcp").id;jac=np.zeros((3,model.nv))
    x=np.empty((len(a['t']),3));v=np.empty_like(x)
    for i,(q,qd) in enumerate(zip(a['q'],a['qvel'])):
        data.qpos[arm.qpos_adr]=q;data.qvel[arm.dof_adr]=qd
        mujoco.mj_kinematics(model,data);mujoco.mj_comPos(model,data)
        mujoco.mj_jacSite(model,data,jac,None,tcp)
        x[i]=data.site_xpos[tcp];v[i]=jac@data.qvel
    return x,v,arm.torque_limit.copy()


def _max_finite(a):
    a=np.asarray(a,float);a=a[np.isfinite(a)]
    return float(a.max()) if len(a) else None


def proposal_failures(attempts):
    """Actual fallback-triggering proposal failures, excluding queue shortening."""
    result=[]
    for item in attempts:
        if item.get('reason')!='proposal_rejected_stored_fallback':continue
        detail=item.get('detail',{});qp=detail.get('qp',{});diag=qp.get('diagnostics',{})
        result.append(dict(actual_admission_time_s=item.get('time_s'),
            rejected_predicted_time_s=detail.get('time_s'),dispatch_reason=item.get('reason'),
            prediction_stage=detail.get('stage'),reason=detail.get('reason'),
            solver_status=qp.get('status'),level1_soft_cost=diag.get('level1_optimum'),
            level2_termination=diag.get('level2_status'),level2_iterations=diag.get('level2_iterations'),
            distinction='not an applied intervention; soft slack is not hard infeasibility; solver failure is not a feasibility proof'))
    return result


def analyze(a,ticks,summary,config,transfers,*,tcp=None,velocity=None,torque_limits=None):
    t=np.asarray(a['t']);end=np.asarray(a['t_end']);dt=end-t
    tt=np.asarray([r['t_s'] for r in ticks]);maptick=native_tick_indices(t,ticks)
    modes=np.array([r['mode'] for r in ticks]);native_modes=modes[maptick]
    Efloor=float(np.median(a['E_c']-a['b_E']))
    ticknative=np.clip(np.searchsorted(t,tt-1e-9,side='left'),0,len(t)-1)
    qp=np.array([applied_qp_delta(r) for r in ticks])
    human=np.linalg.norm(a['human_force'],axis=1)
    eligible=(modes=='Track')&(human[ticknative]==0)&np.isfinite(qp)&(qp<=1e-8)
    eligible&=np.array([not r.get('pending_command',False) and r.get('native_prefix_valid') is True for r in ticks])
    spill_per_tick=np.bincount(maptick,weights=a['spill_E_J'],minlength=len(ticks))
    eligible&=spill_per_tick==0.
    phase=np.asarray([r.get('phase',np.nan) for r in ticks],float)
    period=float(config.get('circle',{}).get('period_s',6.))
    nominal=cycle_slopes(tt,phase,a['E_c_start'][ticknative],eligible,period)
    spilled=np.flatnonzero(a['spill_E_J']>0.)
    nominal['upper_spill_startup']=dict(excluded_fast_ticks=int((spill_per_tick>0).sum()),
        total_controller_spill_J=float(a['spill_E_J'].sum()),
        first_spill_s=float(t[spilled[0]]) if len(spilled) else None,
        last_spill_s=float(t[spilled[-1]]) if len(spilled) else None,
        note='upper-cap energy loss is retained in work/segment tables, not relabeled as actuator drain or dissipation')
    segments=[];starts=np.r_[0,np.flatnonzero(native_modes[1:]!=native_modes[:-1])+1]
    ends=np.r_[starts[1:],len(t)]
    for lo,hi in zip(starts,ends):
        sl=slice(lo,hi);w=dt[sl];fn=a['task_force'][sl,2];mode=native_modes[lo]
        qsel=(tt>=t[lo]-1e-9)&(tt<end[hi-1]-1e-9)
        segments.append(dict(mode=str(mode),t_start_s=float(t[lo]),t_end_s=float(end[hi-1]),
            duration_s=float(w.sum()),Fn_range_N=[float(fn.min()),float(fn.max())],
            table_zero_force_s=float(w[fn<=1e-12].sum()),
            actuator_work_J=float(np.sum(a['P_a'][sl]*w)),human_net_debit_J=float(np.sum(a['p_H'][sl]*w)),
            positive_human_work_J=float(np.sum(np.maximum(a['p_H'][sl],0)*w)),
            dissipation_credit_J=[float(np.sum(a[k][sl]*w)) for k in ['c_T','c_R']],
            spill_J=[float(a[k][sl].sum()) for k in ['spill_E_J','spill_H_J']],
            initial_balances_J=[float(a['E_c_start'][lo]-Efloor),float(a['B_H_start'][lo])],
            final_balances_J=[float(a['b_E'][hi-1]),float(a['B_H'][hi-1])],
            minimum_balances_J=[float(a['b_E'][sl].min()),float(a['B_H'][sl].min())],
            maximum_applied_QP_correction_Nm=_max_finite(qp[qsel]),
            max_positive_pH_W=float(max(0.,a['p_H'][sl].max()))))
    sigma=np.asarray([vec(r.get('qp_slack',r.get('qp',{}).get('slack'))) for r in ticks])
    normalized=[]
    for r,s in zip(ticks,sigma):
        cost=r.get('qp',{}).get('diagnostics',{}).get('normalized_slack_cost')
        normalized.append(float(cost) if cost is not None else 0. if np.all(s==0) else np.nan)
    initial=np.asarray(summary.get('initial_balances_J',[a['E_c_start'][0]-Efloor,a['B_H_start'][0]]),float)
    final=np.array([a['b_E'][-1],a['B_H'][-1]])
    paid=float(sum(j['delta_J'] for j in transfers));wa=float(np.sum(a['P_a']*dt));wh=float(np.sum(a['p_H']*dt))
    credits=np.array([float(np.sum(a[k]*dt)) for k in ['c_T','c_R']]);spill=np.array([float(a[k].sum()) for k in ['spill_E_J','spill_H_J']])
    report=dict(scope='read-only discrete saved-prefix diagnostics; no new simulation or final acceptance',
        source_passed=summary.get('passed',summary.get('completed')),complete_continuous_pass=summary.get('complete_continuous_pass',False),
        first_failure=summary.get('first_failure'),actual_time_s=[float(t[0]),float(end[-1])],native_samples=len(t),fast_ticks=len(ticks),
        mode_segments=segments,nominal_cycle_energy=nominal,
        account=dict(E_min_J=Efloor,initial_balances_J=initial.tolist(),final_balances_J=final.tolist(),
            minima_J=[float(a['b_E'].min()),float(a['B_H'].min())],paid_J=paid,jumps=len(transfers),actuator_work_J=wa,
            outgoing_human_work_J=wh,credits_J=credits.tolist(),spill_J=spill.tolist(),
            ledger_closure_max_J=float(np.max(abs(a['ledger_error']))),
            independent_timestamp_quadrature_closure_J=(final-initial-np.array([credits.sum()-wa-paid-spill[0],-wh+paid-spill[1]])).tolist(),
            force_human_max_N=float(human.max()),no_floor_clipping_claim='minima are observed, not clamped by postprocess'),
        qp=dict(status_counts=dict(Counter(str(r.get('qp_status','unlogged')) for r in ticks)),
            correction_threshold_Nm=1e-8,correction_steps=int((qp>1e-8).sum()),maximum_correction_Nm=_max_finite(qp),
            native_prefix_true=sum(r.get('native_prefix_valid') is True for r in ticks),
            native_prefix_false=sum(r.get('native_prefix_valid') is False for r in ticks),
            native_prefix_unknown=sum(r.get('native_prefix_valid') is None for r in ticks),
            maximum_slack_H_W_per_s=_max_finite(sigma[:,0]),maximum_slack_E_W=_max_finite(sigma[:,1]),
            maximum_weighted_normalized_slack_cost=_max_finite(normalized),
            distinction='soft slack, hard infeasibility, and nonlinear rejection are separate; missing validity remains unknown'),
        kinematics=dict(source='actual saved q/qvel -> geometry/Jacobian only; no integration or dynamics',same_clock_alignment_tolerance_s=1e-9))
    if tcp is not None:
        desired=np.asarray([vec(r.get('reference_x'),3) for r in ticks]);err=tcp[ticknative,:2]-desired[:,:2]
        good=np.isfinite(err).all(axis=1)
        report['kinematics'].update(reference_error_fast_samples=int(good.sum()),
            planar_position_RMS_m=float(np.sqrt(np.mean(np.sum(err[good]**2,axis=1)))) if good.any() else None,
            planar_position_max_m=float(np.linalg.norm(err[good],axis=1).max()) if good.any() else None,
            actual_TCP_speed_peak_m_s=float(np.linalg.norm(velocity,axis=1).max()) if velocity is not None else None)
    if torque_limits is not None:
        report['actuator']=dict(actual_peak_utilization=float(np.max(abs(a['tau_a'])/torque_limits)),
            actual_peak_Nm=float(abs(a['tau_a']).max()),requested_tick_peak_Nm=_max_finite(abs(np.asarray([vec(r.get('requested_Nm'),7) for r in ticks]))),
            note='amplitude utilization uses each joint actual motor limit; slew plotted per fast tick, not jump divided by native substep')
    return report,dict(ticknative=ticknative,maptick=maptick,modes=modes,native_modes=native_modes,
                      qp=qp,sigma=sigma,normalized_slack=np.asarray(normalized),nominal=eligible)


def _shade(ax,report,t0):
    for seg in report['mode_segments']:
        ax.axvspan(seg['t_start_s']-t0,seg['t_end_s']-t0,color=COLORS.get(seg['mode'],'#cccccc'),alpha=.13,lw=0)
    ax.grid(True,alpha=.2)


def plot(a,ticks,report,extra,config,transfers,tcp,velocity,out):
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    from matplotlib.patches import Patch
    fig,axes=plt.subplots(6,2,figsize=(16.,18.))
    extra_legends={}
    t0=float(a['t'][0]);t=a['t']-t0;te=a['t_end']-t0;tt=np.array([r['t_s'] for r in ticks])-t0
    values=lambda key:np.array([vec(r.get(key)) for r in ticks])
    raw=values('raw_theta_J');shaped=values('theta_qp_J');reserve=values('reserves_J')
    target=np.array([r.get('force_target_N') if r.get('force_target_N') is not None else np.nan for r in ticks])
    axes[0,0].plot(t,a['task_force'][:,2],label='native Fn',lw=.8,color='#2c465f')
    axes[0,0].plot(tt,target,'--',label='controller force target',lw=.9,color='#c57714')
    if np.isfinite(a.get('task_force_predicted',np.nan)).any():
        axes[0,0].plot(t,a['task_force_predicted'][:,2],label='separately logged predictor Fn',lw=.7)
    axes[0,0].set(ylabel='Normal force (N)',title='Native physical force and controller reference')
    right=axes[0,0].twinx();right.plot(t,np.linalg.norm(a['human_force'],axis=1),color='#88539e',lw=.8,label='actual |fH| (N)')
    right.set_ylabel('Known human-force magnitude (N)',color='#88539e');extra_legends[axes[0,0]]=[right]
    axes[0,1].plot(tcp[:,0],tcp[:,1],label='actual TCP from saved q',lw=.9)
    reference=np.array([vec(r.get('reference_x'),3) for r in ticks]);axes[0,1].plot(reference[:,0],reference[:,1],'--',label='saved planar reference',lw=.9)
    origin=np.array(config.get('reference_origin_m',[np.nan]*3),float);c=config.get('circle',{});radius=float(c.get('radius_m',.02));angle=float(c.get('orientation_rad',0.))
    center=origin[:2]-radius*np.array([np.cos(angle),np.sin(angle)])
    if np.isfinite(center).all():
        theta=np.linspace(0,2*np.pi,200);axes[0,1].plot(center[0]+radius*np.cos(theta),center[1]+radius*np.sin(theta),':',label='nominal planar circle')
    axes[0,1].set(xlabel='World x (m)',ylabel='World y (m)',title='Actual pose path; no dynamic replay');axes[0,1].axis('equal')
    phase=np.array([r.get('phase',np.nan) for r in ticks]);axes[1,0].plot(tt,phase,label='saved controller phase')
    if np.isfinite(center).all():
        actual_phase=np.unwrap(np.arctan2(tcp[:,1]-center[1],tcp[:,0]-center[0]));actual_phase+=2*np.pi*round((phase[0]-actual_phase[0])/(2*np.pi))
        axes[1,0].plot(t,actual_phase,label='geometric actual TCP angle',lw=.8)
    axes[1,0].set(ylabel='Unwrapped angle (rad)',title='Phase clock vs actual planar motion')
    axes[1,1].plot(t,np.linalg.norm(velocity,axis=1),label='actual TCP speed (m/s)',color='#16788d',lw=.8)
    right=axes[1,1].twinx();right.plot(t,np.max(abs(a['qvel']),axis=1),color='#8a5f99',lw=.6,label='max |qdot| (rad/s)');right.set_ylabel('max joint speed (rad/s)')
    axes[1,1].set(ylabel='TCP speed (m/s)',title='Measured motion from actual q/qvel')
    axes[2,0].plot(t,np.max(abs(a['tau_a']),axis=1),label='actual max |tau_a|',lw=.8)
    requested=np.array([vec(r.get('requested_Nm'),7) for r in ticks]);axes[2,0].plot(tt,np.max(abs(requested),axis=1),label='requested max |tau|',lw=.6,ls='--')
    tau=a['tau_a'][extra['ticknative']];slew=np.max(abs(np.diff(tau,axis=0)),axis=1)/np.diff(tt)
    right=axes[2,0].twinx();right.plot(tt[1:],slew,color='#9a819f',lw=.6,alpha=.8);right.set_ylabel('actual fast-tick max slew (Nm/s)')
    axes[2,0].set(ylabel='Torque (Nm)',title='Actual and requested torque; sampled slew')
    axes[2,1].plot(tt,extra['qp'],label='applied QP correction',color='#9e3b68',lw=.9)
    right=axes[2,1].twinx();right.plot(tt,extra['normalized_slack'],label='weighted normalized slack cost',color='#b58020',lw=.8);right.set_ylabel('Weighted normalized slack cost')
    axes[2,1].set(ylabel='max |delta tau| (Nm)',title='Intervention and soft slack; validity separate below')
    axes[3,0].plot(te,a['E_c'],label='Ec (J)',color='#1764ab',lw=.9);axes[3,0].axhline(report['account']['E_min_J'],ls=':',color='#555555',label='Ec floor')
    right=axes[3,0].twinx();right.plot(te,a['B_H']*1e3,color='#8053a1',lw=.9,label='BH (mJ)');right.set_ylabel('BH (mJ)')
    axes[3,0].set(ylabel='Ec (J)',title='Actual ledgers (distinct axes / units)')
    axes[3,1].plot(t,a['P_a'],label='actual Pa (W)',color='#166f9f',lw=.7)
    axes[3,1].plot(t,a['c_T']+a['c_R'],label='physical credits cT+cR (W)',color='#278c6a',lw=.8)
    right=axes[3,1].twinx();right.plot(t,a['p_H']*1e3,label='signed outgoing pH (mW)',color='#a23966',lw=.8)
    right.set_ylabel('Human outgoing power (mW)',color='#a23966');extra_legends[axes[3,1]]=[right]
    axes[3,1].set(ylabel='Actuator / credit power (W)',title='Actual actuator/credits (W) and human power (mW)')
    for ax,key,col,scale,unit in [(axes[4,0],'b_E',0,1.,'J'),(axes[4,1],'B_H',1,1e3,'mJ')]:
        ax.plot(te,a[key]*scale,label='actual available balance',lw=1.)
        for y,label,style in [(raw[:,col],'raw guard theta','-'),(shaped[:,col],'bounded QP theta','--'),(reserve[:,col],'paired raw reserve R',':')]:ax.step(tt,y*scale,where='post',label=label,lw=.9,ls=style)
        ax.axhline(0,color='#555555',lw=.6);ax.set(ylabel=f'{key} / thresholds ({unit})',title='Raw guard priority is independent of shaped QP threshold')
    paid_t=np.r_[0.,[r['time_s']-t0 for r in transfers],te[-1]];paid=np.r_[0.,np.cumsum([r['delta_J'] for r in transfers])];paid=np.r_[paid,paid[-1]]
    axes[5,0].step(paid_t,paid*1e3,where='post',label='exact cumulative paid transfer (mJ)',lw=1.,color='#1764ab')
    right=axes[5,0].twinx();right.plot(te,np.cumsum(a['spill_E_J']),label='upper controller spill (J)',lw=.8,color='#d97b13');right.plot(te,np.cumsum(a['spill_H_J']),label='upper human spill (J)',lw=.8,color='#278c6a')
    right.set_ylabel('Cumulative upper spill (J)');extra_legends[axes[5,0]]=[right]
    axes[5,0].set(ylabel='Cumulative paid refill (mJ)',title='Paid jumps (mJ) / upper spill (J); no bottom clipping')
    valid=np.array([1. if r.get('native_prefix_valid') is True else 0. if r.get('native_prefix_valid') is False else np.nan for r in ticks]);truth=np.array([1. if r.get('qp',{}).get('truth_accepted') is True else 0. if r.get('qp',{}).get('truth_accepted') is False else np.nan for r in ticks])
    axes[5,1].step(tt,valid,where='post',label='recorded native-prefix validity',lw=1.);axes[5,1].step(tt,truth,where='post',label='recorded QP truth acceptance',lw=.8,ls='--')
    axes[5,1].set(ylim=(-.1,1.15),ylabel='False=0 / True=1; gaps=unlogged',title='Native validity, separate from solver/slack status')
    for i,ax in enumerate(axes.flat):
        if i!=1:
            _shade(ax,report,t0);ax.set_xlim(0,float(te[-1]));ax.set_xlabel('Simulation time since source start (s)')
            for item in report.get('proposal_failures',[]):
                when=item.get('actual_admission_time_s')
                if when is not None and t0<=when<=a['t_end'][-1]:ax.axvline(when-t0,color='#a73345',ls=':',lw=.8)
        else:ax.grid(True,alpha=.2)
        handles,labels=ax.get_legend_handles_labels()
        for other in extra_legends.get(ax,[]):
            h,l=other.get_legend_handles_labels();handles+=h;labels+=l
        ax.legend(handles,labels,loc='best',fontsize=7)
        ax.tick_params(labelsize=8)
    if report.get('proposal_failures'):
        item=report['proposal_failures'][0]
        clock=lambda value:f'{value:.3f}s' if value is not None else 'unlogged'
        axes[5,1].text(.025,.025,f"Rejected queue: {item.get('reason')}\nActual admission {clock(item.get('actual_admission_time_s'))}; predicted failure {clock(item.get('rejected_predicted_time_s'))}",
            transform=axes[5,1].transAxes,fontsize=7,color='#982e40',bbox=dict(facecolor='white',alpha=.9,edgecolor='none'))
    passed=report['complete_continuous_pass'];title='COMPLETE CONTINUOUS PASS' if passed else 'SAVED PREFIX — full continuous pass not established'
    fig.suptitle(f'KUKA Stage 4B diagnostics | {title}\nactual native interval {a["t"][0]:.3f}–{a["t_end"][-1]:.3f} s',fontsize=15,y=.994)
    fig.legend(handles=[Patch(facecolor=c,alpha=.5,label=m) for m,c in COLORS.items()],loc='upper center',bbox_to_anchor=(.5,.963),ncol=6,fontsize=9)
    fig.text(.5,.008,'Raw physical/fast-tick data; no filtering. Balances at substep end; powers at substep start. FK/Jacobian uses saved q/qvel only.\nNative task force, controller target, model prediction, QP slack, rejection and validity are distinct. Same-entry Yield counterfactual is not supplied by this plot.',ha='center',fontsize=8)
    fig.tight_layout(rect=(.01,.035,.99,.945),h_pad=1.8,w_pad=2.)
    fig.savefig(out,dpi=180);plt.close(fig)


def process(results,outdir):
    results,outdir=Path(results),Path(outdir);outdir.mkdir(parents=True,exist_ok=False)
    fields=('t','t_end','q','qvel','tau_a','P_a','p_H','human_force','task_force','task_force_predicted',
            'E_c','b_E','B_H','E_c_start','B_H_start','c_T','c_R','spill_E_J','spill_H_J','ledger_error')
    with np.load(results/'physical_log.npz',allow_pickle=False) as source:a={k:source[k].copy() for k in fields if k in source}
    ticks=read_json(results/'ticks.json',[]);summary=read_json(results/'summary.json',{});config=read_json(results/'config.json',{})
    transfers=read_json(results/'transfers.json',read_json(results/'transfer_jumps.json',[]));events=read_json(results/'events.json',[])
    tcp,velocity,limits=derive_tcp(a)
    report,extra=analyze(a,ticks,summary,config,transfers,tcp=tcp,velocity=velocity,torque_limits=limits)
    report['event_counts']=dict(Counter(e.get('kind','unlogged') for e in events))
    attempts=read_json(results/'attempts.json',[])
    report['proposal_failures']=proposal_failures(attempts)
    report['administrative_queue_adjustments']=dict(Counter(str(a.get('reason','unlogged')) for a in attempts if a.get('reason')!='proposal_rejected_stored_fallback'))
    report['fault_marker_scope']='proposal_rejected_stored_fallback only; administrative shortening/replanning is counted separately, never labeled a fault'
    report['sources']={name:dict(bytes=(results/name).stat().st_size,sha256=hashlib.sha256((results/name).read_bytes()).hexdigest()) for name in ['physical_log.npz','ticks.json','events.json','summary.json','config.json','transfers.json','attempts.json'] if (results/name).is_file()}
    report['actual_source']=str(results.resolve());report['Yield_compliance_scope']='actual power/deflection only; no same-entry no-hand counterpart is inferred'
    plot(a,ticks,report,extra,config,transfers,tcp,velocity,outdir/'diagnostics.png')
    (outdir/'diagnostics.json').write_text(json.dumps(report,indent=2,allow_nan=False)+'\n')
    return dict(outdir=str(outdir),complete_continuous_pass=report['complete_continuous_pass'],
        native_duration_s=float(a['t_end'][-1]-a['t'][0]),complete_nominal_cycles=len(report['nominal_cycle_energy']['cycles']),
        mean_nominal_cycle_slope_J_s=report['nominal_cycle_energy']['mean_complete_cycle_slope_J_s'],
        ledger_closure_max_J=report['account']['ledger_closure_max_J'],first_failure=report['first_failure'])


def main(argv=None):
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--results',type=Path,required=True);parser.add_argument('--outdir',type=Path,required=True)
    args=parser.parse_args(argv);print(json.dumps(process(args.results,args.outdir),sort_keys=True));return 0


if __name__=='__main__':raise SystemExit(main())
