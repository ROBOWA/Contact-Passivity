"""Recorded-pose KUKA presentation: actual motion, two banks and exact guards.

No controller, force prediction or dynamics is evaluated. Full/slow clips
reuse the native renderer/encoder/complete decode QA. All overlay quantities
come from saved native channels, recorded control ticks and actual events.
"""
from __future__ import annotations

import argparse
import csv
import hashlib
import json
from pathlib import Path

import numpy as np
from PIL import Image,ImageDraw

from . import continuous_demo_visuals as base
from .stage9_evidence import field,force_references,read
from .stage9_visuals import current_round_state,playback_label


INK='#20334b';MUTED='#607189';BG='#edf2f7';GRID='#e2e9f1'
COLORS=dict(E='#227caa',H='#7953a6',R='#8190a2',switch='#db8726',QP='#168b80',force='#bb3d7a',actual='#078e9d',reference='#d69922')
FORCE_DISPLAY_OFFSET_M=(.10,-.10,.10)  # toward this fixed camera; leader stays at actual material point


def sha(path):return hashlib.sha256(Path(path).read_bytes()).hexdigest()


def _vec(record,*names):
    value=field(record,*names,default=[np.nan,np.nan]);value=np.asarray(value,float)
    return value if value.shape==(2,) else np.full(2,np.nan)


def chamber_state(frame,config):
    """Raw reserve, raw switch and shaped QP remain separate data channels."""
    row=frame['row'];reserve=_vec(row,'reserves_J');raw=_vec(row,'raw_theta_J','theta_sw_J');shaped=_vec(row,'theta_qp_J','qp_theta_J')
    eta=np.array([config.get('eta_E_J',np.nan),config.get('eta_H_J',np.nan)],float)
    balances=np.array([frame['Ec']-frame['Emin'],frame['BH']],float)
    capacity=np.array([config.get('b_E_cap_J',np.nan),config.get('H_cap_J',np.nan)],float)
    return dict(balance_J=balances,reserve_J=reserve,switch_J=raw,QP_J=shaped,eta_J=eta,capacity_J=capacity,
        usable_margin_J=balances-raw,switch_matches_R_plus_eta=bool(np.isfinite(reserve+eta+raw).all() and np.max(abs(raw-reserve-eta))<=1e-10),
        scope='bE=Ec-Emin and BH, physical hard floors0; raw logged backupR, actual logged switching threshold, and separately shaped QP threshold')


def guard_hits(run):
    """Only actual guard events; event.mode is AFTER transition to Brake."""
    result=[];terminal_seen=False
    for event in run.events:
        kind=event.get('kind')
        if kind not in ('human_guard_brake','controller_guard_terminal_latch'):continue
        # The logger can repeat an already-latched E condition during Brake.
        # The presentation identifies the FIRST permanent-latch trigger.
        if kind=='controller_guard_terminal_latch' and terminal_seen:continue
        now=float(event['time']);j=int(np.argmin(abs(run.tt-now)))
        if abs(run.tt[j]-now)>1e-9:raise ValueError('guard event has no exact actual control tick')
        row=run.ticks[j];col=0 if kind=='controller_guard_terminal_latch' else 1
        banks=_vec(row,'actual_balances_J');raw=_vec(row,'raw_theta_J','theta_sw_J');R=_vec(row,'reserves_J')
        previous=run.ticks[j-1] if j else None
        result.append(dict(kind=kind,channel='E' if col==0 else 'H',time_s=now,
            bank_J=float(banks[col]),switch_J=float(raw[col]),R_J=float(R[col]),
            inequality_hit=bool(banks[col]<=raw[col]),
            previous_tick_mode=None if previous is None else previous.get('mode'),current_tick_mode=row.get('mode'),
            previous_margin_J=None if previous is None else float(_vec(previous,'actual_balances_J')[col]-_vec(previous,'raw_theta_J','theta_sw_J')[col]),
            current_margin_J=float(banks[col]-raw[col]),reserve_order=row.get('reserve_order'),reserve_age_s=row.get('reserve_age_s'),
            scope='actual same-time settled balances and latest raw packet; neither shaped threshold nor hypothetical candidate'))
        terminal_seen=terminal_seen or kind=='controller_guard_terminal_latch'
    return result


def aligned_signals(run):
    """Physical task tangent and human force direction are distinct projections."""
    a=run.a;t=run.t;tt=run.tt
    ids=np.searchsorted(tt,t+1e-9,side='right')-1
    if np.any(ids<0):raise ValueError('native measurements precede saved control ticks')
    modes=np.array([r['mode'] for r in run.ticks]);phase=np.array([field(r,'phase','task_phase_rad',default=np.nan) for r in run.ticks],float)
    angle=phase[ids]+float(run.config.get('circle',{}).get('orientation_rad',0.))
    tangent=np.c_[-np.sin(angle),np.cos(angle),np.zeros(len(angle))]
    active_reference=np.isin(modes[ids],['Track','Recover'])&np.isfinite(angle)
    vt=np.einsum('ij,ij->i',a['task_velocity'],tangent);vt[~active_reference]=np.nan
    if 'verified_tool_velocity' in a:
        tcp_velocity=np.asarray(a['verified_tool_velocity'],float);tcp_source='saved native verified_tool_velocity'
    else:
        from .continuous_demo_diagnostics import derive_tcp
        _,tcp_velocity,_=derive_tcp(a);tcp_source='FK/Jacobian of saved native q/qd at TCP; no dynamics'
    if tcp_velocity.shape!=(len(t),3) or not np.isfinite(tcp_velocity).all():raise ValueError('finite actual native TCP velocity required')
    tcp_tangent=np.einsum('ij,ij->i',tcp_velocity,tangent);tcp_tangent[~active_reference]=np.nan
    force=np.asarray(a['human_force'],float);velocity=np.asarray(a['human_velocity'],float)
    magnitude=np.linalg.norm(force,axis=1);fdirection=np.full_like(force,np.nan)
    nonzero=magnitude>0.;fdirection[nonzero]=force[nonzero]/magnitude[nonzero,None]
    projected=np.einsum('ij,ij->i',velocity,fdirection)
    dot=np.einsum('ij,ij->i',force,velocity)
    return dict(t=t,mode=modes[ids],reference_tangent=tangent,task_tangent_velocity_m_s=vt,TCP_tangent_velocity_m_s=tcp_tangent,TCP_velocity_source=tcp_source,
        human_velocity_along_force_m_s=projected,human_velocity_norm_m_s=np.linalg.norm(velocity,axis=1),
        human_force_norm_N=magnitude,human_force_dot_velocity_W=dot,p_H_W=np.asarray(a['p_H']),
        power_sign_closure_max_W=float(np.max(abs(dot+a['p_H']))),
        scope='raw actual native channels; physical contact-point vT and TRUE TCP tangent progress are distinct; vH projection uses instantaneous actual fH direction (undefined at fH=0); fH acts on robot and pH=-fH dot vH')


def _rounded_card(draw,box):draw.rounded_rectangle(box,radius=9,fill='white',outline='#dce5ef',width=1)


def _short(value,digits=4):return f'{value:.{digits}g}' if np.isfinite(value) else 'unlogged'


class PresentationLayout:
    def __init__(self,run,start,end):
        self.run,self.start,self.end=run,start,end;self.cfg=run.config.get('config',{})
        self.hits=guard_hits(run);self.inputs=read(run.root/'inputs.json',[]);self.payments=read(run.root/'transfers.json',[])
        self.fd,_,self.reference_provenance=force_references(run.root,run.ticks,self.cfg)
        self.raw=np.array([_vec(r,'raw_theta_J','theta_sw_J') for r in run.ticks]);self.shaped=np.array([_vec(r,'theta_qp_J','qp_theta_J') for r in run.ticks]);self.R=np.array([_vec(r,'reserves_J') for r in run.ticks])
        self.delta=np.array([base.applied_qp_delta(r) for r in run.ticks]);self.font=base._font(12);self.small=base._font(10);self.title=base._font(17,True)
        a=run.a;endtimes=a.get('t_end',run.t)
        self.H_spill_before=np.r_[0.,np.cumsum(a.get('spill_H_J',np.zeros(len(run.t))))]
        specs=[('Normal contact force [N]',[(run.t,a['task_force'][:,2],INK,'Fn',False),(run.tt,self.fd,COLORS['reference'],'Fd',True)]),
            ('Actually executed QP deviation [Nm]',[(run.tt,self.delta,COLORS['force'],'max |delta tau|',True)]),
            ('Available controller bank bE [J]',[(endtimes,a['b_E'],COLORS['E'],'bE',False),(run.tt,self.R[:,0],COLORS['R'],'R',True),(run.tt,self.raw[:,0],COLORS['switch'],'switch',True),(run.tt,self.shaped[:,0],COLORS['QP'],'QP',True)]),
            ('Human bank BH [mJ]',[(endtimes,a['B_H']*1e3,COLORS['H'],'BH',False),(run.tt,self.R[:,1]*1e3,COLORS['R'],'R',True),(run.tt,self.raw[:,1]*1e3,COLORS['switch'],'switch',True),(run.tt,self.shaped[:,1]*1e3,COLORS['QP'],'QP',True)])]
        self.panels=[self._chart(title,curves,n) for n,(title,curves) in enumerate(specs)]

    def _chart(self,title,curves,n):
        w,h=425,141;left,right,top,bottom=47,414,39,117
        image=Image.new('RGB',(w,h),'white');d=ImageDraw.Draw(image);d.text((9,6),title,font=base._font(12,True),fill=INK)
        values=[]
        for t,y,*_ in curves:
            t,y=np.asarray(t),np.asarray(y);keep=np.isfinite(y)&(t>=self.start)&(t<=self.end)
            if keep.any():values.append(y[keep])
        vals=np.concatenate(values) if values else np.array([0.,1.]);lo=min(0.,float(vals.min()));hi=float(vals.max());pad=max((hi-lo)*.08,1e-5);lo-=pad;hi+=pad
        def xy(t,y):return left+(np.asarray(t)-self.start)/(self.end-self.start)*(right-left),bottom-(np.asarray(y)-lo)/(hi-lo)*(bottom-top)
        for f in (0.,.5,1.):
            py=bottom-f*(bottom-top);d.line((left,py,right,py),fill=GRID);d.text((3,py-6),f'{lo+f*(hi-lo):.3g}',font=self.small,fill=MUTED)
            px=left+f*(right-left);d.line((px,top,px,bottom),fill=GRID);label=f'{self.start+f*(self.end-self.start):.1f}';d.text((min(w-d.textlength(label,font=self.small)-2,max(1,px-d.textlength(label,font=self.small)/2)),121),label,font=self.small,fill=MUTED)
        if n in (2,3):
            _,zero=xy(self.start,0.);d.line((left,zero,right,zero),fill='#a34a4a',width=1)
        layer=Image.new('RGBA',(w,h),(0,0,0,0));ld=ImageDraw.Draw(layer);legend_x=left
        for times,ys,color,label,step in curves:
            times,ys=np.asarray(times),np.asarray(ys);valid=np.isfinite(times)&np.isfinite(ys)&(times>=self.start)&(times<=self.end);ii=np.flatnonzero(valid)
            for group in np.split(ii,np.flatnonzero(np.diff(ii)>1)+1):
                if not len(group):continue
                x,y=xy(times[group],ys[group]);pts=[]
                for k,(xx,yy) in enumerate(zip(x,y)):
                    if step and k:pts.append((float(xx),float(y[k-1])))
                    pts.append((float(xx),float(yy)))
                if len(pts)>1:ld.line(pts,fill=color,width=2)
            d.text((legend_x,24),label,font=self.small,fill=color);legend_x+=d.textlength(label,font=self.small)+13
        return image,layer,(left,right,top,bottom)

    def _chambers(self,frame):
        im=Image.new('RGB',(191,337),'white');d=ImageDraw.Draw(im);d.text((10,8),'ENERGY ACCOUNTS',font=base._font(13,True),fill=INK)
        this=dict(frame,Emin=self.run.Emin);s=chamber_state(this,self.cfg)
        for c,(name,color,mult,unit) in enumerate([('bE',COLORS['E'],1.,'J'),('BH',COLORS['H'],1e3,'mJ')]):
            x=12+c*91;cap=s['capacity_J'][c];amount=s['balance_J'][c]
            d.text((x,31),f'{name} [{unit}]',font=base._font(12,True),fill=color)
            d.text((x,50),f'{amount*mult:.4f}',font=base._font(12,True),fill=INK)
            left,right,top,bottom=x+10,x+56,93,215
            def y(v):return bottom-np.clip(v/cap,0.,1.)*(bottom-top)
            d.text((x,72),f'cap {cap*mult:g}',font=self.small,fill=MUTED)
            d.rectangle((left,top,right,bottom),fill='#f2f5f9',outline='#bac9d8')
            if np.isfinite(cap) and cap>0:
                if y(max(0.,amount))<=bottom-1:
                    d.rectangle((left+1,y(max(0.,amount)),right-1,bottom-1),fill=color)
                reserve=s['reserve_J'][c];switch=s['switch_J'][c];qp=s['QP_J'][c]
                if np.isfinite(switch) and y(switch)<=bottom-1:
                    # Reserve region uses the actual proportional chamber scale.
                    overlay=Image.new('RGBA',im.size,(0,0,0,0));od=ImageDraw.Draw(overlay);od.rectangle((left+1,y(switch),right-1,bottom-1),fill=(224,149,42,100));im=Image.alpha_composite(im.convert('RGBA'),overlay).convert('RGB');d=ImageDraw.Draw(im)
                for value,cc,width in [(reserve,COLORS['R'],1),(switch,COLORS['switch'],2),(qp,COLORS['QP'],1)]:
                    if np.isfinite(value):d.line((left-5,y(value),right+6,y(value)),fill=cc,width=width)
            d.text((x,220),'0 hard floor',font=self.small,fill='#8b4242')
            for row,(label,values,cc) in enumerate([('R',s['reserve_J'],COLORS['R']),('sw',s['switch_J'],COLORS['switch']),('QP',s['QP_J'],COLORS['QP']),('free',s['usable_margin_J'],INK)]):
                value=values[c]*mult;d.text((x,241+17*row),f'{label} {_short(value,4)}',font=self.small,fill=cc)
        d.text((10,309),f"eta E {self.cfg.get('eta_E_J',float('nan')):g} J / H {self.cfg.get('eta_H_J',float('nan'))*1e3:g} mJ",font=base._font(9),fill=MUTED)
        d.text((10,325),'sw = R + eta; QP is separate',font=base._font(9),fill=MUTED)
        return im

    def _motion_insets(self,frame,trace):
        im=Image.new('RGB',(630,168),'white');d=ImageDraw.Draw(im);d.line((312,8,312,160),fill=GRID)
        d.text((12,7),'TCP / actual world XY',font=base._font(12,True),fill=INK)
        circle=self.run.circle;center=circle['center'][:2] if circle else np.zeros(2);bound=max(.03,1.25*circle['radius'] if circle else .12)
        def project(p):return (145+(p[0]-center[0])/bound*58,92-(p[1]-center[1])/bound*58)
        if circle:
            phi=np.linspace(0,2*np.pi,97);xy=center+circle['radius']*np.c_[np.cos(phi),np.sin(phi)];d.line([project(p) for p in xy],fill=COLORS['reference'],width=2)
        if trace is not None and len(trace)>1:d.line([project(p) for p in trace],fill=COLORS['actual'],width=2)
        if trace is not None and len(trace):
            x,y=project(trace[-1]);d.ellipse((x-3,y-3,x+3,y+3),fill=COLORS['actual'])
        row=frame['row'];ref=row.get('reference_x')
        if ref is not None and np.isfinite(ref[:2]).all():
            x,y=project(ref);d.line((x-4,y,x+4,y),fill=COLORS['reference'],width=2);d.line((x,y-4,x,y+4),fill=COLORS['reference'],width=2)
            phase=field(row,'phase','task_phase_rad',default=np.nan)
            if frame['mode'] in ('Track','Recover') and np.isfinite(phase):
                angle=float(phase)+float(self.run.config.get('circle',{}).get('orientation_rad',0.));end=np.asarray(ref[:2])+.020*np.array([-np.sin(angle),np.cos(angle)])
                a0=np.asarray([x,y]);a1=np.asarray(project(end));delta=a1-a0;length=np.linalg.norm(delta)
                d.line((tuple(a0),tuple(a1)),fill=COLORS['reference'],width=2)
                if length>1:
                    direction=delta/length;normal=np.array([-direction[1],direction[0]])
                    d.polygon([tuple(a1),tuple(a1-4*direction+2*normal),tuple(a1-4*direction-2*normal)],fill=COLORS['reference'])
        d.text((12,147),f'XY +/-{bound*1e3:.0f}mm; gold tangent glyph20mm',font=self.small,fill=MUTED)
        episodes=[e for e in self.inputs if e['time_s']<=frame['t']+1e-9]
        d.text((326,7),'Known material point / actual onset',font=base._font(12,True),fill=INK)
        if episodes:
            episode=episodes[-1];j=int(base.left_indices(self.run.t,[episode['time_s']])[0]);point=self.run.a['human_point'][j];q0=self.run.a['q'][j];delta=(frame['point']-point)*1e3
            d.text((326,29),f"{episode['name']} onset {episode['time_s']:.3f} s",font=self.small,fill=MUTED)
            d.text((326,49),f'dx {delta[0]:+.2f}   dy {delta[1]:+.2f}   dz {delta[2]:+.2f} mm',font=self.font,fill=COLORS['actual'])
            d.text((326,72),f'|delta point| {np.linalg.norm(delta):.2f} mm',font=self.font,fill=INK)
            d.text((326,95),f'max |delta q| {np.rad2deg(abs(frame["q"]-q0).max()):.3f} deg',font=self.font,fill=INK)
            d.text((326,122),'Actual displacement includes wiping/coast.',font=self.small,fill=MUTED)
            d.text((326,142),'No matched shadow / no ghost drawn.',font=self.small,fill=MUTED)
        else:d.text((326,48),'Awaiting actual first gated onset.',font=self.font,fill=MUTED)
        return im

    def compose(self,scene,frame,backend,segment,total_segments,digest,tcp_trace=None,playback_rate=1.):
        im=Image.new('RGB',(1280,720),BG);d=ImageDraw.Draw(im)
        d.rectangle((0,0,1279,44),fill='#20334b');label=playback_label(playback_rate) or 'CONTINUOUS 1x'
        completeness='saved complete run' if self.run.completed else 'RECORDED PREFIX'
        d.text((16,10),f'KUKA iiwa  |  200 mm / 10 N  |  {label}  |  {completeness}',font=base._font(19,True),fill='white')
        mode=frame['mode'];color=base.MODE_COLORS.get(mode,'#61748b')
        d.rounded_rectangle((14,52,631,77),radius=6,fill=color);d.text((25,56),f"ACTUAL t={frame['t']:.4f} s   |   {mode}   |   QP {frame['qp']:.5f} Nm",font=base._font(13,True),fill='white')
        im.paste(scene.resize((630,405),Image.Resampling.LANCZOS),(7,85))
        im.paste(self._motion_insets(frame,tcp_trace),(7,499));im.paste(self._chambers(frame),(646,84))
        for n,(image,layer,box) in enumerate(self.panels):
            p=image.copy();left,right,top,bottom=box;x=int(np.clip(left+(frame['t']-self.start)/(self.end-self.start)*(right-left),left,right))
            crop=layer.crop((left,top,x+1,bottom+1));p.paste(crop,(left,top),crop);pd=ImageDraw.Draw(p);pd.line((x,top,x,bottom),fill=INK)
            im.paste(p,(846,84+n*145))
        d=ImageDraw.Draw(im);_rounded_card(d,(646,428,836,665));status=current_round_state(self.run,frame['t'])
        d.text((657,440),'ACTUAL DISPATCH',font=base._font(12,True),fill=INK)
        d.text((657,461),f"Fn {frame['Fn']:.3f} N",font=self.font,fill=INK)
        d.text((657,479),f"|fH| {np.linalg.norm(frame['force']):.3f} N",font=self.font,fill=COLORS['force'])
        d.text((657,497),f"pH {frame['pH']*1e3:+.3f} mW",font=self.font,fill=COLORS['force'])
        d.text((657,519),f"clear {status['quiet_s']:.3f} / {self.cfg.get('no_contact_dwell_s',.3):g}s",font=self.small,fill=MUTED)
        paid=[p for p in self.payments if p['time_s']<=frame['t']+1e-9];total=sum(p['delta_J'] for p in paid)
        d.text((657,536),f'paid E -> H {total*1e3:.3f} mJ',font=self.small,fill='#21865e')
        d.text((657,553),f"H upper spill {self.H_spill_before[frame['index']]*1e3:.3f} mJ",font=self.small,fill=MUTED)
        if paid and frame['t']-paid[-1]['time_s']<.2:
            d.text((657,568),f"jump +{paid[-1]['delta_J']*1e3:.3f}mJ at {paid[-1]['time_s']:.3f}",font=self.small,fill='#21865e')
        hit=[h for h in self.hits if h['time_s']<=frame['t']+1e-9]
        if hit:
            h=hit[-1];scale=1e3 if h['channel']=='H' else 1.;unit='mJ' if scale==1e3 else 'J'
            d.text((657,580),f"{h['channel']} RAW GUARD {h['time_s']:.3f}s",font=self.small,fill='#a64f31')
            d.text((657,598),f"{h['bank_J']*scale:.5f} <= {h['switch_J']*scale:.5f} {unit}",font=self.small,fill=INK)
            d.text((657,616),f"{h['previous_tick_mode']} -> {h['current_tick_mode']}",font=self.small,fill=INK)
        else:d.text((657,584),'Guard reads RAW switch;',font=self.small,fill=MUTED);d.text((657,601),'QP reads shaped threshold.',font=self.small,fill=MUTED)
        d.text((657,642),'E priority; floors never move.',font=self.small,fill=MUTED)
        d.text((14,677),'Magenta marker/leader: known body point (always). Arrow: nonzero force ON robot, raw direction, 0.30 m/N, cap 0.18 m.',font=base._font(11),fill=MUTED)
        d.text((14,696),'Gold: nominal XY reference, height projected to current TCP. Glyph offset(+100,-100,+100)mm; recorded poses, no ghost.',font=base._font(11),fill=MUTED)
        return np.asarray(im)


def render(results,out,*,fps=20,start=None,end=None,playback_rate=1.):
    import shutil
    out=Path(out);frozen=out.with_name(out.stem+'_renderer_sources')
    frozen.mkdir(parents=True,exist_ok=False);frozen_hashes={}
    for name in ('stage10_visuals.py','continuous_demo_visuals.py','stage9_evidence.py','stage9_visuals.py'):
        source=Path(__file__).parent/name;shutil.copyfile(source,frozen/name);frozen_hashes[name]=sha(source)
    original=base.Layout;original_offset=base.FORCE_ARROW_DISPLAY_OFFSET_M
    try:
        base.Layout=PresentationLayout
        base.FORCE_ARROW_DISPLAY_OFFSET_M=FORCE_DISPLAY_OFFSET_M
        metadata=base.render_video(results,out,fps=fps,start=start,end=end,playback_rate=playback_rate,backend='native')
    finally:base.Layout=original;base.FORCE_ARROW_DISPLAY_OFFSET_M=original_offset
    metadata['presentation_source']=dict(path=__file__,sha256=sha(__file__))
    metadata['frozen_renderer_sources']=dict(directory=str(frozen.resolve()),sha256=frozen_hashes)
    metadata['energy_semantics']='available bE=Ec-Emin J and BH mJ, each floor0; logged R, actual raw R+eta and shaped QP separate; proportional cap bars'
    metadata['shadow']='none: actual material-point displacement from actual onset includes wiping/coast; no counterfactual ghost'
    metadata['gold_reference_scope']='nominal XY reference circle projected at actual current TCP height; not a fixed desired normal position or table-contact target'
    run=base.RecordedDemo(results);metadata['actual_guard_hits']=guard_hits(run)
    metadata['input_sources']={name:dict(path=str((Path(results)/name).resolve()),sha256=sha(Path(results)/name)) for name in ('physical_log.npz','ticks.json','config.json','events.json','inputs.json','transfers.json')}
    Path(out).with_suffix('.json').write_text(json.dumps(metadata,indent=2,allow_nan=False)+'\n');return metadata


def render_stills(results,out,times):
    run=base.RecordedDemo(results);layout=PresentationLayout(run,run.start,run.end);scene=base.NativeScene(run);out=Path(out);out.mkdir(parents=True,exist_ok=True);paths=[];original_offset=base.FORCE_ARROW_DISPLAY_OFFSET_M
    try:
        base.FORCE_ARROW_DISPLAY_OFFSET_M=FORCE_DISPLAY_OFFSET_M
        for requested in times:
            scene.path.clear()
            frame=run.frame(requested);image,_=scene.render(frame);im=layout.compose(image,frame,scene.name,0,1,False,scene.path)
            path=out/f'actual_{frame["t"]:.3f}.png';Image.fromarray(im).save(path);paths.append(str(path.resolve()))
    finally:scene.close();base.FORCE_ARROW_DISPLAY_OFFSET_M=original_offset
    return paths


def plot_signals(results,out,*,start=None,end=None):
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    run=base.RecordedDemo(results);signals=aligned_signals(run)
    start=run.start if start is None else float(start);end=run.end if end is None else float(end)
    if start<run.start-1e-9 or end>run.end+1e-9 or end<=start:raise ValueError('plot window must lie inside recorded run')
    keep=(signals['t']>=start)&(signals['t']<end)
    signals={k:(value[keep] if isinstance(value,np.ndarray) and len(value)==len(run.t) else value) for k,value in signals.items()}
    t=signals['t'];fig,axes=plt.subplots(4,1,figsize=(13,11),sharex=True,constrained_layout=True)
    axes[0].plot(t,signals['TCP_tangent_velocity_m_s']*1e3,label='TRUE TCP dot reference tangent',color=COLORS['actual']);axes[0].plot(t,signals['task_tangent_velocity_m_s']*1e3,'--',label='Physical task contact-point vT dot tangent',color='#8998a7');axes[0].plot(t,signals['human_velocity_along_force_m_s']*1e3,label='vH dot instantaneous force direction',color=COLORS['force']);axes[0].set(ylabel='Raw velocity [mm/s]')
    axes[1].plot(t,signals['human_force_norm_N'],label='Actual |fH|',color=COLORS['force']);axes[1].set(ylabel='Force [N]')
    axes[2].plot(t,signals['human_force_dot_velocity_W']*1e3,label='fH dot vH (input positive)',color=COLORS['actual']);axes[2].plot(t,signals['p_H_W']*1e3,label='pH (output positive)',color=COLORS['force']);axes[2].set(ylabel='Power [mW]')
    axes[3].plot(t,(signals['human_force_dot_velocity_W']+signals['p_H_W'])*1e9,label='fH dot vH + pH');axes[3].set(ylabel='Closure [nW]',xlabel='Actual simulation time [s]')
    for episode in read(run.root/'inputs.json',[]):
        if episode['end_s']<start or episode['time_s']>end:continue
        for ax in axes:ax.axvspan(episode['time_s'],episode['end_s'],color=COLORS['force'],alpha=.08)
        axes[1].text(episode['time_s'],1.02,episode['name'],transform=axes[1].get_xaxis_transform())
    for ax in axes:ax.grid(alpha=.2);ax.legend(loc='best',fontsize=9);ax.set_xlim(start,end)
    fig.suptitle('Physical task tangent / known human material-point motion and work\nRaw aligned native samples; no filtering. Force direction undefined when fH=0. Distinct contact points.')
    out=Path(out);out.parent.mkdir(parents=True,exist_ok=True);fig.savefig(out,dpi=150);plt.close(fig)
    csvpath=out.with_suffix('.csv');keys=('TCP_tangent_velocity_m_s','task_tangent_velocity_m_s','human_velocity_along_force_m_s','human_velocity_norm_m_s','human_force_norm_N','human_force_dot_velocity_W','p_H_W')
    with csvpath.open('w') as stream:
        writer=csv.writer(stream);writer.writerow(['actual_time_s',*keys]);control=np.isin(t,run.tt);writer.writerows(zip(t[control],*[signals[k][control] for k in keys]))
    metadata=dict(plot=str(out.resolve()),csv=str(csvpath.resolve()),requested_interval_s=[start,end],plot_native_samples=len(t),CSV_raw_control_samples=int(control.sum()),power_sign_closure_max_W=signals['power_sign_closure_max_W'],scope=signals['scope'],physical_log_sha256=sha(run.root/'physical_log.npz'),reader_sha256=sha(__file__))
    out.with_suffix('.json').write_text(json.dumps(metadata,indent=2)+'\n');return metadata


def plot_timeline(results,out):
    """Retain force/input/QP/power/payment series with all three reserve channels."""
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    from .continuous_demo_diagnostics import COLORS as MODE_SHADES
    run=base.RecordedDemo(results);a=run.a;tt=run.tt;cfg=run.config.get('config',{});modes=np.array([r['mode'] for r in run.ticks]);fd,_,_=force_references(run.root,run.ticks,cfg)
    raw=np.array([_vec(r,'raw_theta_J','theta_sw_J') for r in run.ticks]);shaped=np.array([_vec(r,'theta_qp_J','qp_theta_J') for r in run.ticks]);reserve=np.array([_vec(r,'reserves_J') for r in run.ticks]);delta=np.array([base.applied_qp_delta(r) for r in run.ticks]);payments=read(run.root/'transfers.json',[])
    fig,axes=plt.subplots(7,1,figsize=(15,17),sharex=True,constrained_layout=True)
    axes[0].plot(run.t,a['task_force'][:,2],color=INK,label='Actual native Fn');axes[0].step(tt,fd,where='post',color=COLORS['reference'],label='Current active Fd');axes[0].axhline(15,color='#b45e5e',ls=':',label='Hard cap15N');axes[0].set(ylabel='Force [N]')
    axes[1].plot(run.t,np.linalg.norm(a['human_force'],axis=1),color=COLORS['force'],label='Actual known |fH|');axes[1].set(ylabel='Human force [N]')
    axes[2].step(tt,delta,where='post',color=COLORS['force'],label='Actually executed max |delta tau|');axes[2].axhline(.01,color='gray',ls=':',label='0.01Nm display threshold');axes[2].set(ylabel='QP [Nm]')
    for index,column,bank,mult,title in [(3,0,'b_E',1.,'Available bE [J]'),(4,1,'B_H',1e3,'Human BH [mJ]')]:
        axes[index].plot(a.get('t_end',run.t),a[bank]*mult,color=COLORS['E'] if column==0 else COLORS['H'],label='Actual settled bank')
        axes[index].step(tt,reserve[:,column]*mult,where='post',color=COLORS['R'],label='Logged common backup R')
        axes[index].step(tt,raw[:,column]*mult,where='post',color=COLORS['switch'],label='Actual raw switch = R+eta')
        axes[index].step(tt,shaped[:,column]*mult,where='post',color=COLORS['QP'],label='Separately shaped QP')
        axes[index].axhline(0,color='#b45e5e',ls=':',label='Hard floor0');cap=cfg.get('b_E_cap_J',8.) if column==0 else cfg.get('H_cap_J',.008)
        axes[index].axhline(cap*mult,color='#9aa6b4',ls='--',label='Actual upper cap');axes[index].set(ylabel=title)
    axes[5].plot(run.t,a['P_a'],color=COLORS['E'],label='Actually applied actuator Pa');axes[5].plot(run.t,a['p_H'],color=COLORS['force'],label='Outgoing human pH');axes[5].set(ylabel='Raw power [W]')
    pay_t=np.r_[run.start,[p['time_s'] for p in payments],run.end];paid=np.r_[0.,np.cumsum([p['delta_J']*1e3 for p in payments])]
    axes[6].step(pay_t,np.r_[paid,paid[-1]],where='post',color='#21865e',label='Actual paid E→H jumps');axes[6].plot(a.get('t_end',run.t),np.cumsum(a['spill_H_J'])*1e3,color=COLORS['H'],label='Actual H upper spill');axes[6].set(ylabel='Bookkeeping [mJ]',xlabel='Actual simulation time [s]')
    starts=np.r_[0,np.flatnonzero(modes[1:]!=modes[:-1])+1];stops=np.r_[starts[1:],len(tt)]
    for lo,hi in zip(starts,stops):
        right=tt[hi] if hi<len(tt) else run.end
        for ax in axes:ax.axvspan(tt[lo],right,color=MODE_SHADES.get(modes[lo],'#ddd'),alpha=.12,zorder=-10)
        axes[0].text((tt[lo]+right)/2,1.01,str(modes[lo]),ha='center',fontsize=8,transform=axes[0].get_xaxis_transform())
    for episode in read(run.root/'inputs.json',[]):
        axes[1].axvspan(episode['time_s'],episode['end_s'],color=COLORS['force'],alpha=.12);axes[1].text(episode['time_s'],1.02,episode['name'],fontsize=9,transform=axes[1].get_xaxis_transform())
    for ax in axes:ax.grid(alpha=.2);ax.legend(fontsize=8,loc='upper right',ncol=3)
    fig.suptitle('Actual uninterrupted 200mm / 10N mission: physical channels, budgets and supervisor\nRaw curves; thresholds are steps at recorded packet/tick times. Reference-free modes have no desired-force target.')
    out=Path(out);out.parent.mkdir(parents=True,exist_ok=True);fig.savefig(out,dpi=145);plt.close(fig)
    metadata=dict(plot=str(out.resolve()),bytes=out.stat().st_size,sha256=sha(out),actual_interval_s=[run.start,run.end],source_physical_sha256=sha(run.root/'physical_log.npz'),reader_sha256=sha(__file__),scope='saved actual native and control records; no smoothing, dynamic replay or new experiment')
    out.with_suffix('.json').write_text(json.dumps(metadata,indent=2)+'\n');return metadata


def validate_shadow(actual,shadow,proof=None):
    """Reject an unmatched no-human trajectory rather than invent a ghost.

    NPZ state/controller arrays and control coefficients are directly checked.
    Supervisor/contact/queue equality additionally requires the owner's saved
    complete augmented-snapshot identity, which cannot be reconstructed from
    q/qd alone. This function does not execute either trajectory.
    """
    actual,shadow=Path(actual),Path(shadow)
    proof=Path(proof) if proof is not None else actual/'shadow_match.json'
    record=read(proof,{})
    left=record.get('actual_start_snapshot_sha256');right=record.get('shadow_start_snapshot_sha256')
    augmented=record.get('same_augmented_start') is True and isinstance(left,str) and len(left)==64 and all(c in '0123456789abcdef' for c in left.lower()) and left==right
    if not augmented:raise ValueError('matched shadow requires recorded equal complete augmented start identities')
    required=('plant','previous','energy','B_H','controller_blob')
    with np.load(actual/'initial.npz',allow_pickle=False) as a,np.load(shadow/'initial.npz',allow_pickle=False) as b:
        names=sorted(set(a.files)|set(b.files))
        comparisons={k:k in a and k in b and a[k].dtype==b[k].dtype and a[k].shape==b[k].shape and a[k].tobytes()==b[k].tobytes() for k in names}
        comparisons.update({k:False for k in required if k not in comparisons})
    if not all(comparisons.values()):raise ValueError('actual/shadow physical, controller or initial ledger arrays differ')
    acfg,bcfg=read(actual/'config.json',{}),read(shadow/'config.json',{})
    if not isinstance(acfg.get('circle'),dict) or acfg.get('reference_origin_m') is None or acfg.get('circle')!=bcfg.get('circle') or acfg.get('reference_origin_m')!=bcfg.get('reference_origin_m'):
        raise ValueError('actual/shadow task geometry/reference configuration differs')
    control_keys=('b_E0_J','B_H0_J','H_cap_J','B_target_J','eta_E_J','eta_H_J','lambda_H','lambda_E','gamma_E_J_s','gamma_H_J_s',
        'no_contact_dwell_s','transfer_rate_J_s','yield_s','Track_force_low_N','circle_scale','recovery_policy','brake_durations_s','brake_strategy','b_E_cap_J','force_amplitude_N')
    mismatched=[k for k in control_keys if acfg.get('config',{}).get(k)!=bcfg.get('config',{}).get(k)]
    if mismatched:raise ValueError('actual/shadow control coefficients differ: '+','.join(mismatched))
    return dict(proof_path=str(proof.resolve()),proof_sha256=sha(proof),same_augmented_start_snapshot_sha256=left,
        directly_checked_initial_arrays=comparisons,same_control_coefficients=True,owner_record=record,
        scope='direct bit equality of stored physical/controller/ledger start arrays; saved owner complete augmented identity additionally binds supervisor/contact/queue; no unpaired phase/pose substitution')


def _tool_positions(q):
    import mujoco
    from .scene import load_model,ArmIndex
    model=load_model();data=mujoco.MjData(model);arm=ArmIndex.from_model(model);site=model.site('tcp').id
    points=np.empty((len(q),3))
    for i,row in enumerate(q):data.qpos[arm.qpos_adr]=row;mujoco.mj_kinematics(model,data);points[i]=data.site_xpos[site]
    return points


def pose_deviation_plot(actual,shadow,out,*,proof=None,csv_path=None,start=None,end=None):
    """Paired exact-time no-human comparison; no ghost in the full-run video."""
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    match=validate_shadow(actual,shadow,proof);a=base.RecordedDemo(actual);b=base.RecordedDemo(shadow)
    if np.any(b.a['human_force']):raise ValueError('shadow is not a no-human input trajectory')
    common,ia,ib=np.intersect1d(a.t,b.t,assume_unique=True,return_indices=True)
    if not len(common) or ia[0]!=0 or ib[0]!=0:raise ValueError('no exact common initial native timestamp; interpolation is not permitted')
    matched_initial=float(common[0]);total_paired=len(common)
    start=matched_initial if start is None else float(start);end=float(min(a.end,b.end)) if end is None else float(end)
    if start<matched_initial-1e-9 or end>min(a.end,b.end)+1e-9 or end<=start:raise ValueError('pose comparison interval outside exact paired coverage')
    selected=(common>=start)&(common<end);common,ia,ib=common[selected],ia[selected],ib[selected]
    if not len(common):raise ValueError('empty exact-time pose comparison window')
    pa,pb=a.a['human_point'][ia],b.a['human_point'][ib];dp=pa-pb;dq=a.a['q'][ia]-b.a['q'][ib]
    xa,xb=_tool_positions(a.a['q'][ia]),_tool_positions(b.a['q'][ib]);sa,sb=aligned_signals(a),aligned_signals(b)
    cross_axis=None;cross=np.full(len(common),np.nan)
    for episode in read(a.root/'inputs.json',[]):
        axis=episode.get('cross_direction_world')
        if axis is not None and episode['time_s']<=start<=episode['end_s']:
            cross_axis=np.asarray(axis,float)
            if cross_axis.shape!=(3,) or not np.isfinite(cross_axis).all() or abs(np.linalg.norm(cross_axis)-1.)>1e-8:raise ValueError('declared cross direction must be an actual finite unit vector')
            cross=dp@cross_axis;break
    fig,axes=plt.subplots(3,2,figsize=(14,12),constrained_layout=True)
    axes[0,0].plot(pa[:,0]*1e3,pa[:,2]*1e3,color=COLORS['force'],label='Actual known material point')
    axes[0,0].plot(pb[:,0]*1e3,pb[:,2]*1e3,'--',color='#73808e',label='Matched no-human shadow')
    axes[0,0].set(xlabel='World x [mm]',ylabel='World z [mm]',title='Same body-fixed human material point');axes[0,0].axis('equal')
    axes[0,1].plot(xa[:,0]*1e3,xa[:,1]*1e3,color=COLORS['actual'],label='Actual TCP')
    axes[0,1].plot(xb[:,0]*1e3,xb[:,1]*1e3,'--',color='#73808e',label='Matched no-human TCP')
    axes[0,1].set(xlabel='World x [mm]',ylabel='World y [mm]',title='Actual recorded-pose TCP kinematics');axes[0,1].axis('equal')
    for col,name in enumerate(('x','y','z')):axes[1,0].plot(common,dp[:,col]*1e3,label=f'delta point {name}')
    axes[1,0].plot(common,np.linalg.norm(dp,axis=1)*1e3,'k',lw=1.3,label='|delta point|')
    if cross_axis is not None:axes[1,0].plot(common,cross*1e3,'--',color=COLORS['H'],lw=1.5,label='delta point dot declared cross')
    axes[1,0].set(ylabel='Actual - shadow [mm]',title='Paired material-point displacement')
    for col in range(7):axes[1,1].plot(common,np.rad2deg(dq[:,col]),label=f'q{col+1}')
    axes[1,1].set(ylabel='Actual - shadow [deg]',title='Actual joint response')
    axes[2,0].plot(common,sa['TCP_tangent_velocity_m_s'][ia]*1e3,color=COLORS['actual'],label='Actual TRUE TCP tangent progress')
    axes[2,0].plot(common,sb['TCP_tangent_velocity_m_s'][ib]*1e3,'--',color='#73808e',label='No-human TRUE TCP tangent progress')
    axes[2,0].plot(common,sa['human_velocity_along_force_m_s'][ia]*1e3,color=COLORS['force'],label='Actual vH dot force direction')
    axes[2,0].set(xlabel='Actual common time [s]',ylabel='Raw projection [mm/s]',title='Task and human points use different velocity maps')
    axes[2,1].plot(common,sa['human_force_dot_velocity_W'][ia]*1e3,color=COLORS['actual'],label='fH dot vH: robot input positive')
    axes[2,1].plot(common,sa['p_H_W'][ia]*1e3,color=COLORS['force'],label='pH: robot output positive')
    axes[2,1].set(xlabel='Actual common time [s]',ylabel='Raw power [mW]',title='Physical signed human work channel')
    for ax in axes.flat:ax.grid(alpha=.2);ax.legend(fontsize=8,loc='best')
    status='matched fresh-admission component prefix' if not a.completed else 'matched actual/no-human trajectory'
    fig.suptitle(f'Exact-state paired response: {status}\nSelected {start:.3f}–{end:.3f} s only; raw native samples, exact timestamps; no interpolation or unmatched ghost.')
    out=Path(out);out.parent.mkdir(parents=True,exist_ok=True);fig.savefig(out,dpi=150);plt.close(fig)
    csv_path=Path(csv_path) if csv_path is not None else out.with_suffix('.csv')
    # Export the RAW common control-time subset, not duplicate all native logs.
    control=np.isin(common,a.tt);ci=np.flatnonzero(control)
    tick_indices=np.searchsorted(a.tt,common+1e-9,side='right')-1
    actual_modes=np.array([a.ticks[j]['mode'] for j in tick_indices]);actual_QP=np.array([base.applied_qp_delta(a.ticks[j]) for j in tick_indices]);actual_raw_H=np.array([_vec(a.ticks[j],'raw_theta_J','theta_sw_J')[1] for j in tick_indices])
    columns=[common,actual_modes,actual_QP,a.a['B_H_start'][ia],a.a['B_H_start'][ia]-actual_raw_H,*dp.T,np.linalg.norm(dp,axis=1),cross,*dq.T,*pa.T,*pb.T,*xa[:,:2].T,*xb[:,:2].T,
        sa['TCP_tangent_velocity_m_s'][ia],sb['TCP_tangent_velocity_m_s'][ib],sa['task_tangent_velocity_m_s'][ia],sb['task_tangent_velocity_m_s'][ib],sa['human_velocity_along_force_m_s'][ia],
        sa['human_force_dot_velocity_W'][ia],sa['p_H_W'][ia],*a.a['human_force'][ia].T]
    header=['actual_time_s','actual_mode','actual_executed_QP_delta_Nm','actual_B_H_start_J','actual_H_raw_margin_J','delta_point_x_m','delta_point_y_m','delta_point_z_m','delta_point_norm_m','delta_point_declared_cross_m',*[f'delta_q{k+1}_rad' for k in range(7)],
        'actual_point_x_m','actual_point_y_m','actual_point_z_m','shadow_point_x_m','shadow_point_y_m','shadow_point_z_m',
        'actual_TCP_x_m','actual_TCP_y_m','shadow_TCP_x_m','shadow_TCP_y_m','actual_TRUE_TCP_tangent_m_s','shadow_TRUE_TCP_tangent_m_s','actual_contact_vT_tangent_m_s','shadow_contact_vT_tangent_m_s',
        'actual_vH_along_force_m_s','actual_fH_dot_vH_W','actual_pH_W','actual_fH_x_N','actual_fH_y_N','actual_fH_z_N']
    with csv_path.open('w') as stream:
        writer=csv.writer(stream);writer.writerow(header);writer.writerows(zip(*[x[ci] for x in columns]))
    metadata=dict(actual=str(Path(actual).resolve()),shadow=str(Path(shadow).resolve()),match=match,
        actual_physical_log_sha256=sha(Path(actual)/'physical_log.npz'),shadow_physical_log_sha256=sha(Path(shadow)/'physical_log.npz'),
        paired_native_samples=len(common),total_available_paired_native_samples=total_paired,matched_initial_time_s=matched_initial,requested_interval_s=[start,end],actual_native_samples=len(a.t),shadow_native_samples=len(b.t),
        actual_common_interval_s=[float(common[0]),float(common[-1])],CSV_raw_common_control_samples=len(ci),
        material_point_delta_peak_m=float(np.linalg.norm(dp,axis=1).max()),joint_delta_max_rad=float(abs(dq).max()),TCP_XY_delta_peak_m=float(np.linalg.norm((xa-xb)[:,:2],axis=1).max()),
        declared_cross_direction_world=None if cross_axis is None else cross_axis.tolist(),
        material_point_cross_abs_peak_native_m=None if cross_axis is None else float(abs(cross).max()),
        material_point_cross_abs_peak_control_m=None if cross_axis is None else float(abs(cross[ci]).max()),
        selected_actual_modes=sorted(set(actual_modes.tolist())),actual_source_complete=a.completed,
        selected_control_QP_min_Nm=float(actual_QP[ci].min()),selected_control_QP_max_Nm=float(actual_QP[ci].max()),
        selected_control_task_progress_min_m_s=float(sa['TCP_tangent_velocity_m_s'][ia][ci].min()),
        selected_control_contact_port_tangent_min_m_s=float(sa['task_tangent_velocity_m_s'][ia][ci].min()),
        actual_TCP_velocity_source=sa['TCP_velocity_source'],shadow_TCP_velocity_source=sb['TCP_velocity_source'],
        human_power_sign_closure_max_W=sa['power_sign_closure_max_W'],plot=str(out.resolve()),csv=str(csv_path.resolve()),reader_sha256=sha(__file__),
        scope='paired actual-minus-matched-no-human closed-loop trajectory response at exact common samples; excludes nonoverlap and does not claim universal causality/passivity/hardware or realtime guarantee')
    metadata['outputs']={path.name:dict(bytes=path.stat().st_size,sha256=sha(path)) for path in (out,csv_path)}
    out.with_suffix('.json').write_text(json.dumps(metadata,indent=2,allow_nan=False)+'\n');return metadata


def main(argv=None):
    p=argparse.ArgumentParser(description=__doc__);p.add_argument('--results',type=Path,required=True);p.add_argument('--out',type=Path);p.add_argument('--plot',type=Path);p.add_argument('--timeline',type=Path);p.add_argument('--fps',type=int,default=20);p.add_argument('--start',type=float);p.add_argument('--end',type=float);p.add_argument('--playback-rate',type=float,default=1.);p.add_argument('--stills-dir',type=Path);p.add_argument('--times',help='comma-separated actual simulation timestamps for existing-pose PNGs');p.add_argument('--shadow',type=Path);p.add_argument('--shadow-proof',type=Path);p.add_argument('--pose-plot',type=Path);p.add_argument('--csv',type=Path)
    a=p.parse_args(argv)
    if a.out:print(json.dumps(render(a.results,a.out,fps=a.fps,start=a.start,end=a.end,playback_rate=a.playback_rate)))
    if a.plot:print(json.dumps(plot_signals(a.results,a.plot,start=a.start,end=a.end)))
    if a.timeline:print(json.dumps(plot_timeline(a.results,a.timeline)))
    if a.stills_dir:print(json.dumps(dict(stills=render_stills(a.results,a.stills_dir,[float(t) for t in a.times.split(',')]))))
    if a.pose_plot:
        if not a.shadow:p.error('--pose-plot requires --shadow and exact augmented-state proof')
        print(json.dumps(pose_deviation_plot(a.results,a.shadow,a.pose_plot,proof=a.shadow_proof,csv_path=a.csv,start=a.start,end=a.end)))
    if not a.out and not a.plot and not a.timeline and not a.stills_dir and not a.pose_plot:p.error('select --out, --plot, --timeline, --pose-plot or --stills-dir')


if __name__=='__main__':main()
