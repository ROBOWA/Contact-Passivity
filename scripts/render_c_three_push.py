"""Recorded continuous ON/OFF push-aligned movie; no controller or integration.

Each panel shows exact actual left-native poses. Independent onset/recovery
alignment, accelerated idle, missing rounds and paused panels are explicit.
"""
import json
from pathlib import Path

import numpy as np
from PIL import Image,ImageDraw

from scripts.audit_c_three_push import OUT,load,push,read,write,sha
from scripts.render_c_force_field_videos import Scene,Chart,encode,text,FPS,BLUE,ORANGE,INK,MUTED,MAGENTA


class MovieRun:
    def __init__(self,run):
        self.source=run;self.key=run['arm'];self.root=run['path'];self.cfg=run['cfg'];self.a=run['a'];self.t=self.a['t']
        self.norm=run['norm'];self.Fn=self.a['task_force'][:,2];self.modes=run['modes'];self.d={'target':run['target']}
    def index(self,t):return max(0,min(len(self.t)-1,int(np.searchsorted(self.t,t,side='right')-1)))
    def record(self,i):
        return dict(run=self.key,native_index=i,native_time_s=float(self.t[i]),mode=str(self.modes[i]),
            table_Fn_N=float(self.Fn[i]),human_force_norm_N=float(self.norm[i]),
            human_force_world_N=self.a['human_force'][i].tolist(),point_world_m=self.a['human_point'][i].tolist(),
            point_velocity_world_m_s=self.a['human_velocity'][i].tolist(),available_E_J=float(self.a['b_E'][i]),H_mJ=float(self.a['B_H'][i]*1000))


class ForceScene(Scene):
    def __init__(self,*args,**kwargs):
        super().__init__(*args,**kwargs)
        # Fixed in BOTH arms/all rounds; this view exposes the actual planar
        # force direction instead of looking almost directly along it.
        self.camera.azimuth=45.
    def project(self,point):
        c0,c1=self.renderer.scene.camera[0],self.renderer.scene.camera[1]
        rel=point-.5*(c0.pos+c1.pos);forward=np.asarray(c0.forward);up=np.asarray(c0.up);right=np.cross(forward,up)
        scale=self.height*c0.frustum_near/(c0.frustum_top-c0.frustum_bottom);depth=rel@forward
        return np.array([self.width/2+(rel@right)/depth*scale,self.height/2-(rel@up)/depth*scale])
    def render(self,i):
        image=super().render(i);force=self.run.a['human_force'][i];norm=float(np.linalg.norm(force))
        if norm>1e-9:
            point=self.run.a['human_point'][i];delta=force*min(.05,.12/norm)
            a,b=self.project(point),self.project(point+delta);d=ImageDraw.Draw(image)
            d.line([tuple(a),tuple(b)],fill=MAGENTA,width=3)
            v=b-a;length=np.linalg.norm(v)
            if length>2:
                u=v/length;n=np.array([-u[1],u[0]]);head=min(10.,length*.4)
                d.polygon([tuple(b),tuple(b-head*u+.45*head*n),tuple(b-head*u-.45*head*n)],fill=MAGENTA)
        return image


def chart_pair(chart,clocks):
    image=chart.base.copy();d=ImageDraw.Draw(image);left,right,top,bottom=chart.box
    for t,color in zip(clocks,[BLUE,ORANGE]):
        if t is None:continue
        x=int(np.clip(chart.xy(t,chart.limits[0])[0],left,right));d.line((x,top,x,bottom),fill=color,width=2)
    return image


def timeline(run,p):
    if not p['reached']:return dict(start=float(run.t[-1]),stop=float(run.t[-1]),duration=0.,frozen=True)
    start=p['start_s'];end=p['protocol_end_s'];nexts=[e['time_s'] for e in run.source['inputs'] if e['time_s']>start+1e-6]
    stop=min(nexts+[float(run.t[-1])])
    if nexts:stop=max(start,min(stop-.001,float(run.t[-1])))
    return dict(start=start,stop=stop,duration=end-start,frozen=False)


def frames(runs):
    for ordinal,name in enumerate(['weak','medium','strong'],1):
        pushes=[push(r.source,name) for r in runs];time=[timeline(r,p) for r,p in zip(runs,pushes)]
        present=[p for p in pushes if p['reached']]
        if not present:continue
        duration=max(p['protocol_end_s']-p['start_s'] for p in present)
        interaction_end=duration+.6;pre=.15
        # A fixed common onset clock for interaction, then explicitly independent
        # recovery compression; pauses are frozen actual rows with visible labels.
        n_interaction=int(np.ceil((pre+interaction_end)*FPS/.25))
        segments=[('interaction',n_interaction),('recovery_compressed',60),('round_readback_PAUSED',30)]
        axes=[];curves=[]
        for r,p,tm in zip(runs,pushes,time):
            if p['reached']:
                axis=np.asarray(p['fixed_axis_world']);i0=r.index(p['start_s']);disp=(r.a['human_point']-r.a['human_point'][i0])@axis*1000
                relative=r.t-p['start_s'];upper=tm['stop']-tm['start']
                mask=(relative>=-pre)&(relative<=upper)
            else:
                disp=np.zeros(len(r.t));relative=r.t-r.t[-1];mask=np.zeros(len(r.t),bool);mask[-1]=True;upper=interaction_end
            curves.append((relative,disp,mask,upper))
        plot_end=max(interaction_end,max(c[3] for c in curves))
        fmax=max(1e-3,max(float(r.norm[c[2]].max()) for r,c in zip(runs,curves)))*1.15
        fnmax=max(20.,max(float(r.Fn[c[2]].max()) for r,c in zip(runs,curves))*1.1)
        all_disp=np.concatenate([c[1][c[2]] for c in curves]);dmin,dmax=float(all_disp.min()),float(all_disp.max());pad=max(.2,(dmax-dmin)*.1)
        specs=[('Actual human force [N]',(0,fmax),[r.norm for r in runs],None),
               ('link4 / input-axis [mm]',(dmin-pad,dmax+pad),[c[1] for c in curves],None),
               ('Actual table Fn [N]',(0,fnmax),[r.Fn for r in runs],15),
               ('Actual human tank H [mJ]',(0,8.4),[r.a['B_H']*1000 for r in runs],None)]
        charts=[Chart(320,184,title,-pre,plot_end,limits,
                      [(c[0][c[2]],values[c[2]],c0) for c,values,c0,p in zip(curves,ys,[BLUE,ORANGE],pushes) if p['reached']],reference=ref)
                for title,limits,ys,ref in specs]
        scenes=[ForceScene(r,640,314) for r in runs]
        try:
            for segment,nframes in segments:
                for n in range(nframes):
                    if segment=='interaction':rel=-pre+n*.25/FPS
                    elif segment=='recovery_compressed':rel=None
                    else:rel=None
                    canvas=Image.new('RGB',(1280,720),'#f3f6f9');draw=ImageDraw.Draw(canvas)
                    title=f'C soft material-point field | PUSH {ordinal}/3 {name.upper()} | A frozen recipe 09ce00a'
                    text(draw,(14,7),title,21,bold=True)
                    label=('0.25x | independent actual push onsets aligned' if segment=='interaction' else
                           'INDEPENDENT RECOVERY COMPRESSION | each panel native clock/rate shown' if segment=='recovery_compressed' else
                           'PAUSED ROUND READBACK | 1 video second; each panel frozen at its actual covered endpoint')
                    text(draw,(14,39),label,15,'#95432a',True)
                    samples=[];relative_clocks=[]
                    for k,(r,p,tm,scene,color) in enumerate(zip(runs,pushes,time,scenes,[BLUE,ORANGE])):
                        x=k*640;paused=not p['reached']
                        if not p['reached']:requested=tm['stop'];rate=0.;status='PUSH NOT REACHED / actual prefix ended'
                        elif segment=='interaction':
                            desired=tm['start']+rel;requested=min(tm['stop'],max(float(r.t[0]),desired));paused=requested<desired-1e-9
                            rate=0. if paused else .25;status='PAUSED: end of available round' if paused else 'actual interaction/release'
                        elif segment=='recovery_compressed':
                            lo=min(tm['stop'],tm['start']+interaction_end);rate=max(0.,(tm['stop']-lo)/2.)
                            requested=lo+n/FPS*rate;status='idle/recovery accelerated' if rate>1 else 'actual recovery / wait'
                            paused=rate==0
                        else:requested=tm['stop'];rate=0.;paused=True;status='PAUSED actual round endpoint'
                        i=r.index(requested);sample=r.record(i);sample.update(requested_native_time_s=float(requested),playback_rate=float(rate),paused=paused,push_reached=p['reached'])
                        displacement=float((r.a['human_point'][i]-r.a['human_point'][r.index(p['start_s'])])@np.asarray(p['fixed_axis_world'])*1000) if p['reached'] else None
                        sample['fixed_axis_displacement_from_push_onset_mm']=displacement
                        samples.append(sample);relative_clocks.append(float(r.t[i]-tm['start']) if p['reached'] else None)
                        canvas.paste(scene.render(i),(x,134))
                        text(draw,(x+12,67),f'{r.key} | {r.modes[i]} | t={r.t[i]:.6f}s | {rate:g}x'+(' PAUSED' if paused else ''),16,color,True)
                        text(draw,(x+12,92),f'|fH|={r.norm[i]:.3f}N  Fn={r.Fn[i]:.2f}N  H={r.a["B_H"][i]*1000:.2f}mJ  E={r.a["b_E"][i]:.3f}J  dx={displacement:+.2f}mm' if displacement is not None else f'|fH|={r.norm[i]:.3f}N  Fn={r.Fn[i]:.2f}N  H={r.a["B_H"][i]*1000:.2f}mJ',13)
                        tick=r.source['ticks'][i//4];active=bool(tick.get('qp',{}).get('objective',{}).get('field',{}).get('active'))
                        if not p['reached']:line='NOT REACHED: '+str(p['reason'])[:75]
                        else:
                            cost_label=('field cost ACTIVE in Track' if active else 'field OFF/inactive') if r.modes[i]=='Track' else ('stored Track-planned command; no new field solve' if active else f'{r.modes[i]}: no new field solve')
                            line=f'{status}; push-relative {r.t[i]-tm["start"]:+.3f}s | '+cost_label
                        text(draw,(x+12,115),line,12,'#9f3430' if not p['reached'] else INK)
                    for k,chart in enumerate(charts):canvas.paste(chart_pair(chart,relative_clocks),(k*320,455))
                    text(draw,(14,645),'Blue OFF (A actual) / orange C ON | Same hand law; realized forces may differ | 15N native advisory; affine hard target',13)
                    gap=[]
                    for r,p,tm in zip(runs,pushes,time):
                        if p['reached']:gap.append(f'{r.key}: recovery/idle to next admission or end {max(0.,tm["stop"]-p["protocol_end_s"]):.3f}s')
                        else:gap.append(f'{r.key}: {name} not admitted')
                    text(draw,(14,670),' | '.join(gap),14,'#95432a',True)
                    text(draw,(14,697),'Two continuous histories; pre-first-push 30s quiet prefix omitted. Force ON robot: arrow .05m/N, cap.12m; exact link4 point.',12,MUTED)
                    yield canvas,dict(segment=f'{name}_{segment}',playback_rate=.25 if segment=='interaction' else 0.,
                        requested_native_time_s=samples[0]['requested_native_time_s'],actual_rows=samples,
                        alignment='independent actual onset alignment; separate per-arm clock/rate; labeled freezes',push=name)
        finally:
            for scene in scenes:scene.close()


def main():
    off,on=MovieRun(load('OFF')),MovieRun(load('ON'))
    target=OUT/'videos';target.mkdir(exist_ok=True);(target/'work').mkdir(exist_ok=True)
    helper=ROOT_HELPER=Path(__file__).resolve().parents[1]/'results/track-compliance/outputs/force_field_v1/videos/work/media_helper'
    decoder=helper.with_name('decode_selected');assert helper.exists() and decoder.exists()
    result=encode(target,'C_A_three_pushes_ON_OFF.mp4',helper,decoder,frames([off,on]))
    result.update(scope='actual continuous A field OFF vs isolated A+C field ON; per-push onset/recovery alignment explicitly labeled',
        source_metrics_sha256=sha(OUT/'METRICS.json'),renderer_sha256=sha(__file__),
        force_arrow=dict(world_m_per_N=.05,maximum_m=.12,minimum_m=0.,scope='actual force ON robot, projected at exact physical material point; can show through geometry'),
        camera=dict(lookat=[.27,0.,.34],distance=1.45,azimuth=45.,elevation=-24.),
        scene_displacement_scale=1.,source_commits=dict(A='09ce00a528a7f326b489e076f538d1dd352319ed',C_field='ee50a5c0c86e44f20886e9a541b4cbd2cf964bf3'))
    write(target/'VIDEO.json',result)


if __name__=='__main__':main()
