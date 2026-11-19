"""One active-only native compilation from independent Stage13 actual runs.

Each encoded frame is mapped to a complete executed native substep inside an
independently scheduled human window with measured ||F||>tolerance. No dynamics,
interpolation, inactive transition frame, title card, fade or synthetic endpoint.
"""
from __future__ import annotations

import argparse
import csv
import hashlib
import json
from pathlib import Path
import shutil
import subprocess
import time

import numpy as np
from PIL import Image,ImageDraw

from . import continuous_demo_visuals as base
from . import stage10_visuals as visual
from .stage11_visuals import validate_gravity_channels


SELECTED_SWIFT = r'''
import Foundation
import AVFoundation
import ImageIO
import CoreImage
let a=CommandLine.arguments
let asset=AVURLAsset(url:URL(fileURLWithPath:a[1]))
let folder=URL(fileURLWithPath:a[2],isDirectory:true)
try FileManager.default.createDirectory(at:folder,withIntermediateDirectories:true)
let indices=Set(a[3].split(separator:",").map{Int($0)!});let fps=Double(a[4])!
let track=asset.tracks(withMediaType:.video).first!
let reader=try AVAssetReader(asset:asset)
let output=AVAssetReaderTrackOutput(track:track,outputSettings:[kCVPixelBufferPixelFormatTypeKey as String:kCVPixelFormatType_32ARGB])
reader.add(output);reader.startReading();let context=CIContext();var frame=0
var rows:[[String:Any]]=[]
while let sample=output.copyNextSampleBuffer() {
  if indices.contains(frame) {
    let requested=Double(frame)/fps;let seconds=CMTimeGetSeconds(CMSampleBufferGetPresentationTimeStamp(sample))
    guard abs(seconds-requested)<0.00001 else {fatalError("unexpected sequential frame PTS \(frame):\(seconds) vs \(requested)")}
    let pixel=CMSampleBufferGetImageBuffer(sample)!
    let image=CIImage(cvPixelBuffer:pixel);let cg=context.createCGImage(image,from:image.extent)!
    let url=folder.appendingPathComponent(String(format:"decoded_%06d.png",frame))
    let target=CGImageDestinationCreateWithURL(url as CFURL,"public.png" as CFString,1,nil)!
    CGImageDestinationAddImage(target,cg,nil);CGImageDestinationFinalize(target)
    rows.append(["encoded_frame":frame,"requested_video_time_s":requested,"actual_video_time_s":seconds,"path":url.path])
  }
  frame += 1
}
guard reader.status == .completed && rows.count == indices.count else {fatalError("incomplete index decode")}
let data=try JSONSerialization.data(withJSONObject:rows,options:[.sortedKeys])
print(String(data:data,encoding:.utf8)!)
'''


def sha(path):
    h=hashlib.sha256()
    with Path(path).open('rb') as stream:
        for block in iter(lambda:stream.read(8*1024*1024),b''):h.update(block)
    return h.hexdigest()


def active_schedule(mask,t,t_end,*,fps=20,playback_rate=.25):
    """Uniform native-index stride per contiguous actual active bout.

    The final sample is never appended/repeated to pad a shot. Encoded frames
    all come from the supplied active mask; the full active source interval is
    retained as metadata, separate from the sampled last displayed timestamp.
    """
    t,t_end=np.asarray(t,float),np.asarray(t_end,float);mask=np.asarray(mask,bool)
    if t.ndim!=1 or t_end.shape!=t.shape or mask.shape!=t.shape or not len(t):
        raise ValueError('aligned nonempty native arrays required')
    if not np.isfinite(t).all() or not np.isfinite(t_end).all() or np.any(np.diff(t)<=0):
        raise ValueError('finite strictly increasing native clock required')
    dt=float(np.median(t_end-t))
    if dt<=0 or np.max(abs((t_end-t)-dt))>1e-9 or np.max(abs(np.diff(t)-dt),initial=0.)>1e-9:
        raise ValueError('complete uniform native substeps required')
    if fps!=int(fps) or fps<=0 or not np.isfinite(playback_rate) or playback_rate<=0:
        raise ValueError('positive integer fps and playback rate required')
    stride_float=playback_rate/(fps*dt);stride=int(round(stride_float))
    if stride<1 or abs(stride-stride_float)>1e-6:
        raise ValueError('playback sampling must be an integer native-step stride')
    ids=np.flatnonzero(mask);bouts=[]
    for group in np.split(ids,np.flatnonzero(np.diff(ids)>1)+1):
        if not len(group):continue
        selected=group[::stride]
        assert np.all(mask[selected]) and len(np.unique(selected))==len(selected)
        bouts.append(dict(first_native_index=int(group[0]),last_native_index=int(group[-1]),
            source_start_s=float(t[group[0]]),source_end_s=float(t_end[group[-1]]),
            active_native_samples=len(group),sampled_indices=selected,
            sampled_first_s=float(t[selected[0]]),sampled_last_s=float(t[selected[-1]]),
            frames=len(selected),native_stride=stride,encoded_duration_s=len(selected)/fps))
    return bouts


def exact_frame(run,index):
    """Construct from the exact validated native index, never left-search again."""
    i=int(index);a=run.a;t=float(run.t[i]);row=run.tick(t)
    return dict(index=i,t=t,requested=t,q=a['q'][i],row=row,mode=row.get('mode','unlogged'),
        Fn=float(a['task_force'][i,2]),force=a['human_force'][i],point=a['human_point'][i],
        pH=float(a['p_H'][i]),Ec=float(a.get('E_c_start',a['E_c'])[i]),
        BH=float(a.get('B_H_start',a['B_H'])[i]),qp=base.applied_qp_delta(row),
        qp_deviation_source=base.qp_deviation_source(row))


def _vec(row,key):
    value=np.asarray(row.get(key,[np.nan,np.nan]),float)
    return value if value.shape==(2,) else np.full(2,np.nan)


def force_arrow_points(point,force,outward_normal):
    """True-point attachment with unchanged raw force direction and upper cap."""
    point,force,normal=map(lambda x:np.asarray(x,float),(point,force,outward_normal))
    if any(x.shape!=(3,) or not np.isfinite(x).all() for x in (point,force,normal)):
        raise ValueError('finite 3D point/force/normal required')
    delta=base.display_force_vector(force,.10,.15)
    return (point-delta,point) if force@normal<0 else (point,point+delta)


def selected_preview_frames(shots,total):
    ids={0,total-1}
    for shot in shots:
        lo,hi=shot['compiled_frame_start'],shot['compiled_frame_stop']
        if not 0<=lo<hi<=total:raise ValueError('valid nonempty encoded shot required')
        ids.update([lo,(lo+hi-1)//2,hi-1])
        for guard in shot.get('guard_bracketing_encoded_frames',[]):
            ids.add(guard['before_frame'])
            if guard['at_or_after_frame'] is not None:ids.add(guard['at_or_after_frame'])
    return sorted(ids)


def held_window_curve(times,values,start,end):
    """Clip a recorded sample/hold channel, carrying only its known past value."""
    times,values=np.asarray(times,float),np.asarray(values,float)
    if times.shape!=values.shape or times.ndim!=1 or np.any(np.diff(times)<=0):
        raise ValueError('aligned increasing held-channel samples required')
    first=int(np.searchsorted(times,start,side='right')-1)
    inside=np.flatnonzero((times>=start)&(times<=end))
    tx=times[inside].tolist();y=values[inside].tolist()
    if first>=0 and (not tx or tx[0]>start):tx.insert(0,float(start));y.insert(0,float(values[first]))
    last=int(np.searchsorted(times,end,side='right')-1)
    if last>=0 and (not tx or tx[-1]<end):tx.append(float(end));y.append(float(values[last]))
    return np.asarray(tx),np.asarray(y)


class ActiveLayout(visual.PresentationLayout):
    """Truthful account plots, fixed cross-case scales, same active window."""
    def __init__(self,run,start,end,case,scales,force_tolerance_N=.001):
        self.case,self.scales=case,scales
        self.force_tolerance_N=force_tolerance_N
        super().__init__(run,start,end)
        a=run.a
        # Match cursor/chamber semantics exactly: settled balance BEFORE this
        # native step, at the same timestamp as applied force/pose.
        E=a.get('E_c_start',a['E_c'])-run.Emin;H=a.get('B_H_start',a['B_H'])*1e3
        specs=[('Actual normal force [N]',[(run.t,a['task_force'][:,2],visual.INK,'Fn',False),
                  (run.tt,self.fd,visual.COLORS['reference'],'active Fd',True),
                  (np.array([start,end]),np.array([15.,15.]),'#a64b4b','15N cap',False)]),
            ('Actually applied QP deviation [Nm]',[(run.tt,self.delta,visual.COLORS['force'],'max |delta tau|',True)]),
            ('Gravity-settled available E [J]',[(run.t,E,visual.COLORS['E'],'E',False),
                 (run.tt,self.raw[:,0],visual.COLORS['switch'],'RAW switch',True),
                 (run.tt,self.shaped[:,0],visual.COLORS['QP'],'QP shaping',True)]),
            ('Human available H [mJ]',[(run.t,H,visual.COLORS['H'],'H',False),
                 (run.tt,self.raw[:,1]*1e3,visual.COLORS['switch'],'RAW switch',True),
                 (run.tt,self.shaped[:,1]*1e3,visual.COLORS['QP'],'QP shaping',True)])]
        self.panels=[self._chart(title,curves,n) for n,(title,curves) in enumerate(specs)]

    def _chart(self,title,curves,n):
        w,h=425,141;left,right,top,bottom=47,414,39,117
        image=Image.new('RGB',(w,h),'white');d=ImageDraw.Draw(image)
        d.text((9,6),title,font=base._font(12,True),fill=visual.INK)
        lo,hi=0.,float(self.scales[n]);span=max(self.end-self.start,1e-9)
        def xy(t,y):return left+(np.asarray(t)-self.start)/span*(right-left),bottom-(np.asarray(y)-lo)/(hi-lo)*(bottom-top)
        for f in (0.,.5,1.):
            py=bottom-f*(bottom-top);d.line((left,py,right,py),fill=visual.GRID)
            d.text((3,py-6),f'{lo+f*(hi-lo):.3g}',font=self.small,fill=visual.MUTED)
            px=left+f*(right-left);d.line((px,top,px,bottom),fill=visual.GRID)
            label=f'{self.start+f*span:.3f}';x=min(w-d.textlength(label,font=self.small)-2,max(1,px-d.textlength(label,font=self.small)/2))
            d.text((x,121),label,font=self.small,fill=visual.MUTED)
        if n in (2,3):d.line((left,bottom,right,bottom),fill='#a34a4a',width=1)
        layer=Image.new('RGBA',(w,h),(0,0,0,0));ld=ImageDraw.Draw(layer);legend=left
        for times,ys,color,label,step in curves:
            times,ys=np.asarray(times),np.asarray(ys)
            if step:times,ys=held_window_curve(times,ys,self.start,self.end)
            valid=np.isfinite(times)&np.isfinite(ys)&(times>=self.start-1e-9)&(times<=self.end+1e-9)
            ids=np.flatnonzero(valid)
            for group in np.split(ids,np.flatnonzero(np.diff(ids)>1)+1):
                if not len(group):continue
                x,y=xy(times[group],ys[group]);points=[]
                for k,(xx,yy) in enumerate(zip(x,y)):
                    if step and k:points.append((float(xx),float(y[k-1])))
                    points.append((float(xx),float(yy)))
                if len(points)>1:ld.line(points,fill=color,width=2)
            d.text((legend,24),label,font=self.small,fill=color);legend+=d.textlength(label,font=self.small)+11
        return image,layer,(left,right,top,bottom)

    def compose(self,scene,frame,backend,segment,total_segments,digest,tcp_trace=None,playback_rate=.25):
        result=super().compose(scene,frame,backend,segment,total_segments,digest,tcp_trace,playback_rate)
        image=Image.fromarray(result);d=ImageDraw.Draw(image);c=self.case
        d.rectangle((0,0,1279,44),fill='#20334b')
        site=c.get('site',{});body=site.get('body',self.cfg.get('human_body','?'))
        title=f"Stage13 | {c['case_id']} | {c.get('site_id',body)} {body} | {c.get('direction_id','?')} {c.get('direction_label','')} | ACTIVE ONLY | {playback_rate:g}x"
        d.text((13,10),title,font=base._font(16,True),fill='white')
        local=np.asarray(site.get('local_m',self.cfg.get('human_local')),float)
        direction=np.asarray(c.get('direction_world',[np.nan]*3),float)
        d.rectangle((321,500,635,665),fill='white')
        d.text((327,507),f"Actual force at {body} surface point",font=base._font(12,True),fill=visual.INK)
        d.text((327,530),'local [mm]: '+', '.join(f'{v:+.2f}' for v in local*1e3),font=base._font(10),fill=visual.MUTED)
        d.text((327,549),'command dir: '+', '.join(f'{v:+.3f}' for v in direction),font=base._font(10),fill=visual.MUTED)
        d.text((327,569),'Virtual planar Kelvin-Voigt hand',font=base._font(11,True),fill=visual.INK)
        d.text((327,589),f"phase: {c.get('phase_id','main')} | Track force floor OFF",font=base._font(10),fill=visual.MUTED)
        failed=self.run.summary.get('first_failure')
        label='FAILED actual prefix' if failed is not None else 'Independent bounded actual trial'
        d.text((327,610),label,font=base._font(11,True),fill='#a64b4b' if failed else visual.INK)
        d.text((327,631),'No gap/title/fade or after-halt frame',font=base._font(10),fill=visual.MUTED)
        d.rectangle((0,671,1279,719),fill=visual.BG)
        d.text((12,675),f"ACTIVE = known window & |actual F|>{self.force_tolerance_N:g}N, complete executed samples. E/H plots: same window, orange RAW switch; teal shaping.",font=base._font(10),fill=visual.MUTED)
        d.text((12,696),'Force ON robot: inward arrow TIP / outward arrow ORIGIN at true point, 0.10m/N cap0.15m. Actual poses; no ghost. H is separate.',font=base._font(10),fill=visual.MUTED)
        return np.asarray(image)


class ExactScene(base.NativeScene):
    name='Archived native MuJoCo model / recorded executed poses'
    def __init__(self,run,model_path,site,width=730,height=470):
        import mujoco
        from .scene import ArmIndex
        self.mj,self.run,self.width,self.height=mujoco,run,width,height
        self.model=mujoco.MjModel.from_binary_path(str(model_path));self.arm=ArmIndex.from_model(self.model)
        self.data=mujoco.MjData(self.model);self.renderer=mujoco.Renderer(self.model,width=width,height=height,max_geom=12000)
        self.camera=mujoco.MjvCamera();self.camera.lookat[:]=[.4,.02,.32];self.camera.distance=1.6
        self.camera.azimuth=135.;self.camera.elevation=-24.;self.path=[]
        self.site=site;self.point_mapping_error_max_m=0.
    def pose(self,frame):
        tcp=super().pose(frame);bid=self.model.body(self.site['body']).id
        point=self.data.xpos[bid]+self.data.xmat[bid].reshape(3,3)@np.asarray(self.site['local_m'])
        error=float(abs(point-frame['point']).max());self.point_mapping_error_max_m=max(error,self.point_mapping_error_max_m)
        if error>1e-9:raise ValueError('actual rendered material point does not match applied native port')
        return tcp
    def render(self,frame):
        tcp=self.pose(frame);self.path.append(tcp);self.renderer.update_scene(self.data,camera=self.camera)
        if self.run.circle is not None:
            circle=self.run.circle;theta=np.linspace(0,2*np.pi,97);center=circle['center'].copy();center[2]=tcp[2]
            pts=center+circle['radius']*np.c_[np.cos(theta),np.sin(theta),np.zeros(len(theta))]
            for a,b in zip(pts[:-1],pts[1:]):self._line(a,b,[1.,.68,.08,1.],.0015)
        for a,b in zip(self.path[:-1],self.path[1:]):self._line(a,b,[.08,.85,.88,1.],.002)
        point,force=frame['point'],frame['force']
        body=self.model.body(self.site['body']).id
        normal=self.data.xmat[body].reshape(3,3)@np.asarray(self.site.get('normal_local',[0.,0.,0.]))
        arrow_start,arrow_end=force_arrow_points(point,force,normal)
        self._line(arrow_start,arrow_end,[1.,.08,.5,1.],.006,True)
        scene,mj=self.renderer.scene,self.mj
        if scene.ngeom<scene.maxgeom:
            geom=scene.geoms[scene.ngeom]
            mj.mjv_initGeom(geom,mj.mjtGeom.mjGEOM_SPHERE,np.array([.005,.005,.005]),point,np.eye(3).ravel(),np.array([1.,.08,.5,1.]))
            scene.ngeom+=1
        return Image.fromarray(self.renderer.render()),tcp


def _sources(run):
    return {name:dict(path=str((run.root/name).resolve()),bytes=(run.root/name).stat().st_size,sha256=sha(run.root/name))
        for name in ('physical_log.npz','ticks.json','events.json','inputs.json','summary.json','config.json','native_model.mjb') if (run.root/name).exists()}


def _result(summary):
    return {key:summary.get(key) for key in ('passed','first_failure','duration_s','end_time_s',
        'final_mode','minimum_balances_J','actual_H_guard_observed','first_H_guard','input_window_completed')}


def prepare_case(case,*,force_tolerance_N=1e-6,fps=20,playback_rate=.25):
    from .stage13_evidence import active_samples
    root=Path(case['run_path'])
    if not (root/'physical_log.npz').exists():return None,dict(case_id=case['case_id'],status='no_executed_native_log',frames=0)
    with np.load(root/'physical_log.npz',allow_pickle=False) as saved:
        if 't' in saved and not len(saved['t']):return None,dict(case_id=case['case_id'],status='no_executed_native_samples',frames=0)
    run=base.RecordedDemo(root);validate_gravity_channels(run.a,run.config)
    inputs=base.read_json(root/'inputs.json',[])
    mask=active_samples(run.t,run.a['t_end'],run.a['human_force'],inputs,tolerance_N=force_tolerance_N)
    modes=np.array([run.tick(float(t)).get('mode') for t in run.t])
    mask &= modes!='Halted'
    bouts=active_schedule(mask,run.t,run.a['t_end'],fps=fps,playback_rate=playback_rate)
    cfg=run.config.get('config',{});site=case['site']
    if cfg.get('human_body')!=site['body'] or not np.array_equal(np.asarray(cfg.get('human_local')),np.asarray(site['local_m'])):
        raise ValueError('case label site differs from executed observer/controller mapping')
    for ep in inputs:
        if ep.get('body')!=site['body'] or not np.array_equal(np.asarray(ep.get('local')),np.asarray(site['local_m'])):
            raise ValueError('case input site differs from video label')
    if not bouts:return None,dict(case_id=case['case_id'],status='no_active_nonzero_complete_native_substep',frames=0,source_summary=_result(run.summary))
    return (run,mask,bouts),None


def compile_video(plan_path,out,*,fps=20,playback_rate=.25,force_tolerance_N=1e-6,work_dir=None):
    """Exactly one output MP4, concatenating active shot frames directly."""
    plan_path,out=Path(plan_path),Path(out)
    if out.exists():raise FileExistsError(out)
    work=Path(work_dir) if work_dir else out.parent/'video_work'
    work.mkdir(parents=True,exist_ok=False);out.parent.mkdir(parents=True,exist_ok=True)
    plan=json.loads(plan_path.read_text());cases=plan['cases'];started=time.perf_counter()
    prepared=[];omitted=[];scales=[15.5,.5,2.3,8.5]
    for case in cases:
        item,empty=prepare_case(case,force_tolerance_N=force_tolerance_N,fps=fps,playback_rate=playback_rate)
        if empty is not None:omitted.append(empty);continue
        run,mask,bouts=item;raw=np.array([_vec(row,'raw_theta_J') for row in run.ticks]);dd=np.array([base.applied_qp_delta(row) for row in run.ticks])
        scales[0]=max(scales[0],float(run.a['task_force'][mask,2].max())*1.05)
        scales[1]=max(scales[1],float(np.nanmax(dd,initial=0.))*1.08)
        scales[2]=max(scales[2],float(run.a['b_E'][mask].max())*1.08,float(np.nanmax(raw[:,0],initial=0.))*1.08)
        scales[3]=max(scales[3],float(np.nanmax(raw[:,1],initial=0.))*1080.)
        prepared.append((case,run,mask,bouts))
    if not prepared:raise ValueError('no genuinely executed active nonzero frames; no dummy clip created')
    encoder=base.find_ffmpeg();helper=work/'encode.swift';partial=work/'compilation.partial.mp4'
    if encoder:
        command=[encoder,'-n','-hide_banner','-loglevel','error','-f','rawvideo','-pix_fmt','rgb24','-s','1280x720','-r',str(fps),'-i','pipe:0','-an','-c:v','libx264','-preset','fast','-crf','22','-pix_fmt','yuv420p','-movflags','+faststart',str(partial)]
    else:
        if not shutil.which('swift'):raise RuntimeError('local ffmpeg or Swift/AVFoundation required')
        helper.write_text(base.SWIFT_HELPER);command=[shutil.which('swift'),str(helper),'encode',str(partial.resolve()),'1280','720',str(fps)]
    process=subprocess.Popen(command,stdin=subprocess.PIPE,stdout=subprocess.PIPE,stderr=subprocess.PIPE)
    frames_csv=out.with_suffix('.frames.csv');shots=[];count=0;model_errors={};poster=work/'first_encoded_source.png'
    originals=(base.FORCE_ARROW_DISPLAY_OFFSET_M,base.FORCE_ARROW_SCALE_M_PER_N,base.FORCE_ARROW_MAX_LENGTH_M)
    base.FORCE_ARROW_DISPLAY_OFFSET_M=(0.,0.,0.);base.FORCE_ARROW_SCALE_M_PER_N=.10;base.FORCE_ARROW_MAX_LENGTH_M=.15
    try:
        with frames_csv.open('x',newline='') as stream:
            writer=csv.writer(stream);writer.writerow(['compiled_frame','compiled_time_s','case_id','site_id','body','direction_id','shot','source_native_index','actual_sim_time_s','actual_step_end_s','mode','window_active_and_nonzero','force_norm_N','force_x_N','force_y_N','force_z_N','pH_W','available_E_start_J','H_start_J','raw_E_switch_J','raw_H_switch_J','QP_Nm','site_mapping_error_m','playback_rate'])
            for case,run,mask,bouts in prepared:
                model_path=run.root/'native_model.mjb';scene=ExactScene(run,model_path,case['site'])
                try:
                    for bout_no,bout in enumerate(bouts):
                        scene.path.clear();layout=ActiveLayout(run,bout['source_start_s'],bout['source_end_s'],case,scales,force_tolerance_N)
                        shot_start=count
                        for index in bout['sampled_indices']:
                            if not mask[index]:raise ValueError('inactive encoded frame rejected')
                            frame=exact_frame(run,index)
                            if np.linalg.norm(frame['force'])<=force_tolerance_N or frame['mode']=='Halted':raise ValueError('zero/inactive/after-halt frame rejected')
                            raw=_vec(frame['row'],'raw_theta_J')
                            if not np.isfinite(raw[1]):raise ValueError('actual H raw switch unavailable in an active clip')
                            rgb,_=scene.render(frame);image=layout.compose(rgb,frame,scene.name,bout_no,len(bouts),True,scene.path,playback_rate)
                            process.stdin.write(image.tobytes())
                            writer.writerow([count,count/fps,case['case_id'],case.get('site_id'),case['site']['body'],case.get('direction_id'),len(shots),int(index),frame['t'],float(run.a['t_end'][index]),frame['mode'],True,float(np.linalg.norm(frame['force'])),*frame['force'],frame['pH'],frame['Ec']-run.Emin,frame['BH'],*raw,frame['qp'],scene.point_mapping_error_max_m,playback_rate])
                            if count==0:Image.fromarray(image).save(poster)
                            count+=1
                        shot={k:v for k,v in bout.items() if k!='sampled_indices'}
                        shot.update(case_id=case['case_id'],site_id=case.get('site_id'),site=case['site'],direction_id=case.get('direction_id'),direction_world=case.get('direction_world'),phase_id=case.get('phase_id','main'),shot=len(shots),case_bout=bout_no,compiled_frame_start=shot_start,compiled_frame_stop=count,compiled_start_s=shot_start/fps,compiled_end_s=count/fps,source_run=str(run.root.resolve()),source_summary=_result(run.summary),sources=_sources(run),material_point_mapping_error_max_m=scene.point_mapping_error_max_m)
                        shot['actual_guard_events']=visual.guard_hits(run)
                        shot['guard_bracketing_encoded_frames']=[]
                        sampled_t=run.t[bout['sampled_indices']]
                        for hit in shot['actual_guard_events']:
                            at=hit['time_s']
                            if bout['source_start_s']<=at<bout['source_end_s']:
                                position=int(np.searchsorted(sampled_t,at,side='left'))
                                shot['guard_bracketing_encoded_frames'].append(dict(actual_guard_time_s=at,channel=hit['channel'],
                                    before_frame=shot_start+max(0,position-1),at_or_after_frame=None if position==len(sampled_t) else shot_start+position,
                                    note='uniform native-stride video; dated actual guard annotation on first sampled frame at/after event'))
                        shots.append(shot)
                        print(json.dumps(dict(case=case['case_id'],frames=count-shot_start,total_frames=count,active_source=[bout['source_start_s'],bout['source_end_s']])),flush=True)
                finally:scene.close()
    except BaseException:
        process.kill();raise
    finally:
        base.FORCE_ARROW_DISPLAY_OFFSET_M,base.FORCE_ARROW_SCALE_M_PER_N,base.FORCE_ARROW_MAX_LENGTH_M=originals
        process.stdin.close()
    stdout=process.stdout.read().decode(errors='replace');stderr=process.stderr.read().decode(errors='replace');code=process.wait()
    (work/'encoder_stdout.log').write_text(stdout);(work/'encoder_stderr.log').write_text(stderr)
    if code:raise RuntimeError(f'encoder failed{code}: {stderr[-1800:]}')
    qa_dir=work/'decoded_QA';qa_dir.mkdir()
    if encoder:
        checked=subprocess.run([encoder,'-hide_banner','-loglevel','error','-i',str(partial),'-map','0:v:0','-f','null','-','-progress','pipe:1','-nostats'],capture_output=True,text=True)
        progress=dict(line.split('=',1) for line in checked.stdout.splitlines() if '=' in line)
        qa=dict(decoded_frames=int(progress.get('frame',0)),decode_ok=checked.returncode==0,duration_s=float(progress.get('out_time_us',0))/1e6,width=1280,height=720,fps=fps)
        selected=sorted(set([0,count-1]+[(s['compiled_frame_start']+s['compiled_frame_stop'])//2 for s in shots]))
        expression='+'.join(f'eq(n\\,{n})' for n in selected)
        command=[encoder,'-hide_banner','-loglevel','error','-i',str(partial),'-vf',f'select={expression}','-vsync','vfr',str(qa_dir/'decoded_%06d.png')]
        result=subprocess.run(command,capture_output=True,text=True)
        if result.returncode:raise RuntimeError(result.stderr[-1800:])
        qa['preview_selected_frame_indices']=selected;qa['decoded_preview_paths']=[str(p.resolve()) for p in sorted(qa_dir.glob('*.png'))]
    else:
        checked=subprocess.run([shutil.which('swift'),str(helper),'inspect',str(partial.resolve()),str(qa_dir.resolve())],capture_output=True,text=True)
        if checked.returncode:raise RuntimeError(checked.stderr[-1800:])
        qa=json.loads(checked.stdout.strip().splitlines()[-1])
    if not qa['decode_ok'] or qa['decoded_frames']!=count:raise RuntimeError(f'compiled decode QA failed: {qa}')
    partial.rename(out)
    return finalize_video(plan_path,out,work,shots,count,scales,omitted,frames_csv,qa,started,fps,playback_rate,force_tolerance_N)


def finalize_video(plan_path,out,work,shots,count,scales,omitted,frames_csv,qa,started,fps,playback_rate,force_tolerance_N):
    selected=selected_preview_frames(shots,count);selected_dir=work/'encoded_case_keyframes'
    if shutil.which('swift'):
        selected_helper=work/'decode_selected.swift';selected_helper.write_text(SELECTED_SWIFT)
        check=subprocess.run([shutil.which('swift'),str(selected_helper),str(out.resolve()),str(selected_dir.resolve()),','.join(map(str,selected)),str(fps)],capture_output=True,text=True)
        if check.returncode:raise RuntimeError(check.stderr[-1800:])
        decoded=json.loads(check.stdout.strip().splitlines()[-1])
        for item in decoded:
            shot=next(s for s in shots if s['compiled_frame_start']<=item['encoded_frame']<s['compiled_frame_stop'])
            item.update(case_id=shot['case_id'],shot=shot['shot'],sha256=sha(item['path']))
        (work/'encoded_case_keyframes.json').write_text(json.dumps(decoded,indent=2)+'\n')
        thumbs=[]
        for shot in shots:
            index=(shot['compiled_frame_start']+shot['compiled_frame_stop']-1)//2
            item=next(r for r in decoded if r['encoded_frame']==index)
            im=Image.open(item['path']).convert('RGB');im.thumbnail((480,270));thumbs.append(im)
        cols=3;rows=int(np.ceil(len(thumbs)/cols));sheet=Image.new('RGB',(cols*480,rows*270),'white')
        for i,im in enumerate(thumbs):sheet.paste(im,((i%cols)*480,(i//cols)*270))
        sheet.save(work/'all_case_contact_sheet.jpg',quality=86)
        qa['per_shot_encoded_keyframe_manifest']=str((work/'encoded_case_keyframes.json').resolve())
        qa['all_case_contact_sheet']=str((work/'all_case_contact_sheet.jpg').resolve())
        qa['case_boundary_and_middle_encoded_frames_extracted']=len(decoded)
    manifest=dict(schema='stage13-active-only-compilation-v1',video=str(out.resolve()),bytes=out.stat().st_size,sha256=sha(out),fps=fps,size=[1280,720],frames=count,encoded_duration_s=count/fps,playback_rate_sim_s_per_video_s=playback_rate,force_tolerance_N=force_tolerance_N,active_definition='actual scheduled half-open window AND complete executed native substep AND ||actual force||>tolerance; Halted state excluded',per_frame_csv=str(frames_csv.resolve()),per_frame_csv_sha256=sha(frames_csv),shots=shots,omitted_cases=omitted,QA=qa,account_plot_ranges=dict(E_J=[0,scales[2]],H_mJ=[0,scales[3]]),account_plot_colors=dict(E=visual.COLORS['E'],H=visual.COLORS['H'],raw_switch=visual.COLORS['switch'],shaping=visual.COLORS['QP']),account_plot_semantics='native start balances and actual logged RAW thresholds on same active window, moving actual timestamp cursor; no fabricated guard',plot_policy='E/H visible everyframe; fixed common scales across comparable cases',force_arrow=dict(attachment='inward arrow tip or outward arrow origin equals actual mapped material point; world vector always actual F',display_offset_m=[0,0,0],scale_m_per_N=.10,maximum_length_m=.15),source_plan=dict(path=str(plan_path.resolve()),sha256=sha(plan_path)),renderer=dict(path=str(Path(__file__).resolve()),sha256=sha(__file__)),render_wall_s=time.perf_counter()-started,scope='compilation of independent actual applied interaction bouts; not a single continuous experiment, no inactive transition/title/fade/afterhalt frame, no dynamics or interpolation')
    out.with_suffix('.json').write_text(json.dumps(manifest,indent=2,allow_nan=False)+'\n')
    (out.parent/'shot_index.json').write_text(json.dumps(manifest,indent=2,allow_nan=False)+'\n')
    return manifest


def finalize_existing(plan_path,out,work,*,fps=20,playback_rate=.25,force_tolerance_N=.001):
    """Recover QA/metadata only; encoded master bytes are never rewritten."""
    plan_path,out,work=map(Path,(plan_path,out,work));before=sha(out);started=time.perf_counter()
    cases=json.loads(plan_path.read_text())['cases'];rows=list(csv.DictReader(out.with_suffix('.frames.csv').open()))
    count=len(rows);shots=[];omitted=[];scales=[15.5,.5,2.3,8.5];cursor=0
    for case in cases:
        item,empty=prepare_case(case,force_tolerance_N=force_tolerance_N,fps=fps,playback_rate=playback_rate)
        if empty is not None:omitted.append(empty);continue
        run,mask,bouts=item;raw=np.array([_vec(r,'raw_theta_J') for r in run.ticks]);dd=np.array([base.applied_qp_delta(r) for r in run.ticks])
        scales[0]=max(scales[0],float(run.a['task_force'][mask,2].max())*1.05)
        scales[1]=max(scales[1],float(np.nanmax(dd,initial=0.))*1.08)
        scales[2]=max(scales[2],float(run.a['b_E'][mask].max())*1.08,float(np.nanmax(raw[:,0],initial=0.))*1.08)
        scales[3]=max(scales[3],float(np.nanmax(raw[:,1],initial=0.))*1080.)
        for bout_no,bout in enumerate(bouts):
            n=len(bout['sampled_indices']);part=rows[cursor:cursor+n]
            if len(part)!=n:raise ValueError('encoded-source CSV shorter than actual schedule')
            errors=[]
            for j,(record,index) in enumerate(zip(part,bout['sampled_indices'])):
                frame=exact_frame(run,index)
                if int(record['compiled_frame'])!=cursor+j or record['case_id']!=case['case_id'] or int(record['source_native_index'])!=index or float(record['actual_sim_time_s'])!=frame['t']:
                    raise ValueError('actual encoded-source CSV differs from recomputed active schedule')
                for field,expected in [('force_norm_N',np.linalg.norm(frame['force'])),('available_E_start_J',frame['Ec']-run.Emin),('H_start_J',frame['BH'])]:
                    if float(record[field])!=float(expected):raise ValueError('encoded-source CSV physical value changed')
                errors.append(float(record['site_mapping_error_m']))
            shot={k:v for k,v in bout.items() if k!='sampled_indices'}
            shot.update(case_id=case['case_id'],site_id=case.get('site_id'),site=case['site'],direction_id=case.get('direction_id'),direction_world=case.get('direction_world'),phase_id=case.get('phase_id','main'),shot=len(shots),case_bout=bout_no,compiled_frame_start=cursor,compiled_frame_stop=cursor+n,compiled_start_s=cursor/fps,compiled_end_s=(cursor+n)/fps,source_run=str(run.root.resolve()),source_summary=_result(run.summary),sources=_sources(run),material_point_mapping_error_max_m=max(errors,default=0.))
            shot['actual_guard_events']=visual.guard_hits(run);shot['guard_bracketing_encoded_frames']=[];sampled_t=run.t[bout['sampled_indices']]
            for hit in shot['actual_guard_events']:
                at=hit['time_s']
                if bout['source_start_s']<=at<bout['source_end_s']:
                    position=int(np.searchsorted(sampled_t,at,side='left'))
                    shot['guard_bracketing_encoded_frames'].append(dict(actual_guard_time_s=at,channel=hit['channel'],before_frame=cursor+max(0,position-1),at_or_after_frame=None if position==n else cursor+position,note='uniform native-stride video; dated actual guard annotation on first sampled frame at/after event'))
            shots.append(shot);cursor+=n
    if cursor!=count:raise ValueError('encoded source CSV has unexpected extra frames')
    helper=work/'inspect_final.swift';helper.write_text(base.SWIFT_HELPER)
    result=subprocess.run([shutil.which('swift'),str(helper),'inspect',str(out.resolve())],capture_output=True,text=True)
    if result.returncode:raise RuntimeError(result.stderr[-1800:])
    qa=json.loads(result.stdout.strip().splitlines()[-1]);assert qa['decode_ok'] and qa['decoded_frames']==count
    manifest=finalize_video(plan_path,out,work,shots,count,scales,omitted,out.with_suffix('.frames.csv'),qa,started,fps,playback_rate,force_tolerance_N)
    if sha(out)!=before:raise ValueError('QA recovery must not change master video')
    manifest['QA_recovery']=dict(no_reencoding=True,master_sha256_unchanged=before,reason='AVAssetImageGenerator time-seek selected adjacent frame; replaced QA with exact sequential AVAssetReader index extraction',executed_render_source=str((work/'executed_render_source_before_QA_repair.py').resolve()),executed_render_source_sha256=sha(work/'executed_render_source_before_QA_repair.py'))
    out.with_suffix('.json').write_text(json.dumps(manifest,indent=2,allow_nan=False)+'\n');(out.parent/'shot_index.json').write_text(json.dumps(manifest,indent=2,allow_nan=False)+'\n')
    return manifest


def main(argv=None):
    p=argparse.ArgumentParser(description=__doc__);p.add_argument('--plan',required=True,type=Path);p.add_argument('--out',required=True,type=Path)
    p.add_argument('--work-dir',type=Path);p.add_argument('--fps',type=int,default=20);p.add_argument('--playback-rate',type=float,default=.25);p.add_argument('--force-tolerance-N',type=float,default=1e-6)
    p.add_argument('--finalize-existing',action='store_true')
    a=p.parse_args(argv)
    result=(finalize_existing(a.plan,a.out,a.work_dir,fps=a.fps,playback_rate=a.playback_rate,force_tolerance_N=a.force_tolerance_N)
        if a.finalize_existing else compile_video(a.plan,a.out,fps=a.fps,playback_rate=a.playback_rate,force_tolerance_N=a.force_tolerance_N,work_dir=a.work_dir))
    print(json.dumps({k:result[k] for k in ('video','bytes','sha256','frames','encoded_duration_s','QA')}))


if __name__=='__main__':main()
