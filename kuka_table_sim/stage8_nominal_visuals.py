"""Exact-log native playback of the 200mm nominal measurement audit only.

No supervisor mode/event data are synthesized. No dynamics, controller or force
query runs; NativeScene evaluates geometry from recorded q only.
"""
from __future__ import annotations

import argparse
import csv
import hashlib
import json
from pathlib import Path
import shutil
import subprocess
import tempfile
from time import perf_counter

import numpy as np
from PIL import Image, ImageDraw

from .continuous_demo_visuals import (NativeScene, Layout, _font, frame_schedule,
    left_indices, find_ffmpeg, SWIFT_HELPER)


class RecordedNominalAudit:
    def __init__(self, root):
        self.root = Path(root)
        self.summary = json.loads((self.root/'summary.json').read_text())
        with np.load(self.root/'lap_native.npz', allow_pickle=False) as z:
            self.a = {k:z[k].copy() for k in z.files}
        self.t = self.a['t']
        left_indices(self.t, self.t[:1])
        if self.a['q'].shape != (len(self.t), 7):
            raise ValueError('recorded native seven-joint poses required')
        self.start, self.end = float(self.t[0]), float(self.a['t_end'][-1])
        self.Emin = float(np.median(self.a['E_c']-self.a['b_E']))
        meta = self.summary['metadata']
        center = np.asarray(meta['new_center_m'],float).copy(); center[2] = 0.
        self.circle = dict(center=center, radius=float(meta['circle']['radius_m']),
            source='saved native-audit summary circle configuration')
        self.phase0 = float(self.a['circle_phase'][0])

    def frame(self, requested):
        if requested > self.end+1e-9:
            raise ValueError('requested playback exceeds exact recorded window')
        i = int(left_indices(self.t, [requested])[0]); a = self.a
        return dict(index=i, t=float(self.t[i]), requested=float(requested), q=a['q'][i],
            force=a['human_force'][i], point=a['human_point'][i],
            Fn=float(a['task_force'][i,2]), reference_force=float(a['reference_force_N'][i]),
            Ec=float(a['E_c_start'][i]), BH=float(a['B_H_start'][i]),
            Pa=float(a['P_a'][i]), pH=float(a['p_H'][i]), phase=float(a['circle_phase'][i]),
            speed=float(np.linalg.norm(a['tcp_v'][i,:2])),
            ref_speed=float(np.linalg.norm(a['reference_v'][i,:2])),
            edge=float(np.min(a['footprint_margin_m'][i])))


class AuditLayout(Layout):
    def __init__(self, run, start, end):
        self.run, self.start, self.end = run, start, end
        self.font, self.small, self.title = _font(18), _font(13), _font(22, True)
        a = run.a; t = run.t
        specs = [
            ('Native normal force [N]', [(t,a['task_force'][:,2],'#3b424b','measured'),
                (t,a['reference_force_N'],'#c47c12','reference'),
                (np.array([start,end]),np.array([15.,15.]),'#a94b42','15N cap')]),
            ('Actual / prescribed XY speed [mm/s]', [
                (t,np.linalg.norm(a['tcp_v'][:,:2],axis=1)*1000,'#1671a5','actual'),
                (t,np.linalg.norm(a['reference_v'][:,:2],axis=1)*1000,'#c47c12','reference')]),
            ('Ec [J]: uncapped 20J measurement account', [
                (a['t_end'],a['E_c'],'#1671a5','Ec'),
                (np.array([start,end]),np.full(2,run.Emin),'#858b94','Emin=1')]),
            ('BH [mJ]: inactive human, no transfers', [
                (a['t_end'],a['B_H']*1000,'#6b4795','BH'),
                (np.array([start,end]),np.zeros(2),'#858b94','zero floor')])]
        self.panels = [self._chart(title, curves, n) for n,(title,curves) in enumerate(specs)]

    def compose_audit(self, scene, frame, trace):
        out = Image.new('RGB',(1280,720),'#f3f6fa'); d = ImageDraw.Draw(out)
        d.text((16,8),'KUKA iiwa | 200 mm nominal physical audit',font=self.title,fill='#233244')
        d.rounded_rectangle((16,42,723,81),radius=5,fill='#4b6177')
        d.text((25,46),'20J measurement account | NOT 3J supervisor acceptance',font=_font(16,True),fill='white')
        d.text((25,66),f"actual t={frame['t']:.3f}s | elapsed {frame['t']-self.start:.3f}/30.000s | playback 1x",font=_font(12),fill='white')
        out.paste(scene,(0,88))
        if trace: out.paste(self._tcp_inset(trace),(512,382))
        for n,(base,layer,box) in enumerate(self.panels):
            panel=base.copy(); left,right,top,bottom=box
            x=int(np.clip(left+(frame['t']-self.start)/(self.end-self.start)*(right-left),left,right))
            crop=layer.crop((left,top,x+1,bottom+1)); panel.paste(crop,(left,top),crop)
            ImageDraw.Draw(panel).line((x,top,x,bottom),fill='#202d3b',width=1)
            out.paste(panel,(740,88+n*149))
        elapsed_turns=(frame['phase']-self.run.phase0)/(2*np.pi)
        lines=[
            f"Fn {frame['Fn']:.4f} N | reference {frame['reference_force']:.4f} N | phase {frame['phase']:.4f} rad",
            f"Ec {frame['Ec']:.6f} J (Emin=1) | BH {frame['BH']*1000:.3f} mJ | pH {frame['pH']:+.3g} W",
            f"Actual XY speed {frame['speed']*1000:.3f} mm/s | full tool edge margin {frame['edge']*1000:.3f} mm",
            f"Recorded turns {elapsed_turns:.4f} | no QP, guards, Brake/Yield, transfers or recovery in this audit",
            'Gold: 200mm prescribed circle. Cyan: exact recorded actual TCP at video samples.'
        ]
        for n,line in enumerate(lines): d.text((16,566+n*24),line,font=self.small,fill='#243344')
        d.text((16,691),'Native MuJoCo assets | same camera/world scale | exact left poses; no integration/interpolation',font=_font(12),fill='#4f6172')
        return np.asarray(out)


def render_nominal(results, out, fps=20):
    out=Path(out)
    if out.exists(): raise FileExistsError(out)
    run=RecordedNominalAudit(results)
    if abs(run.circle['radius']-.1) > 1e-12:
        raise ValueError('this explicit 200mm visual requires radius100mm')
    # Normalize only accumulated floating timestamp drift to the native count.
    # Actual poses/overlays retain their original unrounded saved timestamps.
    duration=len(run.t)*float(run.summary['native_dt_s'])
    end=run.start+duration
    if abs(end-run.end)>1e-8: raise ValueError('native count/time mismatch')
    schedule=frame_schedule(run.start,end,fps)
    out.parent.mkdir(parents=True,exist_ok=True)
    partial=out.with_name(out.stem+'.partial.mp4')
    if partial.exists(): raise FileExistsError(partial)
    ffmpeg=find_ffmpeg(); swift=shutil.which('swift')
    if not ffmpeg and not swift: raise RuntimeError('no existing local encoder')
    scene=NativeScene(run); layout=AuditLayout(run,run.start,end)
    started=perf_counter(); selected=[]; csv_path=out.with_suffix('.frames.csv')
    poster=out.with_suffix('.poster.png'); encoded={}
    with tempfile.TemporaryDirectory(prefix='kuka-200mm-audit-') as tmp:
        helper=Path(tmp)/'encode.swift'; helper.write_text(SWIFT_HELPER)
        if ffmpeg:
            command=[ffmpeg,'-n','-hide_banner','-loglevel','error','-f','rawvideo','-pix_fmt','rgb24',
                '-s','1280x720','-r',str(fps),'-i','pipe:0','-an','-c:v','libx264','-preset','fast',
                '-crf','22','-pix_fmt','yuv420p','-movflags','+faststart',str(partial)]
        else:
            command=[swift,str(helper),'encode',str(partial.resolve()),'1280','720',str(fps)]
        process=subprocess.Popen(command,stdin=subprocess.PIPE,stdout=subprocess.PIPE,stderr=subprocess.PIPE)
        try:
            with csv_path.open('x') as stream:
                writer=csv.writer(stream)
                writer.writerow(['frame','requested_s','actual_recorded_s','source_index','Fn_N','reference_N',
                    'Ec_J','BH_J','Pa_W','pH_W','actual_XY_speed_m_s','reference_XY_speed_m_s',
                    'whole_tool_edge_margin_m','reference_phase_rad'])
                for n,(t,_) in enumerate(schedule):
                    frame=run.frame(t); rgb,_=scene.render(frame)
                    rendered=layout.compose_audit(rgb,frame,scene.path)
                    process.stdin.write(rendered.tobytes()); selected.append(frame['index'])
                    writer.writerow([n,t,frame['t'],frame['index'],frame['Fn'],frame['reference_force'],
                        frame['Ec'],frame['BH'],frame['Pa'],frame['pH'],frame['speed'],frame['ref_speed'],
                        frame['edge'],frame['phase']])
                    if n==0: Image.fromarray(rendered).save(poster)
                    if n==0 or (n+1)%(fps*5)==0 or n==len(schedule)-1:
                        print(json.dumps(dict(rendered_frames=n+1,total=len(schedule),actual_time_s=frame['t'])),flush=True)
        finally:
            scene.close(); process.stdin.close()
        stdout=process.stdout.read().decode(); stderr=process.stderr.read().decode(); code=process.wait()
        if code: raise RuntimeError(f'encoder failed{code}: {stderr[-1500:]}')
        if ffmpeg:
            checked=subprocess.run([ffmpeg,'-hide_banner','-loglevel','error','-i',str(partial),
                '-map','0:v:0','-f','null','-','-progress','pipe:1','-nostats'],capture_output=True,text=True)
            values=dict(line.split('=',1) for line in checked.stdout.splitlines() if '=' in line)
            qa=dict(decoded_frames=int(values.get('frame',0)),decode_ok=checked.returncode==0,
                    duration_s=float(values.get('out_time_us',0))/1e6,width=1280,height=720,fps=fps)
            folder=out.with_suffix('.qa');folder.mkdir(exist_ok=False)
            expr='+'.join(f'eq(n\\,{n})' for n in [0,len(schedule)//2,len(schedule)-1])
            extracted=subprocess.run([ffmpeg,'-hide_banner','-loglevel','error','-i',str(partial),
                '-vf',f'select={expr}','-vsync','vfr',str(folder/'decoded_%06d.png')],capture_output=True,text=True)
            if extracted.returncode: raise RuntimeError(extracted.stderr[-1000:])
            qa['decoded_preview_paths']=[str(p) for p in sorted(folder.glob('*.png'))]
        else:
            encoded=json.loads(stdout.strip().splitlines()[-1])
            checked=subprocess.run([swift,str(helper),'inspect',str(partial.resolve()),
                str(out.with_suffix('.qa').resolve())],capture_output=True,text=True)
            if checked.returncode: raise RuntimeError(checked.stderr[-1500:])
            qa=json.loads(checked.stdout.strip().splitlines()[-1])
        if not qa['decode_ok'] or qa['decoded_frames']!=len(schedule):
            raise RuntimeError('decode count failure '+str(qa))
        partial.rename(out)
    sources={name:dict(bytes=(run.root/name).stat().st_size,
        sha256=hashlib.sha256((run.root/name).read_bytes()).hexdigest())
        for name in ['lap_native.npz','summary.json']}
    meta=dict(video=str(out),bytes=out.stat().st_size,sha256=hashlib.sha256(out.read_bytes()).hexdigest(),
        frames=len(schedule),size=[1280,720],fps=fps,encoded_duration_s=len(schedule)/fps,
        raw_window_s=[run.start,run.end],scheduled_window_s=[run.start,end],
        schedule_end_roundoff_s=end-run.end,source=str(run.root.resolve()),sources=sources,
        source_kind='native nominal physical measurement audit; not a supervised demo',
        supervisor_acceptance=False,QP_or_supervisor_modes_synthesized=False,
        measurement_Ec0_J=20.,measurement_Emin_J=1.,measurement_BH0_J=.05,measurement_E_cap_J=None,
        exact_recorded_q_sha256=hashlib.sha256(run.a['q'][selected].tobytes()).hexdigest(),
        pose_sampling='recorded left native q, no interpolation/controller/integration/new force query',
        maximum_left_sample_age_s=max(t-run.t[i] for (t,_),i in zip(schedule,selected)),
        circle_radius_m=run.circle['radius'],circle_center_m=run.circle['center'].tolist(),
        native_camera=dict(lookat_m=[.4,.02,.32],distance_m=1.6,azimuth_deg=135.,elevation_deg=-24.),
        same_camera_world_scale_as_existing_continuous_playback=True,
        encoder='ffmpeg H264/yuv420p' if ffmpeg else 'macOS AVFoundation H264',encoder_metadata=encoded,
        qa=qa,frame_csv=str(csv_path),poster=str(poster),render_wall_s=perf_counter()-started,
        limitation='20J uncapped measurement audit; not original3J/cap4 supervisor acceptance; finite recorded simulation only')
    out.with_suffix('.json').write_text(json.dumps(meta,indent=2)+'\n')
    return meta


def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('--results',required=True,type=Path);p.add_argument('--out',required=True,type=Path)
    p.add_argument('--fps',default=20,type=int);a=p.parse_args()
    print(json.dumps(render_nominal(a.results,a.out,a.fps),sort_keys=True));return 0


if __name__=='__main__': raise SystemExit(main())
