"""Render saved continuous KUKA poses/measurements; no simulation/control calls.

    python -m kuka_table_sim.continuous_demo_visuals --results RUN --out demo.mp4

Native MuJoCo rendering uses mj_kinematics only. ``--backend kinematic`` is an
explicitly labeled schematic FK fallback. Poses are recorded LEFT samples, not
interpolated. A digest requires both --segmented-digest and --segments a:b,c:d.
The encoder prefers ffmpeg; macOS AVFoundation is a local, dependency-free
fallback. Each output includes frame timestamps, a poster, source hashes and
decode QA. An incomplete/failed run remains labeled as a recorded prefix.
``--playback-rate .1`` gives contiguous slow playback: .1 simulation seconds
per video second, still using exact recorded left poses without interpolation.
"""
from __future__ import annotations

import argparse
import csv
import hashlib
import json
import math
from pathlib import Path
import shutil
import subprocess
import tempfile
import time

import numpy as np
from PIL import Image, ImageDraw, ImageFont


MODE_COLORS = dict(Track="#21865e", Recover="#a47819", Brake="#bc622d",
                   Yield="#536d89", TerminalYield="#76548d", Halted="#ad3347")
FORCE_ARROW_SCALE_M_PER_N=.30
FORCE_ARROW_MAX_LENGTH_M=.18
FORCE_ARROW_DISPLAY_OFFSET_M=(0.,0.,.06)


def read_json(path, default):
    return json.loads(path.read_text()) if path.is_file() else default


def left_indices(times, requested):
    """Past/left sample only; reject invalid timestamps or times before the log."""
    times, requested = np.asarray(times, float), np.asarray(requested, float)
    if times.ndim != 1 or not len(times) or not np.all(np.isfinite(times)) or np.any(np.diff(times) <= 0):
        raise ValueError("strictly increasing finite saved timestamps required")
    if not np.all(np.isfinite(requested)) or np.any(requested < times[0]-1e-9):
        raise ValueError("requested time precedes saved prefix")
    return np.maximum(0, np.searchsorted(times, requested, side="right")-1)


def frame_schedule(start, end, fps, *, segments=None, segmented_digest=False,
                   playback_rate=1.):
    if not np.isfinite(fps) or fps <= 0:
        raise ValueError("positive finite fps required")
    if not np.isfinite(playback_rate) or playback_rate <= 0:
        raise ValueError("positive finite playback rate (simulation s/video s) required")
    if segments and not segmented_digest:
        raise ValueError("omitted intervals require explicit --segmented-digest")
    intervals = segments or [(start, end)]
    result = []
    previous = start
    for n, (lo, hi) in enumerate(intervals):
        if not np.isfinite([lo, hi]).all() or lo < start-1e-9 or hi > end+1e-9 or hi <= lo or lo < previous-1e-9:
            raise ValueError("segments must be ordered, nonoverlapping and inside saved prefix")
        for t in lo+np.arange(int(math.ceil((hi-lo)*fps/playback_rate-1e-9)))*playback_rate/fps:
            result.append((float(t), n))
        previous = hi
    if not result:
        raise ValueError("empty frame interval")
    return result


def _first(row, *names, default=None):
    for name in names:
        if name in row and row[name] is not None:
            return row[name]
    return default


def applied_qp_delta(row):
    """Executed QP-derived deviation, including already committed queued torque.

    A pending command is not a new QP solve, even if its precomputed correction
    remains nonzero after a raw guard has changed the supervisor mode to Brake.
    """
    if row.get("applied") is False:
        return 0.
    pending=bool(row.get("pending_command",False))
    if not pending and row.get("mode") not in ("Track", "Recover"):
        return 0.
    phase = row.get("dispatched_phase", "Track")
    if not pending and phase not in ("Track", "Recover"):
        return 0.
    value = _first(row, "committed_qp_delta_peak_Nm", "applied_qp_delta_peak_Nm", "qp_delta_peak_Nm")
    if value is None:
        value = row.get("qp", {}).get("delta_peak_Nm")
    if value is None and row.get("qp_status") == "solved_nominal":
        value = 0.
    return float(value) if value is not None else float("nan")


def qp_deviation_source(row):
    if row.get('applied') is False:return 'not_applied'
    if row.get('pending_command',False):return 'queued_committed_no_new_QP'
    if row.get('mode') in ('Track','Recover'):return 'current_Track_or_Recover_QP'
    return 'no_QP_deviation'


def project_xy_equal(point,origin,bound,*,center=(106.,92.),pixels_per_bound=62.):
    """Equal physical XY displacements have equal pixel lengths (Y is upward)."""
    if not np.isfinite(bound) or bound<=0:raise ValueError('positive finite XY span required')
    delta=(np.asarray(point,float)[:2]-np.asarray(origin,float)[:2])/bound
    if not np.isfinite(delta).all():raise ValueError('finite XY coordinates required')
    return (center[0]+pixels_per_bound*delta[0],center[1]-pixels_per_bound*delta[1])


def display_force_vector(force,scale_m_per_N=FORCE_ARROW_SCALE_M_PER_N,
                         maximum_length_m=FORCE_ARROW_MAX_LENGTH_M):
    """Fixed scale with upper cap only: no artificial minimum arrow length."""
    force=np.asarray(force,float);magnitude=float(np.linalg.norm(force))
    if magnitude==0.:return np.zeros(3)
    return force*min(scale_m_per_N,maximum_length_m/magnitude)


def force_arrow_metadata():
    return dict(force_arrow_scale_m_per_N=FORCE_ARROW_SCALE_M_PER_N,
        force_arrow_max_length_m=FORCE_ARROW_MAX_LENGTH_M,force_arrow_minimum_length_m=0.,
        native_force_arrow_display_offset_m=list(FORCE_ARROW_DISPLAY_OFFSET_M),
        native_force_arrow_leader="links raised marker/arrow to exact known human point")


class RecordedDemo:
    def __init__(self, root):
        self.root = Path(root)
        with np.load(self.root/"physical_log.npz", allow_pickle=False) as source:
            self.a = {key: source[key].copy() for key in source.files}
        self.t = np.asarray(self.a["t"], float)
        left_indices(self.t, self.t[:1])
        if self.a["q"].shape != (len(self.t), 7):
            raise ValueError("saved actual seven-joint q trajectory required")
        self.ticks = read_json(self.root/"ticks.json", [])
        self.events = read_json(self.root/"events.json", [])
        self.summary = read_json(self.root/"summary.json", {})
        self.config = read_json(self.root/"config.json", {})
        self.tt = np.asarray([r["t_s"] for r in self.ticks], float)
        self.start = float(self.t[0])
        self.end = float(self.a.get("t_end", self.t)[-1])
        self.Emin = float(np.median(self.a["E_c"]-self.a["b_E"])) if "b_E" in self.a else float(self.config.get("E_min", 1.))
        self.completed = (self.summary.get("completed") is True or
                          self.summary.get("complete_continuous_pass") is True)
        self.circle = self._circle()

    def tick(self, t):
        if not len(self.tt):
            return {}
        return self.ticks[max(0, int(np.searchsorted(self.tt, t, side="right")-1))]

    def _circle(self):
        cfg = self.config.get("circle", {})
        radius = cfg.get("radius_m", self.config.get("circle_radius_m"))
        origin = _first(self.config, "reference_origin_m", "circle_origin_m",
                        default=_first(cfg,"origin_m","origin_xy_m"))
        center = _first(self.config, "reference_center_m", "circle_center_m",
                        default=_first(cfg,"center_m","center_xy_m"))
        angle = float(cfg.get("orientation_rad", 0.))
        def planar_point(point):
            point=np.asarray(point,float)
            if point.shape not in [(2,),(3,)] or not np.isfinite(point[:2]).all():
                raise ValueError("finite saved circle XY coordinates required")
            return np.array([point[0],point[1],0.])
        if radius is not None and center is not None:
            return dict(center=planar_point(center), radius=float(radius), source="saved config center")
        if radius is not None and origin is not None:
            return dict(center=planar_point(origin)-float(radius)*np.array([np.cos(angle), np.sin(angle), 0.]),
                        radius=float(radius), source="saved config origin")
        # Infer only when both radius and a saved on-circle reference are known.
        if radius is not None:
            for row in self.ticks:
                x = row.get("reference_x")
                phase = _first(row, "reference_phase", "reference_phase_rad")
                if x is not None and phase is not None and row.get("reference_status") == "Track":
                    x = np.asarray(x, float)
                    if x.shape == (3,) and np.all(np.isfinite(x[:2])):
                        return dict(center=planar_point(x)-float(radius)*np.array([np.cos(phase+angle), np.sin(phase+angle), 0.]),
                                    radius=float(radius), source="saved Track reference + configured radius")
        return None

    def frame(self, requested):
        if requested > self.end+1e-9:
            raise ValueError("video would extend beyond recorded prefix")
        index = int(left_indices(self.t, [requested])[0])
        t = float(self.t[index]);row = self.tick(t)
        def value(name, default):
            return self.a[name][index] if name in self.a else default
        return dict(index=index, t=t, requested=float(requested), q=self.a["q"][index], row=row,
            mode=row.get("mode", "unlogged"), Fn=float(value("task_force", np.zeros(3))[2]),
            force=np.asarray(value("human_force", np.zeros(3))), point=np.asarray(value("human_point", np.full(3, np.nan))),
            pH=float(value("p_H", np.nan)), Ec=float(value("E_c_start", value("E_c", np.nan))),
            BH=float(value("B_H_start", value("B_H", np.nan))), qp=applied_qp_delta(row),
            qp_deviation_source=qp_deviation_source(row))


def _font(size, bold=False):
    import matplotlib
    path = Path(matplotlib.get_data_path())/"fonts/ttf"/("DejaVuSans-Bold.ttf" if bold else "DejaVuSans.ttf")
    return ImageFont.truetype(str(path), size)


class NativeScene:
    name = "MuJoCo assets / recorded-pose playback"
    def __init__(self, run, width=730, height=470):
        import mujoco
        from .scene import load_model, ArmIndex
        self.mj, self.run, self.width, self.height = mujoco, run, width, height
        self.model = load_model();self.arm = ArmIndex.from_model(self.model)
        self.data = mujoco.MjData(self.model)
        self.renderer = mujoco.Renderer(self.model, width=width, height=height, max_geom=12000)
        self.camera = mujoco.MjvCamera()
        self.camera.lookat[:] = [.4, .02, .32]
        self.camera.distance = 1.6;self.camera.azimuth = 135.;self.camera.elevation = -24.
        self.path = []

    def pose(self, frame):
        self.data.qpos[self.arm.qpos_adr] = frame["q"]
        # Geometry only: no mj_step, dynamics, controller, or new force query.
        self.mj.mj_kinematics(self.model, self.data)
        return self.data.site_xpos[self.model.site("tcp").id].copy()

    def _line(self, a, b, color, width=.002, arrow=False):
        scene, mj = self.renderer.scene, self.mj
        if scene.ngeom >= scene.maxgeom:
            return
        geom = scene.geoms[scene.ngeom]
        kind = mj.mjtGeom.mjGEOM_ARROW if arrow else mj.mjtGeom.mjGEOM_CAPSULE
        mj.mjv_initGeom(geom, kind, np.zeros(3), np.zeros(3), np.eye(3).ravel(), np.asarray(color, float))
        mj.mjv_connector(geom, kind, width, np.asarray(a), np.asarray(b));scene.ngeom += 1

    def render(self, frame):
        tcp = self.pose(frame);self.path.append(tcp)
        self.renderer.update_scene(self.data, camera=self.camera)
        if self.run.circle is not None:
            circle = self.run.circle
            theta = np.linspace(0, 2*np.pi, 97)
            center=circle["center"].copy();center[2]=tcp[2]
            points = center+circle["radius"]*np.c_[np.cos(theta), np.sin(theta), np.zeros(len(theta))]
            for a, b in zip(points[:-1], points[1:]):self._line(a, b, [1., .68, .08, 1.], .0015)
        for a, b in zip(self.path[:-1], self.path[1:]):self._line(a, b, [.08, .85, .88, 1.], .002)
        force, point = frame["force"], frame["point"]
        if np.all(np.isfinite(point)):
            raised=point+np.array(FORCE_ARROW_DISPLAY_OFFSET_M)
            self._line(point, raised, [1., .1, .55, 1.], .0015)
            self._line(raised, raised+np.array([0., 0., .01]), [1., .1, .55, 1.], .007)
            magnitude = float(np.linalg.norm(force))
            if magnitude > 1e-9:
                self._line(raised, raised+display_force_vector(force), [1., .08, .5, 1.], .008, True)
        return Image.fromarray(self.renderer.render()), tcp

    def close(self):
        self.renderer.close()


class KinematicScene(NativeScene):
    name = "SCHEMATIC FK PLAYBACK — recorded q, no rendered dynamics"
    def __init__(self, run, width=730, height=470):
        import mujoco
        from .scene import load_model, ArmIndex
        self.mj,self.run,self.width,self.height=mujoco,run,width,height
        self.model=load_model();self.arm=ArmIndex.from_model(self.model)
        self.data=mujoco.MjData(self.model);self.path=[]

    def _project(self, point):
        x,y,z=np.asarray(point,float)
        return (int(self.width*.5+(x-.35-y*.55)*600),int(self.height*.89-z*530+y*130))

    def render(self, frame):
        tcp=self.pose(frame);self.path.append(tcp)
        im=Image.new("RGB",(self.width,self.height),"#e8edf3");draw=ImageDraw.Draw(im)
        joints=[self.data.xpos[self.model.body(name).id].copy() for name in
                ["base","link1","link2","link3","link4","link5","link6","link7","sphere_tool"]]
        draw.line([self._project(p) for p in joints],fill="#d69228",width=12)
        for p in joints:
            x,y=self._project(p);draw.ellipse((x-7,y-7,x+7,y+7),fill="#4b5560")
        if self.run.circle is not None:
            c=self.run.circle;theta=np.linspace(0,2*np.pi,97)
            center=c["center"].copy();center[2]=tcp[2]
            pts=center+c["radius"]*np.c_[np.cos(theta),np.sin(theta),np.zeros(len(theta))]
            draw.line([self._project(p) for p in pts],fill="#d89000",width=2)
        if len(self.path)>1:draw.line([self._project(p) for p in self.path],fill="#078d98",width=3)
        if np.isfinite(frame["point"]).all():
            p=frame["point"];f=frame["force"];mag=np.linalg.norm(f)
            raised=p+np.array(FORCE_ARROW_DISPLAY_OFFSET_M);draw.line([self._project(p),self._project(raised)],fill="#c91e70",width=2)
            x,y=self._project(raised);draw.ellipse((x-5,y-5,x+5,y+5),fill="#c91e70")
            if mag>1e-9:
                end=np.asarray(self._project(raised+display_force_vector(f)),float)
                start=np.asarray(self._project(raised),float);delta=end-start;length=np.linalg.norm(delta)
                draw.line([tuple(start),tuple(end)],fill="#c91e70",width=5)
                if length>1:
                    direction=delta/length;normal=np.array([-direction[1],direction[0]])
                    head=min(10.,.4*length);halfwidth=min(5.,.2*length)
                    draw.polygon([tuple(end),tuple(end-head*direction+halfwidth*normal),tuple(end-head*direction-halfwidth*normal)],fill="#c91e70")
        draw.text((12,12),"SCHEMATIC: exact recorded joint poses",font=_font(16,True),fill="#202c38")
        return im,tcp

    def close(self):
        pass


class Layout:
    def __init__(self, run, start, end):
        self.run,self.start,self.end=run,start,end
        self.font,self.small,self.title=_font(18),_font(13),_font(22,True)
        self.panels=[]
        tt=run.tt
        raw=np.array([_first(r,"raw_theta_J","theta_sw_J",default=[np.nan,np.nan]) for r in run.ticks],float).reshape(-1,2)
        bounded=np.array([_first(r,"qp_theta_J","theta_qp_J",default=[np.nan,np.nan]) for r in run.ticks],float).reshape(-1,2)
        target=np.array([_first(r,"force_target_N","f_d",default=np.nan) for r in run.ticks],float)
        a=run.a
        delta=np.array([applied_qp_delta(r) for r in run.ticks])
        queued=np.array([bool(r.get('pending_command',False)) for r in run.ticks])
        specs=[("Native normal force (N)",[(run.t,a["task_force"][:,2],"#3b424b","Fn"),(tt,target,"#c47c12","target")]),
               ("Executed QP-derived deviation max |delta tau| (Nm)",[(tt,delta,"#9e3b68","executed"),
                    (tt,np.where(queued,delta,np.nan),"#d37716","queued: no new QP")]),
               ("Controller Ec / thresholds (J)",[(a.get("t_end",run.t),a["E_c"],"#1671a5","Ec"),
                    (np.array([start,end]),np.array([run.Emin,run.Emin]),"#858b94","floor"),
                    (tt,run.Emin+raw[:,0],"#d67912","Emin+raw"),(tt,run.Emin+bounded[:,0],"#218c7c","Emin+shaped")]),
               ("Human BH / thresholds (mJ)",[(a.get("t_end",run.t),a["B_H"]*1e3,"#6b4795","BH"),
                    (np.array([start,end]),np.zeros(2),"#858b94","floor"),
                    (tt,raw[:,1]*1e3,"#d67912","raw"),(tt,bounded[:,1]*1e3,"#218c7c","shaped")])]
        for n,(title,curves) in enumerate(specs):self.panels.append(self._chart(title,curves,n))

    def _chart(self,title,curves,n):
        w,h=535,145;left,right,top,bottom=58,523,31,119
        base=Image.new("RGB",(w,h),"#ffffff");d=ImageDraw.Draw(base)
        d.text((8,3),title,font=self.small,fill="#243345")
        values=[np.asarray(y)[np.isfinite(y)] for _,y,_,_ in curves]
        vals=np.concatenate([v for v in values if len(v)]) if any(len(v) for v in values) else np.array([0.,1.])
        lo,hi=float(vals.min()),float(vals.max())
        if n in (0,1,3):lo=min(0.,lo)
        pad=max((hi-lo)*.08,1e-5);lo-=pad;hi+=pad
        def xy(t,y):return (left+(np.asarray(t)-self.start)/(self.end-self.start)*(right-left),bottom-(np.asarray(y)-lo)/(hi-lo)*(bottom-top))
        for frac in [0.,.5,1.]:
            y=bottom-frac*(bottom-top);d.line((left,y,right,y),fill="#e2e6eb")
            d.text((2,y-8),f"{lo+frac*(hi-lo):.3g}",font=self.small,fill="#5b6572")
        for frac in [0.,.5,1.]:
            x=left+frac*(right-left);d.line((x,top,x,bottom),fill="#edf0f4")
            label=f"{self.start+frac*(self.end-self.start):.2f}"
            label_x=min(w-d.textlength(label,font=self.small)-2,max(0,x-d.textlength(label,font=self.small)/2))
            d.text((label_x,bottom+3),label,font=self.small,fill="#5b6572")
        layer=Image.new("RGBA",(w,h),(0,0,0,0));ld=ImageDraw.Draw(layer)
        for t,y,color,label in curves:
            t,y=np.asarray(t),np.asarray(y);valid=np.isfinite(t)&np.isfinite(y)&(t>=self.start)&(t<=self.end)
            indices=np.flatnonzero(valid)
            for run in np.split(indices,np.flatnonzero(np.diff(indices)>1)+1):
                if not len(run):continue
                x,yy=xy(t[run],y[run]);points=list(zip(x.tolist(),yy.tolist()))
                if len(points)>1:ld.line(points,fill=color,width=2)
                else:
                    px,py=points[0];ld.ellipse((px-1,py-1,px+1,py+1),fill=color)
        xlegend=left
        for _,y,color,label in curves:
            if np.isfinite(y).any():
                d.text((xlegend,top-15),label,font=_font(11),fill=color)
                xlegend+=d.textlength(label,font=_font(11))+12
        return base,layer,(left,right,top,bottom)

    def _tcp_inset(self,trace):
        im=Image.new("RGB",(212,172),"#f9fbfd");d=ImageDraw.Draw(im)
        trace=np.asarray(trace,float)
        origin=(self.run.circle["center"][:2] if self.run.circle is not None else trace[0,:2])
        radius=self.run.circle["radius"] if self.run.circle is not None else 0.
        bound=max(.03,1.4*radius,float(np.max(abs(trace[:,:2]-origin))))*1.08
        def project(point):
            return project_xy_equal(point,origin,bound)
        d.text((8,3),"Magnified actual TCP xy",font=_font(12,True),fill="#314052")
        d.rectangle((44,30,168,154),outline="#c3ccd5")
        if self.run.circle is not None:
            th=np.linspace(0,2*np.pi,97);circle=origin+radius*np.c_[np.cos(th),np.sin(th)]
            d.line([project(p) for p in circle],fill="#d89000",width=2)
        if len(trace)>1:d.line([project(p) for p in trace],fill="#078d98",width=2)
        x,y=project(trace[-1]);d.ellipse((x-3,y-3,x+3,y+3),fill="#078d98")
        d.text((22,155),f"xy span +/-{bound*1e3:.1f} mm",font=_font(11),fill="#526574")
        return im

    def compose(self,scene,frame,backend,segment,total_segments,digest,tcp_trace=None,
                playback_rate=1.):
        out=Image.new("RGB",(1280,720),"#f3f6fa");d=ImageDraw.Draw(out)
        mode=frame["mode"];color=MODE_COLORS.get(mode,"#667280")
        state="recorded finite run" if self.run.completed else "RECORDED PREFIX — completion unverified/failed"
        title=("SEGMENTED DIGEST" if digest else "CONTIGUOUS SLOW PLAYBACK" if playback_rate<1.
               else "CONTIGUOUS FAST PLAYBACK" if playback_rate>1. else "CONTINUOUS RECORDED WINDOW")
        d.text((16,8),f"KUKA iiwa | {title} | {state}",font=self.title,fill="#233244")
        d.rounded_rectangle((16,42,723,78),radius=5,fill=color)
        timing=f"t = {frame['t']:.3f} s | {mode} | playback {float(playback_rate)!r}x"
        if frame['qp_deviation_source']=='queued_committed_no_new_QP':timing+=' | QUEUED'
        if digest:timing+=f" | segment {segment+1}/{total_segments}"
        d.text((27,48),timing,font=self.font,fill="white")
        out.paste(scene,(0,88))
        if tcp_trace is not None and len(tcp_trace):out.paste(self._tcp_inset(tcp_trace),(512,382))
        for n,(base,layer,box) in enumerate(self.panels):
            panel=base.copy();left,right,top,bottom=box
            x=int(np.clip(left+(frame["t"]-self.start)/(self.end-self.start)*(right-left),left,right))
            panel.paste(layer.crop((left,top,x+1,bottom+1)),(left,top),layer.crop((left,top,x+1,bottom+1)))
            pd=ImageDraw.Draw(panel);pd.line((x,top,x,bottom),fill="#202d3b",width=1)
            out.paste(panel,(740,88+n*149))
        force=np.linalg.norm(frame["force"])
        qp="unlogged" if not np.isfinite(frame["qp"]) else f"{frame['qp']:.5f} Nm"
        qp_label=('Queued QP deviation (committed; no new solve)' if
                  frame['qp_deviation_source']=='queued_committed_no_new_QP' else 'Current QP-derived deviation')
        text=[f"Fn {frame['Fn']:.3f} N    |fH| {force:.3f} N    pH {frame['pH']*1e3:+.3f} mW",
              f"Ec {frame['Ec']:.6f} J  (floor {self.run.Emin:g})    BH {frame['BH']*1e3:.3f} mJ  (floor 0)",
              f"{qp_label}: {qp} | phase {frame['row'].get('phase',frame['row'].get('task_phase_rad',float('nan'))):.4f} rad",
              "Cyan: actual TCP at video samples. Gold: task circle xy at actual TCP z.",
              f"Magenta: true-point leader; force display {FORCE_ARROW_SCALE_M_PER_N:.2f} m/N (cap {FORCE_ARROW_MAX_LENGTH_M:.2f} m)."]
        for n,line in enumerate(text):d.text((16,566+n*24),line,font=self.small,fill="#243344")
        d.text((16,691),f"{backend} | recorded left poses, no interpolation or integration | actual timestamps shown",font=_font(12),fill="#4f6172")
        if self.run.circle is None:d.text((16,544),"Reference circle unavailable in saved configuration",font=self.small,fill="#a2462e")
        return np.asarray(out)


SWIFT_HELPER = r'''
import Foundation
import AVFoundation
import CoreVideo
import CoreMedia
import ImageIO

func report(_ value:[String:Any]) {
  let data=try! JSONSerialization.data(withJSONObject:value,options:[.sortedKeys])
  print(String(data:data,encoding:.utf8)!)
}
let args=CommandLine.arguments
if args[1] == "inspect" {
  let asset=AVURLAsset(url:URL(fileURLWithPath:args[2]))
  guard let track=asset.tracks(withMediaType:.video).first else { fatalError("no video track") }
  let reader=try AVAssetReader(asset:asset)
  let output=AVAssetReaderTrackOutput(track:track,outputSettings:[kCVPixelBufferPixelFormatTypeKey as String:kCVPixelFormatType_32ARGB])
  reader.add(output);reader.startReading();var count=0
  while output.copyNextSampleBuffer() != nil { count += 1 }
  var previews:[String]=[]
  if args.count>3 && count>0 {
    let folder=URL(fileURLWithPath:args[3],isDirectory:true)
    try FileManager.default.createDirectory(at:folder,withIntermediateDirectories:true)
    let generator=AVAssetImageGenerator(asset:asset)
    generator.appliesPreferredTrackTransform=true
    generator.requestedTimeToleranceBefore = .zero;generator.requestedTimeToleranceAfter = .zero
    for n in Array(Set([0,count/2,count-1])).sorted() {
      let t=CMTime(seconds:Double(n)/Double(track.nominalFrameRate),preferredTimescale:60000)
      let cg=try generator.copyCGImage(at:t,actualTime:nil)
      let url=folder.appendingPathComponent(String(format:"decoded_%06d.png",n))
      let destination=CGImageDestinationCreateWithURL(url as CFURL,"public.png" as CFString,1,nil)!
      CGImageDestinationAddImage(destination,cg,nil);CGImageDestinationFinalize(destination)
      previews.append(url.path)
    }
  }
  report(["decoded_frames":count,"duration_s":CMTimeGetSeconds(asset.duration),"width":Int(track.naturalSize.width),"height":Int(track.naturalSize.height),"fps":track.nominalFrameRate,"decode_ok":reader.status == .completed,"decoded_preview_paths":previews])
} else {
  let width=Int(args[3])!,height=Int(args[4])!,fps=Int(args[5])!
  let writer=try AVAssetWriter(outputURL:URL(fileURLWithPath:args[2]),fileType:.mp4)
  writer.shouldOptimizeForNetworkUse=true
  let input=AVAssetWriterInput(mediaType:.video,outputSettings:[AVVideoCodecKey:AVVideoCodecType.h264,AVVideoWidthKey:width,AVVideoHeightKey:height,AVVideoCompressionPropertiesKey:[AVVideoAverageBitRateKey:2500000,AVVideoMaxKeyFrameIntervalKey:fps*2,AVVideoProfileLevelKey:AVVideoProfileLevelH264HighAutoLevel]])
  input.expectsMediaDataInRealTime=false
  let adaptor=AVAssetWriterInputPixelBufferAdaptor(assetWriterInput:input,sourcePixelBufferAttributes:[kCVPixelBufferPixelFormatTypeKey as String:kCVPixelFormatType_32ARGB,kCVPixelBufferWidthKey as String:width,kCVPixelBufferHeightKey as String:height])
  writer.add(input);writer.startWriting();writer.startSession(atSourceTime:.zero)
  let stream=FileHandle.standardInput,bytes=width*height*3
  var frame=0
  while true {
    var data=Data()
    while data.count<bytes {
      guard let block=try stream.read(upToCount:bytes-data.count),!block.isEmpty else {break}
      data.append(block)
    }
    if data.isEmpty {break}
    guard data.count==bytes else {fatalError("partial RGB frame")}
    while !input.isReadyForMoreMediaData {
      if writer.status == .failed {fatalError(writer.error!.localizedDescription)}
      Thread.sleep(forTimeInterval:0.001)
    }
    var optional:CVPixelBuffer?
    CVPixelBufferCreate(kCFAllocatorDefault,width,height,kCVPixelFormatType_32ARGB,nil,&optional)
    let buffer=optional!;CVPixelBufferLockBaseAddress(buffer,[])
    let dst=CVPixelBufferGetBaseAddress(buffer)!.assumingMemoryBound(to:UInt8.self)
    let stride=CVPixelBufferGetBytesPerRow(buffer)
    data.withUnsafeBytes { raw in
      let src=raw.bindMemory(to:UInt8.self)
      for y in 0..<height {for x in 0..<width {
        let s=(y*width+x)*3,d=y*stride+x*4
        dst[d]=255;dst[d+1]=src[s];dst[d+2]=src[s+1];dst[d+3]=src[s+2]
      }}
    }
    CVPixelBufferUnlockBaseAddress(buffer,[])
    guard adaptor.append(buffer,withPresentationTime:CMTime(value:Int64(frame),timescale:Int32(fps))) else {fatalError("append failed")}
    frame += 1
  }
  input.markAsFinished();let semaphore=DispatchSemaphore(value:0)
  writer.finishWriting {semaphore.signal()};semaphore.wait()
  guard writer.status == .completed else {fatalError(writer.error?.localizedDescription ?? "writer failed")}
  report(["encoded_frames":frame,"width":width,"height":height,"fps":fps,"encoder":"macOS AVFoundation H.264"])
}
'''


def find_ffmpeg(explicit=None):
    if explicit:return str(explicit)
    binary=shutil.which("ffmpeg")
    if binary:return binary
    try:
        import imageio_ffmpeg
        return imageio_ffmpeg.get_ffmpeg_exe()
    except ImportError:
        return None


def render_video(results, out, *, fps=20, start=None, end=None, backend="auto",
                 segmented_digest=False, segments=None, ffmpeg=None, playback_rate=1.):
    if fps != int(fps):raise ValueError("integer fps required")
    out=Path(out)
    if out.exists():raise FileExistsError(out)
    run=RecordedDemo(results)
    start=run.start if start is None else float(start);end=run.end if end is None else float(end)
    if start<run.start-1e-9 or end>run.end+1e-9 or end<=start:
        raise ValueError("requested interval must be within recorded prefix")
    schedule=frame_schedule(start,end,fps,segments=segments,segmented_digest=segmented_digest,
                            playback_rate=playback_rate)
    out.parent.mkdir(parents=True,exist_ok=True)
    encoder=find_ffmpeg(ffmpeg)
    if encoder is None and not shutil.which("swift"):
        raise RuntimeError("supply --ffmpeg; no local ffmpeg or macOS Swift/AVFoundation encoder found")
    scene=None;native_error=None
    if backend in ("native","auto"):
        try:scene=NativeScene(run)
        except Exception as exc:
            native_error=repr(exc)
            if backend=="native":raise
    if scene is None:scene=KinematicScene(run)
    layout=Layout(run,start,end);partial=out.with_name(out.stem+".partial.mp4")
    if partial.exists():raise FileExistsError(partial)
    started=time.perf_counter();csv_path=out.with_suffix(".frames.csv");poster=out.with_suffix(".poster.png")
    indices=[];encoded_metadata={}
    with tempfile.TemporaryDirectory(prefix="kuka-recorded-encoder-") as tmp:
        helper=Path(tmp)/"encode.swift"
        if encoder:
            command=[encoder,"-n","-hide_banner","-loglevel","error","-f","rawvideo","-pix_fmt","rgb24","-s","1280x720","-r",str(int(fps)),"-i","pipe:0","-an","-c:v","libx264","-preset","fast","-crf","22","-pix_fmt","yuv420p","-movflags","+faststart",str(partial)]
        else:
            helper.write_text(SWIFT_HELPER)
            command=[shutil.which("swift"),str(helper),"encode",str(partial.resolve()),"1280","720",str(int(fps))]
        process=subprocess.Popen(command,stdin=subprocess.PIPE,stdout=subprocess.PIPE,stderr=subprocess.PIPE)
        try:
            with csv_path.open("x") as stream:
                writer=csv.writer(stream);writer.writerow(["frame","segment","requested_s","actual_recorded_s","source_index","playback_rate_sim_s_per_video_s","mode","Fn_N","human_force_N","pH_W","Ec_J","BH_J","executed_qp_derived_delta_peak_Nm","qp_deviation_source"])
                previous_segment=None
                for n,(t,segment) in enumerate(schedule):
                    if previous_segment is not None and segment!=previous_segment:scene.path.clear()
                    previous_segment=segment
                    frame=run.frame(t);rgb,_=scene.render(frame)
                    image=layout.compose(rgb,frame,scene.name,segment,max(s for _,s in schedule)+1,
                                         segmented_digest,scene.path,playback_rate)
                    process.stdin.write(image.tobytes());indices.append(frame["index"])
                    writer.writerow([n,segment,t,frame["t"],frame["index"],playback_rate,frame["mode"],frame["Fn"],np.linalg.norm(frame["force"]),frame["pH"],frame["Ec"],frame["BH"],frame["qp"],frame['qp_deviation_source']])
                    if n==0:Image.fromarray(image).save(poster)
                    if n==0 or (n+1)%(fps*5)==0 or n==len(schedule)-1:
                        print(json.dumps(dict(rendered_frames=n+1,total=len(schedule),actual_time_s=frame["t"])),flush=True)
        finally:
            scene.close();process.stdin.close()
        stdout=process.stdout.read().decode("utf-8",errors="replace")
        stderr=process.stderr.read().decode("utf-8",errors="replace");code=process.wait()
        if code:raise RuntimeError(f"encoder exit {code}: {stderr[-2500:]}")
        if encoder:
            checked=subprocess.run([encoder,"-hide_banner","-loglevel","error","-i",str(partial),"-map","0:v:0","-f","null","-","-progress","pipe:1","-nostats"],capture_output=True,text=True)
            progress=dict(line.split("=",1) for line in checked.stdout.splitlines() if "=" in line)
            qa=dict(decoded_frames=int(progress.get("frame",0)),duration_s=float(progress.get("out_time_us",0))/1e6,decode_ok=checked.returncode==0,width=1280,height=720,fps=fps)
            qa_folder=out.with_suffix(".qa");qa_folder.mkdir(exist_ok=False)
            selected=sorted(set([0,len(schedule)//2,len(schedule)-1]))
            expression="+".join(f"eq(n\\,{n})" for n in selected)
            extracted=subprocess.run([encoder,"-hide_banner","-loglevel","error","-i",str(partial),"-vf",f"select={expression}","-vsync","vfr",str(qa_folder/"decoded_%06d.png")],capture_output=True,text=True)
            if extracted.returncode:raise RuntimeError(extracted.stderr[-1000:])
            qa["decoded_preview_paths"]=[str(p) for p in sorted(qa_folder.glob("*.png"))]
        else:
            encoded_metadata=json.loads(stdout.strip().splitlines()[-1])
            checked=subprocess.run([shutil.which("swift"),str(helper),"inspect",str(partial.resolve()),str(out.with_suffix(".qa").resolve())],capture_output=True,text=True)
            if checked.returncode:raise RuntimeError(checked.stderr[-2500:])
            qa=json.loads(checked.stdout.strip().splitlines()[-1])
        if not qa["decode_ok"] or qa["decoded_frames"]!=len(schedule):
            raise RuntimeError(f"decode/frame-count QA failed: {qa}")
        partial.rename(out)
    sources={name:dict(bytes=(run.root/name).stat().st_size,sha256=hashlib.sha256((run.root/name).read_bytes()).hexdigest()) for name in ["physical_log.npz","ticks.json","summary.json","config.json","events.json"] if (run.root/name).is_file()}
    selected_ticks=[r for r in run.ticks if any(lo<=r['t_s']<hi for lo,hi in (segments or [(start,end)]))]
    epsilon=float(run.config.get('config',{}).get('intervention_epsilon_Nm',1e-8))
    queued_ticks=[r for r in selected_ticks if qp_deviation_source(r)=='queued_committed_no_new_QP']
    new_ticks=[r for r in selected_ticks if qp_deviation_source(r)=='current_Track_or_Recover_QP']
    stats=dict(scope='saved executed fast ticks in selected interval(s), not video-frame counts',intervention_epsilon_Nm=epsilon,
        new_Track_QP_steps=sum(r.get('mode')=='Track' and r.get('qp_status','not_run')!='not_run' for r in new_ticks),
        new_Recover_QP_steps=sum(r.get('mode')=='Recover' and r.get('qp_status','not_run')!='not_run' for r in new_ticks),
        new_Track_intervention_steps=sum(r.get('mode')=='Track' and applied_qp_delta(r)>epsilon for r in new_ticks),
        queued_committed_steps=len(queued_ticks),queued_nonzero_deviation_steps=sum(applied_qp_delta(r)>epsilon for r in queued_ticks),
        queued_peak_deviation_Nm=max([applied_qp_delta(r) for r in queued_ticks if np.isfinite(applied_qp_delta(r))],default=0.))
    result=dict(video=str(out),bytes=out.stat().st_size,sha256=hashlib.sha256(out.read_bytes()).hexdigest(),
        source=str(run.root.resolve()),sources=sources,frames=len(schedule),fps=fps,size=[1280,720],
        requested_window_s=[start,end],recorded_prefix_s=[run.start,run.end],completed_source=run.completed,
        segmented_digest=segmented_digest,segments=segments or [[start,end]],pose_sampling="recorded left sample; no interpolation, controller, integration or future pose",
        playback_rate_simulation_s_per_video_s=playback_rate,encoded_duration_expected_s=len(schedule)/fps,
        QP_execution_statistics=stats,
        actual_timestamp_error_max_s=max(t-run.t[i] for (t,_),i in zip(schedule,indices)),
        frame_pose_sha256=hashlib.sha256(run.a["q"][indices].tobytes()).hexdigest(),backend=scene.name,native_error=native_error,
        reference_circle=None if run.circle is None else run.circle["source"],**force_arrow_metadata(),
        reference_circle_z_display="planar XY task circle drawn at actual current TCP z; not a normal position target",
        encoder="ffmpeg H.264/yuv420p" if encoder else "macOS AVFoundation H.264",encoder_metadata=encoded_metadata,
        qa=qa,frame_csv=str(csv_path),poster=str(poster),render_wall_s=time.perf_counter()-started,
        limitation="visual playback of saved deterministic evidence; no real-time or final acceptance claim")
    out.with_suffix(".json").write_text(json.dumps(result,indent=2)+"\n")
    return result


def main(argv=None):
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--results",type=Path,required=True);parser.add_argument("--out",type=Path,required=True)
    parser.add_argument("--fps",type=int,default=20);parser.add_argument("--start",type=float);parser.add_argument("--end",type=float)
    parser.add_argument("--playback-rate",type=float,default=1.,help="positive simulation seconds/video second; .1 is contiguous slow playback")
    parser.add_argument("--backend",choices=["auto","native","kinematic"],default="auto")
    parser.add_argument("--ffmpeg",type=Path);parser.add_argument("--segmented-digest",action="store_true")
    parser.add_argument("--segments",help="absolute recorded intervals a:b,c:d; requires --segmented-digest")
    args=parser.parse_args(argv)
    segments=[tuple(map(float,pair.split(":"))) for pair in args.segments.split(",")] if args.segments else None
    print(json.dumps(render_video(args.results,args.out,fps=args.fps,start=args.start,end=args.end,
        backend=args.backend,segmented_digest=args.segmented_digest,segments=segments,ffmpeg=args.ffmpeg,
        playback_rate=args.playback_rate),sort_keys=True))
    return 0


if __name__=="__main__":raise SystemExit(main())
