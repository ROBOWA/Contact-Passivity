"""Native recorded-pose Stage12 planar-link4 playback, never a new simulation."""
from __future__ import annotations

import argparse
import json
from pathlib import Path
import shutil

import numpy as np
from PIL import Image,ImageDraw

from . import stage11_visuals as previous
from . import stage10_visuals as presentation
from . import continuous_demo_visuals as base
from .stage12_evidence import sha,plot


def validate_output_paths(video,figure):
    """Each artifact owns its JSON sidecar; reject collisions before writes."""
    if video is not None and figure is not None and Path(video).resolve().with_suffix('.json')==Path(figure).resolve().with_suffix('.json'):
        raise ValueError('video and plot require distinct stems so their JSON metadata cannot overwrite')


class Stage12Layout(previous.GravityLayout):
    table_normal_world=None

    def __init__(self,run,start,end):
        super().__init__(run,start,end)
        n=np.asarray(self.table_normal_world,float)
        if n.shape!=(3,) or not np.isfinite(n).all():raise ValueError('compiled native table normal required')
        self.max_out_of_plane_N=float(abs(run.a['human_force']@n).max(initial=0.))
        self.human_hit=next((x for x in self.hits if x['channel']=='H'),None)

    def compose(self,scene,frame,backend,segment,total_segments,digest,tcp_trace=None,playback_rate=1.):
        result=super().compose(scene,frame,backend,segment,total_segments,digest,tcp_trace,playback_rate)
        image=Image.fromarray(result);d=ImageDraw.Draw(image)
        d.rectangle((0,0,1279,44),fill='#20334b')
        lower=self.run.config.get('config',{}).get('Track_force_low_N',6.)
        bound='OFF' if lower is None else f'{lower:g}N'
        rate=presentation.playback_label(playback_rate) or '1x'
        label='STOPPED PREFIX' if self.run.summary.get('first_failure') is not None else 'BOUNDED APPLIED TRIAL'
        title=f'Stage12 | PLANAR link4 | Track force lower {bound} | {label} | {rate}'
        d.text((13,11),title,font=base._font(17,True),fill='white')
        d.rectangle((0,671,1279,719),fill=presentation.BG)
        hit='H raw guard NOT observed' if self.human_hit is None else f"ACTUAL H raw guard {self.human_hit['time_s']:.3f}s"
        d.text((12,675),f"{hit}. max native |F dot table normal|={self.max_out_of_plane_N:.3g}N. E debit=Wa-deltaUg; both hard bank floors0.",font=base._font(10),fill=presentation.MUTED)
        d.text((12,696),'Known marker always; actual force ON robot arrow0.30m/N capped0.18m, offset(+.1,-.1,+.1)m. Paid card is cumulative; dated jump is current. No ghost.',font=base._font(10),fill=presentation.MUTED)
        return np.asarray(image)


def render(results,out,*,model_path,fps=20,start=None,end=None,playback_rate=1.):
    import mujoco
    results,out,model_path=map(Path,(results,out,model_path))
    model=mujoco.MjModel.from_binary_path(str(model_path));data=mujoco.MjData(model)
    with np.load(results/'physical_log.npz',allow_pickle=False) as z:data.qpos[:]=z['q'][0]
    mujoco.mj_kinematics(model,data);n=data.geom_xmat[model.geom('tabletop').id].reshape(3,3)[:,2].copy();n/=np.linalg.norm(n)
    class ExactPlanarLayout(Stage12Layout):table_normal_world=n
    frozen=out.with_name(out.stem+'_stage12_sources');frozen.mkdir(parents=True,exist_ok=False);hashes={}
    for name in ('stage12_visuals.py','stage12_evidence.py'):
        path=Path(__file__).with_name(name);shutil.copyfile(path,frozen/name);hashes[name]=sha(path)
    original=previous.GravityLayout
    try:
        previous.GravityLayout=ExactPlanarLayout
        meta=previous.render(results,out,model_path=model_path,fps=fps,start=start,end=end,playback_rate=playback_rate)
    finally:previous.GravityLayout=original
    cfg=json.loads((results/'config.json').read_text())['config'];summary=json.loads((results/'summary.json').read_text())
    meta.update(stage12_renderer=dict(path=str(Path(__file__).resolve()),sha256=sha(__file__),frozen_sources=str(frozen.resolve()),source_sha256=hashes),
        table_normal_world=n.tolist(),Track_force_low_N=cfg.get('Track_force_low_N',6.),
        experiment_scope='independently admitted bounded actual native simulation; not an uninterrupted full-mission reproduction',
        actual_stop_or_completion=summary.get('first_failure'),
        no_H_guard_claim_without_actual_event=True,zero_contact_scope='Track lower row may be disabled; contact separation is actual Fn and separately quantified',
        guard_display='actual logged raw R_H+eta_H, not shaping and not a fabricated intersection')
    out.with_suffix('.json').write_text(json.dumps(meta,indent=2,allow_nan=False)+'\n');return meta


def main(argv=None):
    p=argparse.ArgumentParser(description=__doc__);p.add_argument('--results',required=True,type=Path);p.add_argument('--model',required=True,type=Path)
    p.add_argument('--out',type=Path);p.add_argument('--plot',type=Path);p.add_argument('--start',type=float);p.add_argument('--end',type=float);p.add_argument('--playback-rate',type=float,default=1.);p.add_argument('--fps',type=int,default=20);a=p.parse_args(argv)
    try:validate_output_paths(a.out,a.plot)
    except ValueError as exc:p.error(str(exc))
    if a.out:
        r=render(a.results,a.out,model_path=a.model,fps=a.fps,start=a.start,end=a.end,playback_rate=a.playback_rate)
        print(json.dumps({k:r.get(k) for k in ('video','bytes','sha256','frames','fps','actual_time_range_s')}))
    if a.plot:print(json.dumps(plot(a.results,a.plot,model_path=a.model)))
    if not a.out and not a.plot:p.error('choose --out and/or --plot')


if __name__=='__main__':main()
