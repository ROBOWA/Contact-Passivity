"""Render saved capacity-study diagnostics with explicit actual bank settings.

Read-only pose playback. The underlying continuous renderer retains the saved
mode/event and completion semantics; only presentation annotations are added.
"""
import argparse
import hashlib
import json
from pathlib import Path

import numpy as np
from PIL import ImageDraw

from . import continuous_demo_visuals as visuals


class CapacityLayout(visuals.Layout):
    completion_note=None
    def _chart(self, title, curves, n):
        cfg=self.run.config.get('config',{})
        cap=cfg.get('b_E_cap_J')
        if n==2 and cap is not None:
            actual_Ec_cap=self.run.Emin+float(cap)
            curves=list(curves)+[(np.array([self.start,self.end]),np.full(2,actual_Ec_cap),
                '#a94b42',f'Ec cap{actual_Ec_cap:g}')]
        return super()._chart(title,curves,n)

    def compose(self,*args,**kwargs):
        image=super().compose(*args,**kwargs)
        from PIL import Image
        image=Image.fromarray(image);draw=ImageDraw.Draw(image)
        cfg=self.run.config.get('config',{})
        radius=float(self.run.circle['radius']) if self.run.circle else float('nan')
        cap=cfg.get('b_E_cap_J');initial=cfg.get('b_E0_J')
        cap_text='uncapped' if cap is None else f'bE cap{float(cap):g}J'
        status=((self.completion_note or 'saved complete run') if self.run.completed
                else 'DIAGNOSTIC: requested sequence incomplete')
        title=f'{radius*2000:g}mm | {cap_text} / initial bE{float(initial):g}J | {status}'
        draw.rectangle((0,0,1279,40),fill='#f3f6fa')
        draw.text((16,8),title,font=visuals._font(20,True),fill='#233244')
        return np.asarray(image)


def render_capacity(results,out,*,fps=20,completion_note=None):
    if completion_note:
        summary=json.loads((Path(results)/'summary.json').read_text())
        if summary.get('complete_continuous_pass') is not True:
            raise ValueError('a completion note requires saved complete_continuous_pass=True')
    class ConfiguredCapacityLayout(CapacityLayout): pass
    ConfiguredCapacityLayout.completion_note=completion_note
    original=visuals.Layout
    try:
        visuals.Layout=ConfiguredCapacityLayout
        meta=visuals.render_video(results,out,fps=fps,backend='native')
    finally: visuals.Layout=original
    meta['presentation_annotation']='Actual configured available-energy cap and initial bank; saved completion/modes unchanged'
    meta['presentation_completion_note']=completion_note
    meta['renderer_adapter_source']=dict(path=__file__,sha256=hashlib.sha256(Path(__file__).read_bytes()).hexdigest())
    Path(out).with_suffix('.json').write_text(json.dumps(meta,indent=2)+'\n')
    return meta


def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('--results',required=True,type=Path);p.add_argument('--out',required=True,type=Path)
    p.add_argument('--fps',type=int,default=20)
    p.add_argument('--completion-note',help='presentation note allowed only for a saved accepted source')
    a=p.parse_args()
    print(json.dumps(render_capacity(a.results,a.out,fps=a.fps,completion_note=a.completion_note),sort_keys=True))


if __name__=='__main__':main()
