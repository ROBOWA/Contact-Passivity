"""Actual recorded Stage11 gravity-settled banks and mapped-link playback.

This adapter uses the archived compiled plant and recorded poses only. The
displayed E bank is the actual gravity-settled ledger, never a display-only
shift of the old bank. Pa remains actual physical actuator power. There is no
unmatched ghost and no newly synthesized human input.
"""
from __future__ import annotations

import argparse
import hashlib
import json
from pathlib import Path
import shutil

import numpy as np
from PIL import Image,ImageDraw

from . import continuous_demo_visuals as base
from . import stage10_visuals as old


def sha(path):return hashlib.sha256(Path(path).read_bytes()).hexdigest()


def validate_gravity_channels(arrays,config):
    mode=config.get('config',config).get('controller_accounting')
    if mode!='gravity_settled':raise ValueError('Stage11 display requires an actual gravity_settled controller account')
    keys=('U_g_start','U_g_end','delta_U_g_J','W_E_debit_J','P_E_residual','P_g_instantaneous','controller_accounting')
    if any(k not in arrays for k in keys):raise ValueError('missing native gravity settlement evidence')
    n=len(arrays['t'])
    for key in (*keys[:-1],'P_a','t','t_end'):
        value=np.asarray(arrays[key])
        if value.shape!=(n,) or not np.isfinite(value).all():raise ValueError('finite aligned scalar native gravity channels required')
    if not np.all(np.asarray(arrays['controller_accounting'])=='gravity_settled'):
        raise ValueError('mixed accounting modes cannot be rendered as one gravity-settled run')
    step=np.asarray(arrays['t_end'])-np.asarray(arrays['t'])
    # Native settlement uses the exact configured timestep, not the accumulated
    # floating clock difference; accept only its recorded .25ms realization.
    if np.max(abs(step-.00025))>1e-9:raise ValueError('unexpected native step')
    du=np.asarray(arrays['delta_U_g_J']);wa=np.asarray(arrays['P_a'])*.00025
    errors=dict(potential_difference_J=float(np.max(abs(du-(arrays['U_g_end']-arrays['U_g_start'])))),
        residual_work_J=float(np.max(abs(arrays['W_E_debit_J']-(wa-du)))),
        residual_rate_W=float(np.max(abs(arrays['P_E_residual']-arrays['W_E_debit_J']/.00025))))
    if errors['potential_difference_J']>1e-10 or errors['residual_work_J']>1e-10 or errors['residual_rate_W']>1e-7:
        raise ValueError('display source is not consistent native residual-work settlement')
    return dict(mode=mode,channels=keys,errors=errors,
        scope='native residual ledger channels checked; bank display is unmodified E_c_start-Emin, not old bE plus a visual correction')


def human_site(run):
    path=run.root/'human_contact_site.json'
    if path.exists():record=json.loads(path.read_text());body=record['body'];local=record.get('local',record.get('local_m'))
    elif run.root.joinpath('entry_Yield.json').exists():
        record=json.loads((run.root/'entry_Yield.json').read_text());program=record['actual_program'];body=program['body'];local=program['local']
    else:
        inputs=old.read(run.root/'inputs.json',[]);cfg=run.config.get('config',{})
        if inputs and 'body' in inputs[0]:body=inputs[0]['body'];local=inputs[0]['local'];record=inputs[0]
        elif 'human_body' in cfg and ('human_local_m' in cfg or 'human_local' in cfg):
            body=cfg['human_body'];local=cfg.get('human_local_m',cfg.get('human_local'));record=cfg
        else:raise ValueError('mapped body/local metadata required, also for a no-human shadow')
    local=np.asarray(local,float)
    if local.shape!=(3,) or not np.isfinite(local).all():raise ValueError('finite mapped material point required')
    return dict(body=body,local=local.tolist(),metadata=record)


def validate_site_at_initial_pose(run,model_path,site):
    import mujoco
    model=mujoco.MjModel.from_binary_path(str(model_path));d=mujoco.MjData(model)
    d.qpos[:]=run.a['q'][0];mujoco.mj_kinematics(model,d)
    body=model.body(site['body']).id;point=d.xpos[body]+d.xmat[body].reshape(3,3)@np.asarray(site['local'])
    error=float(np.max(abs(point-run.a['human_point'][0])))
    if error>1e-9:raise ValueError('rendered known material point differs from the actual logged mapping')
    return error


class GravityLayout(old.PresentationLayout):
    def __init__(self,run,start,end):
        self.gravity_validation=validate_gravity_channels(run.a,run.config)
        self.site=human_site(run)
        super().__init__(run,start,end)

    def _chart(self,title,curves,n):
        if n==2:
            title='Gravity-settled available E [J]'
            curves=[(t,y,c,'BEg' if label=='bE' else label,step) for t,y,c,label,step in curves]
        return super()._chart(title,curves,n)

    def _chambers(self,frame):
        image=super()._chambers(frame);d=ImageDraw.Draw(image)
        d.rectangle((0,0,190,27),fill='white');d.text((8,8),'GRAVITY-SETTLED E',font=base._font(12,True),fill=old.INK)
        d.rectangle((10,29,95,46),fill='white');d.text((12,31),'BEg [J]',font=base._font(12,True),fill=old.COLORS['E'])
        return image

    def _motion_insets(self,frame,trace):
        image=super()._motion_insets(frame,trace);d=ImageDraw.Draw(image)
        d.rectangle((323,4,629,25),fill='white')
        d.text((326,7),f"Known {self.site['body']} point / actual onset",font=base._font(12,True),fill=old.INK)
        return image

    def compose(self,scene,frame,backend,segment,total_segments,digest,tcp_trace=None,playback_rate=1.):
        result=super().compose(scene,frame,backend,segment,total_segments,digest,tcp_trace,playback_rate)
        image=Image.fromarray(result);draw=ImageDraw.Draw(image);draw.rectangle((0,0,1279,44),fill='#20334b')
        complete=self.run.completed or self.run.summary.get('protocol_completed') is True
        label=old.playback_label(playback_rate) or 'CONTINUOUS 1x'
        title=f"KUKA iiwa | 200 mm / 10 N | GRAVITY-SETTLED E | {self.site['body']} | {label}"
        draw.text((14,10),title,font=base._font(17,True),fill='white')
        if not complete:draw.text((1101,12),'PREFIX',font=base._font(14,True),fill='#ffe3b1')
        index=frame['index'];a=self.run.a
        draw.rectangle((0,671,1279,719),fill=old.BG)
        draw.text((12,675),f"Native E debit: Wa - deltaUg; actual Pa {a['P_a'][index]:+.4f} W, deltaUg/dt {a['delta_U_g_J'][index]/.00025:+.4f} W, residual {a['P_E_residual'][index]:+.4f} W. No display-only bank shift.",font=base._font(10),fill=old.MUTED)
        draw.text((12,696),'Marker = known body point (always); raw force ON robot: 0.30 m/N, cap0.18m, offset(+.1,-.1,+.1)m. Gold = XY reference projected at TCP height. No ghost.',font=base._font(10),fill=old.MUTED)
        return np.asarray(image)


def render(results,out,*,model_path,fps=20,start=None,end=None,playback_rate=1.):
    import mujoco
    from .scene import ArmIndex
    results,out,model_path=map(Path,(results,out,model_path))
    run=base.RecordedDemo(results);validation=validate_gravity_channels(run.a,run.config);site=human_site(run)
    point_error=validate_site_at_initial_pose(run,model_path,site)
    class ExactNativeScene(base.NativeScene):
        name='Archived native MuJoCo model / recorded-pose playback'
        def __init__(self,record,width=730,height=470):
            self.mj,self.run,self.width,self.height=mujoco,record,width,height
            self.model=mujoco.MjModel.from_binary_path(str(model_path));self.arm=ArmIndex.from_model(self.model)
            self.data=mujoco.MjData(self.model);self.renderer=mujoco.Renderer(self.model,width=width,height=height,max_geom=12000)
            self.camera=mujoco.MjvCamera();self.camera.lookat[:]=[.4,.02,.32]
            self.camera.distance=1.6;self.camera.azimuth=135.;self.camera.elevation=-24.;self.path=[]
    frozen=out.with_name(out.stem+'_renderer_sources');frozen.mkdir(parents=True,exist_ok=False);hashes={}
    for name in ('stage11_visuals.py','stage10_visuals.py','continuous_demo_visuals.py','stage9_evidence.py','stage9_visuals.py'):
        path=Path(__file__).with_name(name);shutil.copyfile(path,frozen/name);hashes[name]=sha(path)
    original_scene,original_layout,offset=base.NativeScene,base.Layout,base.FORCE_ARROW_DISPLAY_OFFSET_M
    try:
        base.NativeScene,base.Layout=ExactNativeScene,GravityLayout;base.FORCE_ARROW_DISPLAY_OFFSET_M=old.FORCE_DISPLAY_OFFSET_M
        metadata=base.render_video(results,out,fps=fps,start=start,end=end,playback_rate=playback_rate,backend='native')
    finally:base.NativeScene,base.Layout,base.FORCE_ARROW_DISPLAY_OFFSET_M=original_scene,original_layout,offset
    metadata.update(presentation_source=dict(path=__file__,sha256=sha(__file__)),
        frozen_renderer_sources=dict(directory=str(frozen.resolve()),sha256=hashes),
        archived_native_model=dict(path=str(model_path.resolve()),sha256=sha(model_path)),
        gravity_native_validation=validation,human_site=site,initial_point_mapping_error_m=point_error,
        energy_semantics='BEg=actual native gravity-settled available Ec-Emin; physical Pa unchanged; signed deltaUg settled before cap, current common backup thresholds use the same mode',
        mode_display='finite protocol completion' if run.summary.get('protocol_completed') else 'saved complete run' if run.completed else 'recorded prefix',
        shadow='none; onset displacement includes wiping/coast and is not matched causal deflection',
        cumulative_payment_label='green paid E->H is cumulative historical payment; only dated jump annotation denotes a recent actual transfer')
    out.with_suffix('.json').write_text(json.dumps(metadata,indent=2,allow_nan=False)+'\n')
    return metadata


def plot_gravity(results,out):
    """Actual logged residual settlement and threshold-aware banks, no replay."""
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    run=base.RecordedDemo(results);validation=validate_gravity_channels(run.a,run.config);a=run.a
    t=a['t'];te=a['t_end'];tt=run.tt;dt=.00025;R=np.array([old._vec(r,'reserves_J') for r in run.ticks]);raw=np.array([old._vec(r,'raw_theta_J') for r in run.ticks]);qp=np.array([old._vec(r,'theta_qp_J') for r in run.ticks])
    fig,axes=plt.subplots(5,1,figsize=(13,13),sharex=True,constrained_layout=True)
    for ax in axes:ax.grid(alpha=.2)
    axes[0].plot(te,a['b_E'],label='ACTUAL gravity-settled BEg');axes[0].step(tt,R[:,0],where='post',label='New common backup R_E');axes[0].step(tt,raw[:,0],where='post',label='Actual raw E switch');axes[0].step(tt,qp[:,0],where='post',ls='--',label='Shaped E coefficient');axes[0].axhline(0,color='black',lw=.8);axes[0].set(ylabel='Available E [J]')
    axes[1].plot(te,a['B_H']*1000,label='ACTUAL BH');axes[1].step(tt,raw[:,1]*1000,where='post',label='Actual raw H switch');axes[1].step(tt,qp[:,1]*1000,where='post',ls='--',label='Shaped H coefficient');axes[1].axhline(0,color='black',lw=.8);axes[1].set(ylabel='Available H [mJ]')
    axes[2].plot(t,a['P_a'],label='Physical Pa');axes[2].plot(t,a['delta_U_g_J']/dt,label='Signed native deltaUg/dt');axes[2].plot(t,a['P_E_residual'],label='Actual residual debit rate');axes[2].set(ylabel='Power/rate [W]')
    axes[3].plot(te,np.cumsum(a['P_a']*dt),label='Actual cumulative actuator work');axes[3].plot(te,np.cumsum(a['delta_U_g_J']),label='Actual cumulative deltaUg');axes[3].plot(te,np.cumsum(a['W_E_debit_J']),label='Residual work charged to E');axes[3].set(ylabel='Signed work [J]')
    axes[4].plot(t,(a['P_g_instantaneous']-a['delta_U_g_J']/dt),label='G(q)dotq - deltaUg/dt, not filtered');axes[4].set(ylabel='Quadrature difference [W]',xlabel='Actual recorded time [s]')
    for ax in axes:ax.legend(loc='best',fontsize=8)
    fig.suptitle('Actual gravity-settled native ledger / independent human bank\nNo gravity-only one-sided credit, bottom clipping, reset or display correction')
    out=Path(out);out.parent.mkdir(parents=True,exist_ok=True);fig.savefig(out,dpi=150);plt.close(fig)
    metadata=dict(plot=str(out.resolve()),sha256=sha(out),physical_log_sha256=sha(run.root/'physical_log.npz'),validation=validation,
        total_actual_actuator_work_J=float(a['P_a'].sum()*dt),total_conservative_exchange_J=float(a['delta_U_g_J'].sum()),
        total_residual_debit_J=float(a['W_E_debit_J'].sum()),gravity_instantaneous_left_quadrature_error_J=float((a['P_g_instantaneous']*dt-a['delta_U_g_J']).sum()),
        scope='actual new-run native channels; no controlled behavior inferred from old shadow trace')
    out.with_suffix('.json').write_text(json.dumps(metadata,indent=2)+'\n');return metadata


def paired_pose(actual,shadow,out,*,model_path,proof,csv_path=None,start=None,end=None):
    """Matched SAME-link point comparison, never a cross-link ghost/ablation."""
    a,b=base.RecordedDemo(actual),base.RecordedDemo(shadow)
    for run in (a,b):validate_gravity_channels(run.a,run.config)
    sa,sb=human_site(a),human_site(b)
    if sa['body']!=sb['body'] or not np.array_equal(np.asarray(sa['local']),np.asarray(sb['local'])):
        raise ValueError('same mapped body/local point required for matched material displacement')
    errors=[validate_site_at_initial_pose(run,model_path,site) for run,site in ((a,sa),(b,sb))]
    import mujoco
    def tcp(q,v=None):
        model=mujoco.MjModel.from_binary_path(str(model_path));d=mujoco.MjData(model);sid=model.site('tcp').id
        p=np.empty((len(q),3));velocity=np.empty_like(p) if v is not None else None;jac=np.empty((3,model.nv))
        for i,row in enumerate(q):
            d.qpos[:]=row;mujoco.mj_kinematics(model,d);mujoco.mj_comPos(model,d);p[i]=d.site_xpos[sid]
            if v is not None:mujoco.mj_jacSite(model,d,jac,None,sid);velocity[i]=jac@v[i]
        return p,velocity
    original_positions,original_signals=old._tool_positions,old.aligned_signals
    def signals(run):
        result=original_signals(run);_,velocity=tcp(run.a['q'],run.a['qvel'])
        result['TCP_tangent_velocity_m_s']=np.einsum('ij,ij->i',velocity,result['reference_tangent'])
        inactive=~np.isin(result['mode'],['Track','Recover']);result['TCP_tangent_velocity_m_s'][inactive]=np.nan
        result['TCP_velocity_source']='actual archived model FK/Jacobian at recorded q/qd, no dynamics'
        return result
    try:
        old._tool_positions=lambda q:tcp(q)[0];old.aligned_signals=signals
        result=old.pose_deviation_plot(actual,shadow,out,proof=proof,csv_path=csv_path,start=start,end=end)
    finally:old._tool_positions,old.aligned_signals=original_positions,original_signals
    result.update(controller_accounting='gravity_settled',same_mapped_material_point=dict(body=sa['body'],local=sa['local']),
        archived_native_model=dict(path=str(Path(model_path).resolve()),sha256=sha(model_path)),
        initial_point_mapping_errors_m=errors,
        comparison_scope='same-start actual/no-human SAME mapped point; cross-link joint/point comparisons are separate and not substituted')
    Path(out).with_suffix('.json').write_text(json.dumps(result,indent=2,allow_nan=False)+'\n');return result


def geometry_view(results,out,*,model_path):
    """Actual archived pose/model; normal arrows are geometry, not force data."""
    import mujoco
    results,out,model_path=map(Path,(results,out,model_path));run=base.RecordedDemo(results);site=human_site(run)
    point_error=validate_site_at_initial_pose(run,model_path,site)
    model=mujoco.MjModel.from_binary_path(str(model_path));data=mujoco.MjData(model);data.qpos[:]=run.a['q'][0]
    mujoco.mj_kinematics(model,data);mujoco.mj_comPos(model,data)
    bid=model.body(site['body']).id;p=data.xpos[bid]+data.xmat[bid].reshape(3,3)@np.asarray(site['local'])
    oldbid=model.body('link5').id;oldp=data.xpos[oldbid]+data.xmat[oldbid].reshape(3,3)@np.array([0.,.04,.12])
    normal=np.asarray(site['metadata'].get('surface_normal_local',[0.,0.,1.]),float);normal=data.xmat[bid].reshape(3,3)@normal;normal/=np.linalg.norm(normal)
    camera=mujoco.MjvCamera();camera.lookat[:]=[.4,.02,.43];camera.distance=1.28;camera.azimuth=135.;camera.elevation=-24.
    renderer=mujoco.Renderer(model,width=1280,height=720,max_geom=12000)
    try:
        renderer.update_scene(data,camera=camera)
        def sphere(point,color,radius):
            g=renderer.scene.geoms[renderer.scene.ngeom];mujoco.mjv_initGeom(g,mujoco.mjtGeom.mjGEOM_SPHERE,np.array([radius,0.,0.]),point,np.eye(3).ravel(),np.array(color));renderer.scene.ngeom+=1
        sphere(p,[.1,1.,.35,1.],.008);sphere(oldp,[.2,.6,1.,1.],.007)
        g=renderer.scene.geoms[renderer.scene.ngeom];mujoco.mjv_initGeom(g,mujoco.mjtGeom.mjGEOM_ARROW,np.zeros(3),np.zeros(3),np.eye(3).ravel(),np.array([.1,1.,.9,1.]));mujoco.mjv_connector(g,mujoco.mjtGeom.mjGEOM_ARROW,.004,p,p+.05*normal);renderer.scene.ngeom+=1
        image=Image.fromarray(renderer.render())
    finally:renderer.close()
    draw=ImageDraw.Draw(image);draw.rectangle((0,0,1279,94),fill='#20334b')
    draw.text((15,10),'KINEMATIC GEOMETRY ONLY | actual archived pose/model | no input or new run',font=base._font(20,True),fill='white')
    draw.text((15,42),f"GREEN: selected {site['body']} point; BLUE: old link5 point; CYAN: 50mm surface NORMAL (NOT FORCE)",font=base._font(16),fill='white')
    draw.text((15,68),'Selected point is on the exposed visual mesh; collision proxy is a separate conservative envelope.',font=base._font(15),fill='white')
    draw.rectangle((0,657,1279,719),fill='#20334b');draw.text((15,669),f"{site['body']} local [m]: {np.array2string(np.asarray(site['local']),precision=6)}; world [m]: {np.array2string(p,precision=6)}",font=base._font(16),fill='white')
    draw.text((15,695),'No controller, force prediction, integration, imposed pose motion or contact experiment is performed.',font=base._font(13),fill='white')
    out.parent.mkdir(parents=True,exist_ok=True);image.save(out)
    result=dict(plot=str(out.resolve()),sha256=sha(out),source_time_s=run.start,source_q=run.a['q'][0].tolist(),
        model=dict(path=str(model_path.resolve()),sha256=sha(model_path)),selected_site=site,world_point_m=p.tolist(),world_surface_normal=normal.tolist(),old_link5_point_world_m=oldp.tolist(),
        initial_logged_point_error_m=point_error,scope='Static native renderer of actual archived pose. Geometric normal arrow only, not a physical force or new simulation result.')
    out.with_suffix('.json').write_text(json.dumps(result,indent=2)+'\n');return result


def main(argv=None):
    p=argparse.ArgumentParser(description=__doc__);p.add_argument('--results',required=True,type=Path);p.add_argument('--out',type=Path);p.add_argument('--model',type=Path);p.add_argument('--plot',type=Path);p.add_argument('--start',type=float);p.add_argument('--end',type=float);p.add_argument('--playback-rate',type=float,default=1.);p.add_argument('--fps',type=int,default=20);p.add_argument('--shadow',type=Path);p.add_argument('--shadow-proof',type=Path);p.add_argument('--pose-plot',type=Path);p.add_argument('--csv',type=Path);p.add_argument('--geometry',type=Path);a=p.parse_args(argv)
    if a.out:
        if a.model is None:p.error('--out requires the actual archived --model')
        print(json.dumps(render(a.results,a.out,model_path=a.model,fps=a.fps,start=a.start,end=a.end,playback_rate=a.playback_rate)))
    if a.plot:print(json.dumps(plot_gravity(a.results,a.plot)))
    if a.pose_plot:
        if a.shadow is None or a.shadow_proof is None or a.model is None:p.error('--pose-plot requires --shadow, --shadow-proof and actual --model')
        print(json.dumps(paired_pose(a.results,a.shadow,a.pose_plot,model_path=a.model,proof=a.shadow_proof,csv_path=a.csv,start=a.start,end=a.end)))
    if a.geometry:
        if a.model is None:p.error('--geometry requires actual --model')
        print(json.dumps(geometry_view(a.results,a.geometry,model_path=a.model)))
    if not a.out and not a.plot and not a.pose_plot and not a.geometry:p.error('choose --out, --plot, --pose-plot and/or --geometry')


if __name__=='__main__':main()
