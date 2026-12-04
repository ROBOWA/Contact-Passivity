"""Independent actual KUKA nominal-only experiment for revised RSS I-A DS.

python -m kuka_table_sim.revised_ds_experiment --config ... --out ...
Only new artifacts are written. No historical runner, QP, Brake or tank import.
"""
from __future__ import annotations
import argparse,copy,csv,hashlib,json,os,platform,subprocess,time,traceback
from pathlib import Path
import mujoco
import numpy as np
from .scene import ArmIndex,home_qpos
from .ik import solve_site_ik,orientation_error
from .holding import full_mass_matrix
from .ft_sensor import FTSensor
from .revised_normal_ds import RevisedDS,S

ROOT=Path(__file__).resolve().parents[1]

def sha(p):return hashlib.sha256(Path(p).read_bytes()).hexdigest()
def safe(x):
    if isinstance(x,dict):return {k:safe(v) for k,v in x.items()}
    if isinstance(x,(list,tuple)):return [safe(v) for v in x]
    if isinstance(x,np.ndarray):return safe(x.tolist())
    if isinstance(x,(np.integer,np.bool_)):return x.item()
    if isinstance(x,(float,np.floating)):return float(x) if np.isfinite(x) else {'nonfinite':str(x)}
    return x
def write(p,obj):
    p=Path(p);tmp=p.with_suffix(p.suffix+'.tmp')
    tmp.write_text(json.dumps(safe(obj),indent=2,allow_nan=False)+'\n');tmp.replace(p)

def scenarios(c):
    out=[]
    for name,factor in [('matched',1.),('stiffness_minus30',.7),('stiffness_plus30',1.3)]:
        for frozen in ([False] if factor==1 else [False,True]):
            out.append(dict(id=name+('_beta_frozen' if frozen else '_beta_on'),k_N_m=c['km_N_m']*factor,c_Ns_m=c['cm_Ns_m'],freeze_beta=frozen,events=[]))
    out.append(dict(id='damping_plus100_beta_on',k_N_m=c['km_N_m'],c_Ns_m=2*c['cm_Ns_m'],freeze_beta=False,events=[]))
    for tag,factor in [('matched',1.),('stiffness_minus30',.7)]:
        for kind in ['contact_push','lift_release']:
            events=([dict(onset=8.,rise=.3,hold=1.,release=.3,force=[0.,0.,.8]),
                     dict(onset=11.,rise=.3,hold=1.,release=.3,force=[1.5/2**.5,-1.5/2**.5,0.])]
                    if kind=='contact_push' else [dict(onset=10.,rise=.5,hold=.25,release=.5,force=[0.,0.,14.])])
            out.append(dict(id=kind+'_'+tag,k_N_m=c['km_N_m']*factor,c_Ns_m=c['cm_Ns_m'],freeze_beta=False,events=events))
    return out

def force_schedule(t,events):
    f=np.zeros(3);phase=0
    for i,e in enumerate(events,1):
        x=t-e['onset'];a=e['rise'];b=a+e['hold'];end=b+e['release']
        if not 0.<x<end:continue
        scale=S(x/a) if x<a else 1. if x<b else 1.-S((x-b)/e['release'])
        f+=np.asarray(e['force'])*scale;phase=i
    return f,phase

class Plant:
    def __init__(self,m,c,k,damp):
        self.m=m;self.c=c;self.k=k;self.damp=damp
        self.tcp=m.site('tcp').id;self.tip=m.geom('tool_tip').id;self.body=int(m.geom_bodyid[self.tip])
        self.radius=float(m.geom_size[self.tip,0]);table=m.geom('tabletop').id
        self.height=float(m.geom_pos[table,2]+m.body_pos[m.geom_bodyid[table],2]+m.geom_size[table,2])
        self.hbody=m.body(c['human_body']).id;self.local=np.array(c['human_local_m'])
    def geometry(self,d):
        m=self.m;J=np.zeros((3,m.nv));W=np.zeros((3,m.nv));mujoco.mj_jacSite(m,d,J,W,self.tcp)
        x=d.site_xpos[self.tcp].copy();r=np.array([0.,0.,-self.radius]);point=x+r
        Jc=J+np.cross(W.T,r).T;slip=Jc@d.qvel;delta=self.height-point[2];dd=-slip[2]
        human=d.xpos[self.hbody]+d.xmat[self.hbody].reshape(3,3)@self.local
        H=np.zeros((3,m.nv));mujoco.mj_jac(m,d,H,None,human,self.hbody)
        return dict(x=x,v=J@d.qvel,delta=float(delta),delta_dot=float(dd),slip=slip,
            point=point,J=J,W=W,Jc=Jc,human_point=human,human_velocity=H@d.qvel,
            rotation=d.site_xmat[self.tcp].reshape(3,3).copy())
    def sample(self,g):
        N=max(0.,self.k*g['delta']+self.damp*g['delta_dot']) if g['delta']>0 else 0.
        vt=g['slip'].copy();vt[2]=0;speed=float(np.linalg.norm(vt))
        F=np.array([0.,0.,N])
        if speed>0:F-=self.c['mu_plant']*N*np.tanh(speed/self.c['slip_regularization_m_s'])*vt/speed
        return N,F
    def apply(self,d,g,F,human):
        d.qfrc_applied[:]=0.;d.xfrc_applied[:]=0.
        # Body external wrenches are essential for wrist inverse-dynamics sensing.
        # Generalized qfrc_applied alone has no supported-subtree attribution.
        for body,point,force in [(self.body,g['point'],F),(self.hbody,g['human_point'],human)]:
            d.xfrc_applied[body,:3]+=force
            d.xfrc_applied[body,3:]+=np.cross(point-d.xipos[body],force)

def physical(m,d,g,N,c,arm,*,normal_force_record_only=False):
    facts=dict(joint_position_margin=float(np.min(np.r_[d.qpos-m.jnt_range[arm.joint_ids,0],m.jnt_range[arm.joint_ids,1]-d.qpos])),
        joint_speed_margin=c['joint_speed_limit_rad_s']-float(np.max(abs(d.qvel))),force_margin=c['Fn_hard_N']-N,
        workspace_margin=float(np.min(np.r_[g['x']-c['workspace_min_m'],np.array(c['workspace_max_m'])-g['x']])),
        collisions=int(d.ncon))
    if not np.isfinite(np.r_[d.qpos,d.qvel,g['x'],g['J'].ravel(),g['Jc'].ravel(),g['slip'],g['rotation'].ravel(),N]).all():raise RuntimeError('nonfinite physical state/geometry')
    checked=(v for k,v in facts.items() if k!='collisions' and not (normal_force_record_only and k=='force_margin'))
    if min(checked)< -1e-10 or facts['collisions']:
        raise RuntimeError('actual physical violation: '+str(facts))
    return facts

def initial(c):
    m=mujoco.MjModel.from_xml_path(str(ROOT/'assets/revised_ds_scene.xml'))
    m.opt.timestep=c['native_dt_s'];tip=m.geom('tool_tip').id
    m.geom_contype[tip]=0;m.geom_conaffinity[tip]=0
    a=ArmIndex.from_model(m);d=mujoco.MjData(m);home=home_qpos(m,a);quat=np.array([0.,0.,1.,0.])
    target=np.r_[np.array(c['centre_xy_m'])+[c['radius_m'],0.],.15+float(m.geom_size[tip,0])+c['initial_gap_m']]
    ik=solve_site_ik(m,'tcp',target,quat,arm=a,q_seed=home,q_pref=home,rng_seed=27112026,n_restarts=8)
    if not ik.converged:raise RuntimeError(ik.summary())
    d.qpos[:]=ik.q;d.qvel[:]=0.;mujoco.mj_forward(m,d)
    return m,d,a,home,quat,dict(q=ik.q,qvel=d.qvel.copy(),ik=vars(ik),target=target,home=home,quat=quat)

def exact_posture(M,Mi,J,q,v,home):
    """Torque-null posture: J M^-1 tau_post=0; no task-force correction term."""
    base=M@(-(2*np.pi)**2*(q-home)-4*np.pi*v)
    return base-J.T@np.linalg.solve(J@Mi@J.T,J@Mi@base)

def torque(m,d,g,f,home,quat,ri,c,contact,previous_intervention):
    M=full_mass_matrix(m,d);J=np.vstack([g['J'],g['W']]);Mi=np.linalg.solve(M,np.eye(m.nv))
    lam=np.linalg.solve(J@Mi@J.T+.001*np.eye(6),np.eye(6));e=orientation_error(quat,g['rotation'])
    if contact and not previous_intervention:
        ri=ri+e*c['control_dt_s'];norm=np.linalg.norm(ri)
        if norm>20/300:ri*=20/300/norm
    w=2*np.pi*c['rotation_frequency_hz'];ao=w*w*e-2*w*(g['W']@d.qvel)+(300*ri if contact else 0.)
    moment=(lam@np.r_[np.zeros(3),ao])[3:]
    ori=g['W'].T@moment
    null=exact_posture(M,Mi,J,d.qpos,d.qvel,home)
    task=g['J'].T@f['Fparallel']-g['Jc'].T@np.array([0.,0.,f['Fn_inward']])
    bias=d.qfrc_bias.copy();raw=bias+task+ori+null
    return raw,ri,dict(tau_task=task,tau_ori=ori,tau_post=null,tau_bias=bias,orientation_error=e)

class Logs:
    def __init__(self,out):
        self.out=out;self.rows=[];self.parts=[];self.count=0;self.csv=(out/'command.csv').open('x',newline='');self.writer=None
    def append(self,row):
        self.rows.append(row);self.count+=1
        if row['tick']%4==0:
            flat={}
            for k,v in row.items():
                if np.isscalar(v):flat[k]=v
                else:
                    for j,x in enumerate(np.asarray(v).ravel()):flat[f'{k}_{j}']=x
            if self.writer is None:self.writer=csv.DictWriter(self.csv,fieldnames=list(flat));self.writer.writeheader()
            self.writer.writerow(flat)
        if len(self.rows)>=4000:self.flush()
    def flush(self):
        if not self.rows:return
        p=self.out/'native'/f'chunk_{len(self.parts):06d}.npz'
        arrays={k:np.asarray([r[k] for r in self.rows]) for k in self.rows[0]}
        np.savez_compressed(p,**arrays);self.parts.append(dict(path=str(p.relative_to(self.out)),rows=len(self.rows),bytes=p.stat().st_size,sha256=sha(p)))
        self.rows=[];self.csv.flush()
        write(self.out/'native/manifest.json',dict(rows=self.count,chunks=self.parts))
    def close(self):self.flush();self.csv.close()

def run_one(c,s,out):
    out.mkdir();(out/'native').mkdir();write(out/'SCENARIO.json',s)
    ctl=RevisedDS(c,freeze_beta=s['freeze_beta']);start=time.perf_counter();failure=None;secondaries=[];log=Logs(out)
    context=dict(stage='construct',tick=None);m=d=plant=None;metrics_data={};Nsteps=round(c['duration_s']/c['native_dt_s']);h=c['native_dt_s']
    try:
        m,d,arm,home,quat,init=initial(c);plant=Plant(m,c,s['k_N_m'],s['c_Ns_m']);sensor=FTSensor(m)
        measured=np.zeros(3);previous=d.qfrc_bias.copy();ri=np.zeros(3);intervened=False
        rng=np.random.Generator(np.random.PCG64(c['noise_seed']));noise=rng.normal(size=(Nsteps,3))*c['noise_sigma_N']
        write(out/'INITIAL.json',dict(**init,core=ctl.state,initial_gap=plant.geometry(d)['delta']*-1,noise_sha256=hashlib.sha256(noise.astype('<f8').tobytes()).hexdigest(),sensor=sensor.audit(d)))
        for k in range(Nsteps):
            context=dict(stage='native_start',tick=k,time=k*h,q=d.qpos.copy(),v=d.qvel.copy(),previous=previous.copy(),core_pre=copy.deepcopy(ctl.state))
            mujoco.mj_step1(m,d);g=plant.geometry(d);N,F=plant.sample(g);checks=physical(m,d,g,N,c,arm)
            g.update(tick=k,measured_force=measured.copy(),valid=True)
            f=ctl.query(g);context.update(stage='nominal',geometry={j:g[j] for j in ['x','delta','delta_dot','point','slip']},field=f)
            raw,ri,parts=torque(m,d,g,f,home,quat,ri,c,ctl.state['contact'],intervened)
            limited=np.clip(raw,-arm.torque_limit,arm.torque_limit)
            command=np.clip(limited,previous-np.array(c['slew_Nm_s'])*h,previous+np.array(c['slew_Nm_s'])*h)
            amplitude=bool(np.any(abs(raw)>=arm.torque_limit));slew=bool(np.any(abs(command-limited)>1e-10));intervened=amplitude or slew
            human,phase=force_schedule(k*h,s['events']);plant.apply(d,g,F,human);d.ctrl[:]=command
            context.update(stage='integrate',raw=raw,command=command,human=human,Fn_true=N)
            mujoco.mj_step2(m,d)
            # Capture cacc/FT before ANY endpoint forward/kinematics; measured START, available END.
            packet=sensor.sample(d,k*h);corrected=packet.corrected.copy();measured=corrected+noise[k]
            # Evaluation-only wiring guard, never passed into DS/estimator.
            if np.max(abs(corrected-F))>1e-6:raise RuntimeError('wrist FT physical force provenance mismatch')
            actual=d.qfrc_actuator.copy();context.update(stage='endpoint',q_end=d.qpos.copy(),v_end=d.qvel.copy(),ft=corrected,actual=actual)
            mujoco.mj_kinematics(m,d);mujoco.mj_comPos(m,d);mujoco.mj_collision(m,d)
            end=plant.geometry(d);Nend,_=plant.sample(end);endchecks=physical(m,d,end,Nend,c,arm)
            if np.max(abs(actual-command))>1e-10:raise RuntimeError('actual actuator delivery mismatch')
            if np.max(abs(actual-previous)-np.array(c['slew_Nm_s'])*h)>1e-8:raise RuntimeError('actual slew violation')
            obs={**g,'measured_force':measured};update=ctl.commit(obs,f,intervened=intervened)
            state=ctl.state;mode=0 if not f['contact'] and state['switches']==0 else 1 if not f['contact'] else 2 if f['Fref']<10.-1e-10 else 3
            row=dict(tick=k,time=k*h,available_time=(k+1)*h,raw_end_time=float(d.time),q=context['q'],v=context['v'],q_end=d.qpos.copy(),v_end=d.qvel.copy(),
                tcp=g['x'],task_velocity=g['v'],point=g['point'],slip=g['slip'],Fn_true=N,Fn_true_end=Nend,Fn_measured=float(measured[2]),corrected_ft=corrected,
                measured_force=measured.copy(),noise=noise[k],plant_force=F,raw_ft=packet.raw_site,
                gap=-g['delta'],gap_end=-end['delta'],delta_dot=g['delta_dot'],Fref=f['Fref'],Fn_hat=f['Fn_hat'],L=f['L'],
                beta=f['beta'],beta_post=state['beta'],mu=f['mu'],mu_post=state['mu'],u_beta=update['u_beta'],u_mu=update['u_mu'],
                delta_c=f['delta_c'],delta_star=f['delta_star'],v_delta=f['v_delta'],a_n=f['a_n'],rho=f['rho'],a_T=f['a_T'],chi=f['chi'],
                model_ff=f['model_ff'],preload_ff=f['preload_ff'],Fn_inward=f['Fn_inward'],Fff=f['Fff'],Fparallel=f['Fparallel'],gates=f['gates'],
                v_wipe=f['v_wipe'],radial_error=f['radial_error'],tangent_speed=f['tangent_speed'],task_error=f['task_error'],
                mode=mode,confirmed=f['contact'],confirmed_post=state['contact'],transition=update['transition'],
                human_force=human,human_point=g['human_point'],human_velocity=g['human_velocity'],human_phase=phase,
                raw_tau=raw,limited_tau=limited,command_tau=command,actual_tau=actual,previous_tau=previous,
                tau_task=parts['tau_task'],tau_ori=parts['tau_ori'],tau_post=parts['tau_post'],tau_bias=parts['tau_bias'],orientation_error=parts['orientation_error'],
                amplitude=amplitude,slew=slew,intervened=intervened,prediction_limited=f['model_prediction_limited'],target_limited=f['target_depth_limited'],normal_speed_limited=f['normal_speed_limited'],
                force_margin=min(checks['force_margin'],endchecks['force_margin']),joint_margin=min(checks['joint_position_margin'],endchecks['joint_position_margin']),
                speed_margin=min(checks['joint_speed_margin'],endchecks['joint_speed_margin']),workspace_margin=min(checks['workspace_margin'],endchecks['workspace_margin']),
                ft_residual=float(np.max(abs(corrected-F))))
            log.append(row);previous=actual.copy()
            if (k+1)%4000==0:write(out/'PROGRESS.json',dict(native_completed=k+1,time=(k+1)*h,mode=mode,Fn=Nend,beta=state['beta'],mu=state['mu']))
        write(out/'FINAL.json',dict(q=d.qpos,v=d.qvel,time=d.time,core=ctl.state,rot_int=ri,previous=previous))
    except Exception as e:
        failure=dict(reason=str(e),exception=type(e).__name__,traceback=traceback.format_exc(),context=context,accepted_logged_native=log.count)
        write(out/'FIRST_FAILURE.json',failure)
    finally:
        try:log.close()
        except Exception as e:secondaries.append(repr(e))
    result=dict(id=s['id'],status='COMPLETE' if failure is None and log.count==Nsteps and not secondaries else 'FAILED',native_intervals=log.count,requested_native=Nsteps,actual_control_calls=log.count,
        first_failure=failure,secondary_errors=secondaries,wall_s=time.perf_counter()-start,QP_calls=0,Brake_calls=0,tank_events=0)
    write(out/'summary.json',result);return result

def load(out):
    man=json.loads((out/'native/manifest.json').read_text());blocks=[]
    for r in man['chunks']:
        p=out/r['path']
        if sha(p)!=r['sha256']:raise ValueError('raw hash mismatch')
        with np.load(p,allow_pickle=False) as z:blocks.append({k:z[k] for k in z.files})
    return {k:np.concatenate([r[k] for r in blocks]) for k in blocks[0]} if blocks else {}

def summary(c,s,out):
    z=load(out);h=c['native_dt_s']
    if not z:return dict(status='NO_DATA')
    t=z['time'];full=z['Fref']>=10.-1e-10;steady=(t>=c['steady_window_s'][0])&(t<c['steady_window_s'][1])&full
    def stats(a,mask):
        q=np.asarray(a)[mask]
        return None if not len(q) else dict(count=len(q),duration_s=len(q)*h,mean=float(np.mean(q)),RMSE=float(np.sqrt(np.mean(q*q))),min=float(np.min(q)),max=float(np.max(q)))
    def window_start(mask,start):
        run=0
        for i in np.flatnonzero(t>=start):
            run=run+1 if mask[i] else 0
            if run>=round(.5/h):return dict(first_start_s=float(t[i-round(.5/h)+1]),confirmation_end_s=float((int(z['tick'][i])+1)*h))
        return None
    confirmations=np.flatnonzero(z['transition']&z['confirmed_post']);exits=np.flatnonzero(z['transition']&~z['confirmed_post'])
    physical=(z['gap']>c['separation_tolerance_m'])&(z['Fn_true']==0.)
    runs=[];start=None
    for i,v in enumerate(np.r_[physical,False]):
        if v and start is None:start=i
        if not v and start is not None:
            if start>0 and np.any(z['Fn_true'][:start]>0):runs.append(dict(start_s=float(t[start]),end_s=float(i*h),duration_s=(i-start)*h,max_gap_m=float(np.max(z['gap'][start:i]))))
            start=None
    releases=[]
    for e in s['events']:
        end=e['onset']+e['rise']+e['hold']+e['release']
        recovered=window_start((abs(z['Fn_true']-10.)<=.5),end)
        joint=window_start((abs(z['Fn_true']-10.)<=.5)&(abs(z['radial_error'])<=.001),end)
        releases.append(dict(release_end_s=end,force_settling=recovered,force_radial_settling=joint,
            recovery_time_s=None if recovered is None else recovered['confirmation_end_s']-end))
    air=z['gap']>=0.;valid=z['u_mu'];event=(t>=c['perturbation_windows_s'][0])&(t<c['perturbation_windows_s'][1])
    jump=np.diff(z['Fn_inward']);ij=int(np.argmax(abs(jump))) if len(jump) else 0
    result=dict(steady_complete=bool(np.sum(steady)==round((c['steady_window_s'][1]-c['steady_window_s'][0])/h)),
        steady_force_N=stats(z['Fn_true'],steady),steady_force_error_N=stats(z['Fn_true']-10.,steady),
        steady_model_error_N=stats(z['Fn_hat']-z['Fn_true'],steady),all_post_full_force_error_N=stats(z['Fn_true']-10.,full),
        perturbation_force_error_N=stats(z['Fn_true']-10.,event),force_true_min_max_N=[float(z['Fn_true'].min()),float(z['Fn_true'].max())],
        force_measured_min_max_N=[float(z['Fn_measured'].min()),float(z['Fn_measured'].max())],max_gap_m=float(z['gap'].max()),
        beta_final_N=float(z['beta_post'][-1]),mu_final=float(z['mu_post'][-1]),valid_beta_native=int(z['u_beta'].sum()),valid_mu_native=int(valid.sum()),
        mu_material_error=stats(z['mu_post']-c['mu_plant'],valid),steady_tangent_speed_m_s=stats(z['tangent_speed'],steady),
        steady_radial_error_m=stats(z['radial_error'],steady),steady_task_error_m_s=stats(z['task_error'],steady),
        actual_net_turns=float(np.unwrap(np.arctan2(z['tcp'][:,1]-c['centre_xy_m'][1],z['tcp'][:,0]-c['centre_xy_m'][0]))[-1]/(2*np.pi)),
        confirmations_availability_s=((z['tick'][confirmations]+1)*h).tolist(),exits_availability_s=((z['tick'][exits]+1)*h).tolist(),switch_count=int(z['transition'].sum()),
        physical_loss_intervals=runs,releases=releases,post_full_force_settling=window_start(abs(z['Fn_true']-10.)<=.5,float(t[np.flatnonzero(full)[0]])) if full.any() else None,
        first_full_applied_s=float(t[np.flatnonzero(full)[0]]) if full.any() else None,
        maximum_air_model_ff_N=float(abs(z['model_ff'][air]).max()) if air.any() else 0.,
        maximum_ft_vs_truth_N=float(z['ft_residual'].max()),FT_RMS_vs_truth_N=float(np.sqrt(np.mean(z['ft_residual']**2))),
        amplitude_intervals=int(z['amplitude'].sum()),slew_intervals=int(z['slew'].sum()),intervention_intervals=int(z['intervened'].sum()),
        target_limit_intervals=int(z['target_limited'].sum()),model_prediction_limit_intervals=int(z['prediction_limited'].sum()),normal_speed_limit_intervals=int(z['normal_speed_limited'].sum()),
        maximum_tau_Nm=float(abs(z['actual_tau']).max()),maximum_joint_speed_rad_s=float(max(abs(z['v']).max(),abs(z['v_end']).max())),
        min_force_margin_N=float(z['force_margin'].min()),min_joint_margin_rad=float(z['joint_margin'].min()),min_workspace_margin_m=float(z['workspace_margin'].min()),
        largest_native_normal_command_jump_N=float(jump[ij]) if len(jump) else None,largest_jump_time_s=float(t[ij+1]) if len(jump) else None,
        human_peak_N=float(np.linalg.norm(z['human_force'],axis=1).max()),human_work_on_robot_J=float(np.sum(np.einsum('ij,ij->i',z['human_force'],z['human_velocity']))*h))
    write(out/'METRICS.json',result);return result

def plot(c,scenario_dirs,out):
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    fig,axes=plt.subplots(len(scenario_dirs),3,figsize=(16,2.5*len(scenario_dirs)),squeeze=False)
    for axrow,path in zip(axes,scenario_dirs):
        z=load(path)
        if not z:continue
        sl=slice(None,None,16);t=z['time'][sl]
        axrow[0].plot(t,z['Fn_true'][sl],label='true Fn');axrow[0].plot(t,z['Fref'][sl],'--',label='Fref');axrow[0].plot(t,z['Fn_hat'][sl],alpha=.65,label='model Fn')
        axrow[0].set_ylabel(path.name+'\nForce [N]');axrow[0].legend(fontsize=7)
        axrow[1].plot(t,1000*z['gap'][sl],label='signed gap');axrow[1].plot(t,-1000*z['delta_c'][sl],label='-delta_c');axrow[1].set_ylabel('[mm]');axrow[1].legend(fontsize=7)
        axrow[2].plot(t,np.linalg.norm(z['human_force'][sl],axis=1),label='human |F| [N]');axrow[2].plot(t,z['mode'][sl],label='mode 0/1/2/3');axrow[2].plot(t,z['beta'][sl],label='beta [N]');axrow[2].legend(fontsize=7)
        for ax in axrow:ax.grid(alpha=.25);ax.set_xlabel('Simulation time [s]')
    fig.tight_layout();fig.savefig(out/'force_gap_modes.png',dpi=130);plt.close(fig)

def main():
    ap=argparse.ArgumentParser();ap.add_argument('--config',type=Path,required=True);ap.add_argument('--out',type=Path,required=True);ap.add_argument('--scenarios',nargs='*');a=ap.parse_args()
    c=json.loads(a.config.read_text())
    if c['control_dt_s']!=c['native_dt_s'] or any(c[x] for x in ['QP_enabled','Brake_enabled','tank_enabled']):raise ValueError('This entry is native-rate DS ONLY')
    a.out.mkdir(parents=True,exist_ok=False);write(a.out/'CONFIG.json',c)
    plan=scenarios(c);chosen=plan if not a.scenarios else [s for s in plan if s['id'] in a.scenarios]
    if not chosen:raise ValueError('No selected scenarios')
    sourcepaths=[ROOT/'kuka_table_sim'/n for n in ['revised_normal_ds.py','revised_ds_experiment.py','ft_sensor.py','ik.py','scene.py','holding.py']]+[ROOT/'assets'/n for n in ['revised_ds_scene.xml','iiwa14_torque.xml','polishing_tool.xml']]
    write(a.out/'SOURCE.json',dict(commit=subprocess.check_output(['git','rev-parse','HEAD'],cwd=ROOT,text=True).strip(),source_files={str(p.relative_to(ROOT)):sha(p) for p in sourcepaths},config_sha256=sha(a.config),argv=os.sys.argv,versions=dict(python=platform.python_version(),numpy=np.__version__,mujoco=mujoco.__version__),pid=os.getpid()))
    write(a.out/'PLAN.json',dict(scenarios=chosen,steady_window=c['steady_window_s'],native_clock='START k*h; FT measured START, available (k+1)*h',sensor='Existing FTSensor.corrected, exact supported-subtree ideal acceleration; Gaussian0.01N/axis seeded at native index; upstream link6 human outside sensor subtree',claims='Finite nominal-only simulation; no certified lower bound, tank credit, QP or passivity proof'))
    results=[];dirs=[]
    for s in chosen:
        print('START',s['id'],flush=True);path=a.out/s['id'];r=run_one(c,s,path);r['metrics']=summary(c,s,path);results.append(r);dirs.append(path)
        write(a.out/'RESULTS.json',results);print('CLOSED',s['id'],r['status'],'native',r['native_intervals'],'wall',round(r['wall_s'],2),flush=True)
        # Separate declared scenarios may proceed after a failure; NEVER retry a failed case.
    plot(c,dirs,a.out)
    write(a.out/'MANIFEST.json',dict(files=[dict(path=str(p.relative_to(a.out)),bytes=p.stat().st_size,sha256=sha(p)) for p in sorted(a.out.rglob('*')) if p.is_file() and p.name!='MANIFEST.json']))
    print('FINISHED',a.out,flush=True)
if __name__=='__main__':main()
