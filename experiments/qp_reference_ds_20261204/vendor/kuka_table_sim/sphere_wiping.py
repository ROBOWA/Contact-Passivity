"""Two isolated sphere wiping experiments; no edits to prior controllers/results.

World outward normal; contact circle belongs to tool material-point coordinates.
Explicit tool-only spherical KV plant, causal wrist FT, common AppA reference.
"""
from __future__ import annotations
import argparse,collections,copy,hashlib,json,math,os,platform,subprocess,time,traceback
from pathlib import Path
import mujoco
import numpy as np
from . import revised_ds_experiment as rt
from .revised_normal_ds import RevisedDS,S
from .amanhoud_rss2019 import eq34,tank_step,CompactLog
from .ik import solve_site_ik,quat_from_rotmat,orientation_error
from .scene import ArmIndex,home_qpos
from .ft_sensor import FTSensor

ROOT=Path(__file__).resolve().parents[1]


def sphere_center(c):
    return np.r_[c['centre_xy_m'],c['circle_contact_height_m']-math.sqrt(c['sphere_radius_m']**2-c['radius_m']**2)]


def surface_state(x,v,J,W,qvel,rotation,ball,c):
    d=x-sphere_center(c);rho=float(np.linalg.norm(d));n=d/rho
    if n[2]<=0.:raise ValueError('outside upper-sphere domain')
    P=np.eye(3)-np.outer(n,n);gap=rho-c['sphere_radius_m']-ball
    point=x-ball*n;projection=sphere_center(c)+c['sphere_radius_m']*n
    off=-ball*n;Jc=J+np.cross(W.T,off).T;slip=Jc@qvel
    p=point[:2]-c['centre_xy_m'];r=float(np.linalg.norm(p))
    if r<c['radial_domain_min_m']:raise ValueError('undefined contact-point azimuth')
    er=np.r_[p/r,0.];meridian=P@er;meridian/=np.linalg.norm(meridian)
    azimuth=np.cross([0.,0.,1.],er)
    B=np.outer(n,n)+(1-ball/rho)*P
    return dict(x=x,v=v,J=J,W=W,Jc=Jc,rotation=rotation,normal=n,P=P,
                point=point,projection=projection,gap=gap,delta=-gap,
                delta_dot=-float(n@slip),slip=slip,contact_velocity=B@v,
                meridian=meridian,azimuth=azimuth,r_contact=r,
                lift_scale=rho/(rho-ball),rho_center=rho)


def qmul(a,b):
    return np.r_[a[0]*b[0]-a[1:]@b[1:],a[0]*b[1:]+b[0]*a[1:]+np.cross(a[1:],b[1:])]


def loaded_increments(point,end,gap,gap_end,force,force_end,centre_xy):
    """Closed analysis only: actual START->END phase, no air/gap bridging."""
    a=point[:,:2]-centre_xy;b=end[:,:2]-centre_xy
    da=np.arctan2(a[:,0]*b[:,1]-a[:,1]*b[:,0],np.sum(a*b,axis=1))
    loaded=(gap<0)&(gap_end<0)&(force>0)&(force_end>0)
    return np.where(loaded,da,0.),loaded


def orientation_reference(rotation,n,gap,c):
    """Shortest/minimal rotation, no yaw anchor; exact geodesic SLERP14-15."""
    measured=quat_from_rotmat(rotation);axis_now=rotation[:,2];target=-n
    cross=np.cross(axis_now,target);s=float(np.linalg.norm(cross));dot=float(np.clip(axis_now@target,-1.,1.))
    angle=math.atan2(s,dot)
    if s>1e-14:axis=cross/s
    elif dot>=0:axis=np.array([1.,0.,0.])
    else:
        helper=np.eye(3)[np.argmin(abs(axis_now))];axis=np.cross(axis_now,helper);axis/=np.linalg.norm(axis)
    w=1-math.tanh(c['orientation_distance_gain_per_m']*max(gap,0.))
    def turn(a):return np.r_[math.cos(a/2),math.sin(a/2)*axis]
    qn=qmul(turn(angle),measured);qd=qmul(turn(w*angle),measured)
    qd/=np.linalg.norm(qd);qn/=np.linalg.norm(qn)
    return dict(qd=qd,qn=qn,q_measured=measured,weight=w,
                axis_error_deg=math.degrees(angle),normal_tilt_deg=math.degrees(math.acos(float(np.clip(n[2],-1,1)))))


class SpherePlant:
    def __init__(self,m,c):
        self.m=m;self.c=c;self.tcp=m.site('tcp').id;self.tip=m.geom('tool_tip').id
        self.body=int(m.geom_bodyid[self.tip]);self.ball=float(m.geom_size[self.tip,0])
        if self.ball!=c['tool_radius_expected_m']:raise ValueError('tool radius drift')
    def geometry(self,d):
        J=np.zeros((3,self.m.nv));W=np.zeros_like(J)
        mujoco.mj_jacSite(self.m,d,J,W,self.tcp)
        return surface_state(d.site_xpos[self.tcp].copy(),J@d.qvel,J,W,d.qvel,
                             d.site_xmat[self.tcp].reshape(3,3).copy(),self.ball,self.c)
    def sample(self,g):
        N=max(0.,self.c['km_N_m']*g['delta']+self.c['cm_Ns_m']*g['delta_dot']) if g['delta']>0 else 0.
        vt=g['P']@g['slip'];speed=float(np.linalg.norm(vt));F=N*g['normal']
        if speed>0:F=F-self.c['mu_plant']*N*np.tanh(speed/self.c['slip_regularization_m_s'])*vt/speed
        return N,F
    def apply(self,d,g,F):
        d.qfrc_applied[:]=0.;d.xfrc_applied[:]=0.
        d.xfrc_applied[self.body,:3]=F
        d.xfrc_applied[self.body,3:]=np.cross(g['point']-d.xipos[self.body],F)


class SphereAmanhoud:
    def __init__(self,c):self.c=c;self.window=collections.deque(maxlen=10);self.energy=60.
    def decision(self,k,g,last_measured_normal):
        if k:self.window.append(float(last_measured_normal))
        mu=float(np.mean(self.window)) if len(self.window)==10 else 0.
        gamma=max(g['gap'],0.);fd,paper_mode=eq34(gamma,mu,self.c)
        direction=-(g['r_contact']-self.c['radius_m'])*g['meridian']+g['r_contact']*math.pi*g['azimuth']
        direction/=np.linalg.norm(direction)
        theta=math.pi/2 if paper_mode==2 else (1-math.tanh(10*gamma))*math.pi/2
        fp=self.c['speed_m_s']*(math.sin(theta)*direction-math.cos(theta)*g['normal'])
        f=g['normal']*float(g['normal']@fp)+g['lift_scale']*(g['P']@fp)
        fn=-fd/self.c['d_normal_Ns_m']*g['normal']
        account,vd=tank_step(self.energy,g['v'],f,fn,self.c);self.energy=account['tank_post_J']
        return dict(decision_tick=k,sensor_tick=k-1 if k else -1,muF_N=mu,window_n=len(self.window),
                    Fref=fd,paper_mode=paper_mode,mode=0 if paper_mode==0 else 1 if paper_mode==1 else 3,
                    Gamma=gamma,normal=g['normal'].copy(),f_contact=fp,f_tcp=f,vd=vd,
                    theta=theta,**account)


# The query override below is the frozen RevisedDS.query with ONLY local-normal,
# material-point radial coordinates, surface tangent basis and kinematic lift.
# Normal prediction/residual/preload/ramp/gates and commit remain inherited.
class SphereRevisedDS(RevisedDS):
    def query(self,g):
        self.n=np.asarray(g['normal']).copy()
        c,st,n=self.cfg,self.state,self.n
        x=np.asarray(g['x']);v=np.asarray(g['v']);delta=float(g['delta']);dd=float(g['delta_dot'])
        radial=np.asarray(g['point'])[:2]-np.array(c['centre_xy_m']);r=float(np.linalg.norm(radial))
        if not np.isfinite(r) or r<c['radial_domain_min_m']:raise ValueError('undefined radial direction')
        er=g['meridian'];et=g['azimuth']
        wipe=g['lift_scale']*(c['speed_m_s']*et-c['radial_gain_s']*(r-c['radius_m'])*er)
        wn=float(np.linalg.norm(wipe));ell=wipe/wn if wn>0 else np.zeros(3)
        psi=math.sin(math.pi/2*(1-math.tanh(max(-delta,0.)/c['approach_La_m'])))
        vd_raw=c['penetration_gain_s']*(st['delta_c']-delta)
        vd=float(np.clip(vd_raw,-c['normal_speed_out_m_s'],c['normal_speed_in_m_s']))
        L=c['km_N_m']*max(delta,0.)+c['cm_Ns_m']*dd+st['beta']
        hat=float(np.clip(L,0.,c['model_Fmax_N']))
        an=st['rho']*S(max(delta,0.)/c['blend_depth_m'])
        # Strictly zero in air, independent of lingering detector/rho memory.
        model_ff=an*hat
        preload=(1-an)*psi*2.
        inward=c['d_normal_Ns_m']*(vd-dd)+preload+model_ff
        measured=np.asarray(g['measured_force']);fn=float(n@measured);vt=v-n*(n@v);speed=float(np.linalg.norm(vt))
        chi=S(float(ell@vt)/speed) if speed>0 and wn>0 else 0.
        gates=np.array([S(max(delta,0.)/c['blend_depth_m']),S((fn-5.)/3.),
            1-S((fn-13.)/2.),S(speed/.002),1-S((speed-.04)/.04),
            1-S((abs(r-c['radius_m'])-.005)/.020)])
        aT=st['rho']*float(np.prod(gates))
        resistance=max(-float(ell@(measured-n*fn)),0.)
        ff=.5*aT*chi*resistance*ell
        parallel=c['d_tangent_Ns_m']*(psi*wipe-vt)+ff
        Fref=self.reference()
        raw_star=(Fref-st['beta'])/c['km_N_m'] if st['contact'] else 2./c['km_N_m']
        star=float(np.clip(raw_star,0.,c['max_target_depth_m']))
        return dict(Fref=Fref,delta_star=star,target_depth_limited=star!=raw_star,
            delta_c=st['delta_c'],v_delta=vd,normal_speed_limited=vd!=vd_raw,
            L=L,Fn_hat=hat,model_prediction_limited=hat!=L,Fn_inward=inward,
            model_ff=model_ff,preload_ff=preload,a_n=an,a_T=aT,chi=chi,gates=gates,
            Fff=ff,Fparallel=parallel,v_wipe=wipe,v_geo=psi*wipe-vd*n,
            psi=psi,beta=st['beta'],mu=st['mu'],rho=st['rho'],contact=st['contact'],
            radial_error=r-c['radius_m'],tangent_speed=float(et@vt),
            task_error=float(np.linalg.norm(vt-wipe)),resistance=resistance)


def torque(m,d,g,parallel,inward,qd,c,home):
    """Shared finite2Hz PD; no old fixed-reference or orientation integrator."""
    M=rt.full_mass_matrix(m,d);Mi=np.linalg.solve(M,np.eye(m.nv));J=np.vstack([g['J'],g['W']])
    lam=np.linalg.solve(J@Mi@J.T+.001*np.eye(6),np.eye(6))
    e=orientation_error(qd,g['rotation']);w=2*math.pi*c['rotation_frequency_hz']
    ao=w*w*e-2*w*(g['W']@d.qvel)
    ori=g['W'].T@(lam@np.r_[np.zeros(3),ao])[3:]
    post=rt.exact_posture(M,Mi,J,d.qpos,d.qvel,home);bias=d.qfrc_bias.copy()
    task=g['J'].T@parallel-g['Jc'].T@g['normal']*inward
    raw=bias+task+ori+post
    return raw,dict(tau_task=task,tau_ori=ori,tau_post=post,tau_bias=bias,ori_command_error=e)


def fresh_robot(c,q=None):
    m=mujoco.MjModel.from_xml_path(str(ROOT/'assets/revised_ds_scene.xml'));m.opt.timestep=c['native_dt_s']
    tip=m.geom('tool_tip').id;m.geom_contype[tip]=0;m.geom_conaffinity[tip]=0
    arm=ArmIndex.from_model(m);home=home_qpos(m,arm);d=mujoco.MjData(m)
    if q is not None:d.qpos[:]=q
    d.qvel[:]=0.;mujoco.mj_forward(m,d)
    return m,d,arm,home


def make_common_initial(c):
    m,d,arm,home=fresh_robot(c);s=sphere_center(c)
    p=np.r_[np.asarray(c['centre_xy_m'])+[c['radius_m'],0.],c['circle_contact_height_m']]
    n=(p-s)/c['sphere_radius_m'];target=p+(c['tool_radius_expected_m']+c['initial_gap_m'])*n
    initial_quat=np.array([0.,0.,1.,0.])
    ik=solve_site_ik(m,'tcp',target,initial_quat,arm=arm,q_seed=home,q_pref=home,rng_seed=27112026,n_restarts=8)
    if not ik.converged:raise RuntimeError(ik.summary())
    d.qpos[:]=ik.q;d.qvel[:]=0.;mujoco.mj_forward(m,d);plant=SpherePlant(m,c);g=plant.geometry(d)
    return dict(q=ik.q,qvel=d.qvel.copy(),target_tool_center=target,target_contact_point=p,
                initial_rotation_quaternion=initial_quat,ik=vars(ik),actual_initial_point=g['point'],
                actual_initial_tcp=g['x'],actual_initial_gap=g['gap'],actual_initial_normal=g['normal'])


def endpoint(g,N,mode,c):
    o=orientation_reference(g['rotation'],g['normal'],g['gap'],c)
    return dict(point=g['point'],projection=g['projection'],normal=g['normal'],tcp=g['x'],gap=g['gap'],
                Fn_true=N,contact=bool(g['gap']<0 and N>0),mode=mode,
                speed_m_s=float(g['contact_velocity']@g['azimuth']),material_slip_m_s=float(g['slip']@g['azimuth']),
                ori_err_deg=o['axis_error_deg'],normal_tilt_deg=o['normal_tilt_deg'])


def run_case(base,name,out,common,*,normal_force_record_only=False):
    if normal_force_record_only and name!='amanhoud_200_500':raise ValueError('force-record diagnostic is Amanhoud-only')
    out.mkdir();log=CompactLog(out);start=time.monotonic();h=base['native_dt_s'];Nsteps=round(base['duration_s']/h)
    c=copy.deepcopy(base);is_author=name=='amanhoud_200_500'
    if is_author:
        c.update(control_dt_s=.005,d_normal_Ns_m=150.,d_tangent_Ns_m=150.,force_distance_m=.05,
                 force_threshold_N=3.,precontact_force_N=3.,desired_force_N=10.,tank_cap_J=60.,tank_transition_J=6.,
                 tank_enabled=True,outer_rate_hz=200,inner_rate_hz=500)
    else:c.update(tank_enabled=False,outer_rate_hz=4000,inner_rate_hz=4000)
    rt.write(out/'CONFIG.json',c)
    context=dict(stage='construct',tick=None);failure=None;secondary=[];integrated=0;outer_updates=0;inner_updates=0
    try:
        m,d,arm,home=fresh_robot(c,np.asarray(common['q']));plant=SpherePlant(m,c);sensor=FTSensor(m)
        ctl=SphereAmanhoud(c) if is_author else SphereRevisedDS(c)
        noise=np.random.Generator(np.random.PCG64(c['noise_seed'])).normal(size=(Nsteps,3))*c['noise_sigma_N']
        g0=plant.geometry(d)
        initial=dict(q=d.qpos.copy(),v=d.qvel.copy(),geometry=endpoint(g0,plant.sample(g0)[0],1,c),
                     noise_SHA=hashlib.sha256(noise.astype('<f8').tobytes()).hexdigest(),sensor=sensor.audit(d))
        rt.write(out/'INITIAL.json',initial)
        if rt.safe(initial['q'])!=common['q'] or np.any(initial['v']):raise ValueError('common cold state drift')
        previous=d.qfrc_bias.copy();measured=np.zeros(3);last_fn_meas=0.;warning0=np.array(d.warning.number).copy()
        for k in range(Nsteps):
            context=dict(stage='native_START',tick=k,time_s=k*h,integrated=integrated)
            if time.monotonic()-start>c['wall_limit_s']:raise TimeoutError('wall limit')
            mujoco.mj_step1(m,d);g=plant.geometry(d);Fn,F=plant.sample(g);check=rt.physical(m,d,g,Fn,c,arm,normal_force_record_only=normal_force_record_only)
            q=d.qpos.copy();v=d.qvel.copy();o=orientation_reference(g['rotation'],g['normal'],g['gap'],c)
            g.update(tick=k,measured_force=measured.copy(),valid=True)
            if not is_author or k%20==0:
                outer_updates+=1;held=ctl.decision(k,g,last_fn_meas) if is_author else ctl.query(g)
                orientation_held=o;outer_tick=k
            inner_due=not is_author or k%8==0
            if inner_due:
                inner_updates+=1;inner_tick=k;used_outer=outer_tick;qd=orientation_held['qd'].copy()
                if is_author:
                    Fc=c['d_normal_Ns_m']*(held['vd']-g['v']);parallel=g['P']@Fc;inward=-float(g['normal']@Fc)
                else:parallel=held['Fparallel'];inward=held['Fn_inward'];Fc=parallel-inward*g['normal']
                raw,parts=torque(m,d,g,parallel,inward,qd,c,home)
            limited=np.clip(raw,-arm.torque_limit,arm.torque_limit)
            command=np.clip(limited,previous-np.asarray(c['slew_Nm_s'])*h,previous+np.asarray(c['slew_Nm_s'])*h)
            amp=bool(np.any(abs(raw)>=arm.torque_limit));slew=bool(np.any(abs(command-limited)>1e-10))
            context.update(stage='integrate',q=q,v=v,raw_tau=raw,command_tau=command,Fn_true_START=Fn,
                           gap_START=g['gap'],normal_START=g['normal'],orientation_reference=qd,mode=held['mode'] if is_author else 1 if not held['contact'] else 2 if held['Fref']<10-1e-10 else 3)
            plant.apply(d,g,F);d.ctrl[:]=command;mujoco.mj_step2(m,d);integrated+=1
            packet=sensor.sample(d,k*h);corrected=packet.corrected.copy();measured=corrected+noise[k];last_fn_meas=float(measured@g['normal'])
            if np.max(abs(corrected-F))>1e-6:raise RuntimeError('FT provenance mismatch')
            actual=d.qfrc_actuator.copy();mujoco.mj_kinematics(m,d);mujoco.mj_comPos(m,d);mujoco.mj_collision(m,d)
            end=plant.geometry(d);Fn_end,_=plant.sample(end);context.update(stage='native_END',q_end=d.qpos.copy(),v_end=d.qvel.copy(),endpoint=endpoint(end,Fn_end,context['mode'],c),actual_tau=actual)
            ec=rt.physical(m,d,end,Fn_end,c,arm,normal_force_record_only=normal_force_record_only)
            if np.max(abs(actual-command))>1e-10:raise RuntimeError('actuator mismatch')
            ratio=float(np.max(abs(actual-previous)/(np.asarray(c['slew_Nm_s'])*h)))
            if ratio>1+1e-8:raise RuntimeError('actual slew violation')
            if np.any(np.array(d.warning.number)!=warning0):raise RuntimeError('MuJoCo solver warning '+str(d.warning.number))
            update=None if is_author else ctl.commit({**g,'measured_force':measured},held,intervened=amp or slew)
            mode=context['mode'];fref=held['Fref']
            row=dict(tick=k,time=k*h,available_time=(k+1)*h,q=q,v=v,tcp=g['x'],point=g['point'],projection=g['projection'],normal=g['normal'],gap=g['gap'],
                point_end=end['point'],normal_end=end['normal'],gap_end=end['gap'],Fn_true=Fn,Fn_true_end=Fn_end,delta_dot=g['delta_dot'],
                Fn_measured=last_fn_meas,measured_force=measured,query_input_measured_force=g['measured_force'],corrected_ft=corrected,raw_ft=packet.raw_site,noise=noise[k],plant_force=F,
                task_velocity=g['v'],material_slip=g['slip'],contact_velocity=g['contact_velocity'],normal_tilt_deg=o['normal_tilt_deg'],
                tool_axis=g['rotation'][:,2],ori_err_deg=o['axis_error_deg'],qd=qd,qn=orientation_held['qn'],q_measured_at_reference=orientation_held['q_measured'],
                orientation_weight=orientation_held['weight'],outer_tick=outer_tick,inner_tick=inner_tick,used_outer=used_outer,
                mode=mode,Fref=fref,force_command_world=Fc,normal_command_at_inner=inward,raw_tau=raw,command_tau=command,actual_tau=actual,
                tau_task=parts['tau_task'],tau_ori=parts['tau_ori'],tau_post=parts['tau_post'],tau_bias=parts['tau_bias'],ori_command_error=parts['ori_command_error'],
                amplitude=amp,slew=slew,slew_ratio=ratio,force_margin=min(check['force_margin'],ec['force_margin']),speed_margin=min(check['joint_speed_margin'],ec['joint_speed_margin']),
                joint_margin=min(check['joint_position_margin'],ec['joint_position_margin']),workspace_margin=min(check['workspace_margin'],ec['workspace_margin']),ft_residual=float(np.max(abs(corrected-F))),
                lift_scale=g['lift_scale'],r_contact=g['r_contact'])
            if is_author:
                row.update(muF=held['muF_N'],window_n=held['window_n'],sensor_tick=held['sensor_tick'],paper_mode=held['paper_mode'],Gamma=held['Gamma'],theta=held['theta'],
                           tank_pre=held['tank_pre_J'],tank_post=held['tank_post_J'],alpha=held['alpha'],pr=held['pr_W'],pn=held['pn_W'],pd=held['pd_W'],
                           beta_r=held['beta_r_prime'],beta_n=held['beta_n_prime'],f_contact=held['f_contact'],f_tcp=held['f_tcp'],vd=held['vd'])
            else:
                row.update({key:held[key] for key in ['delta_c','delta_star','v_delta','L','Fn_hat','Fn_inward','model_ff','preload_ff','a_n','a_T','chi','gates','Fff','Fparallel','v_wipe','psi','beta','mu','rho','contact']})
                row.update(beta_post=ctl.state['beta'],mu_post=ctl.state['mu'],u_beta=update['u_beta'],u_mu=update['u_mu'],transition=update['transition'])
            log.append(row);previous=actual.copy()
            if (k+1)%4000==0:
                if os.statvfs(ROOT).f_bavail*os.statvfs(ROOT).f_frsize<c['minimum_remaining_free_bytes']:raise RuntimeError('storage reserve')
                rt.write(out/'PROGRESS.json',dict(native=k+1,time_s=(k+1)*h,Fn=Fn_end,mode=mode,ori_err_deg=o['axis_error_deg']))
        rt.write(out/'FINAL.json',dict(tick=Nsteps,time_s=Nsteps*h,raw_mujoco_time=d.time,q=d.qpos,v=d.qvel,endpoint=endpoint(end,Fn_end,mode,c),
                                     controller=dict(window=list(ctl.window),energy=ctl.energy) if is_author else ctl.state))
    except Exception as e:
        failure=dict(reason=str(e),type=type(e).__name__,native_tick=context.get('tick'),context=context,traceback=traceback.format_exc())
        rt.write(out/'FIRST_FAILURE.json',failure)
    finally:
        try:log.close()
        except Exception as e:secondary.append(repr(e))
    result=dict(id=name,status='COMPLETE' if failure is None and log.count==Nsteps and not secondary else 'FAILED',
                integrated_native=integrated,accepted_native=log.count,requested_native=Nsteps,outer_updates=outer_updates,inner_updates=inner_updates,
                first_failure=failure,secondary=secondary,wall_s=time.monotonic()-start,QP_calls=0,Brake_calls=0,orientation_integrator=False,
                normal_force_record_only=normal_force_record_only)
    rt.write(out/'summary.json',result);return result


def main():
    ap=argparse.ArgumentParser();ap.add_argument('--config',type=Path,required=True);ap.add_argument('--out',type=Path,required=True);a=ap.parse_args()
    c=json.loads(a.config.read_text());a.out.mkdir(parents=True,exist_ok=False)
    if os.statvfs(ROOT).f_bavail*os.statvfs(ROOT).f_frsize<c['storage_forecast_bytes']+c['minimum_remaining_free_bytes']:raise RuntimeError('insufficient storage')
    if c['QP_enabled'] or c['Brake_enabled'] or c['orientation_integral_enabled']:raise ValueError('invalid isolated mode')
    rt.write(a.out/'CONFIG.json',c);common=make_common_initial(c);rt.write(a.out/'COMMON_INITIAL.json',common);common=json.loads((a.out/'COMMON_INITIAL.json').read_text())
    paths=[Path(__file__),a.config.resolve()]+[ROOT/'kuka_table_sim'/f for f in ['revised_normal_ds.py','revised_ds_experiment.py','amanhoud_rss2019.py','ik.py','ft_sensor.py','scene.py','holding.py']]+[ROOT/'assets'/f for f in ['revised_ds_scene.xml','iiwa14_torque.xml','polishing_tool.xml']]
    rt.write(a.out/'SOURCE.json',dict(commit=subprocess.check_output(['git','rev-parse','HEAD'],text=True).strip(),files={str(p.relative_to(ROOT)):rt.sha(p) for p in paths},pid=os.getpid(),pid_start=subprocess.check_output(['ps','-p',str(os.getpid()),'-o','lstart='],text=True).strip(),argv=os.sys.argv,python=platform.python_version(),numpy=np.__version__,mujoco=mujoco.__version__))
    results=[]
    for name in ['amanhoud_200_500','revised50_4000']:
        print('START',name,flush=True);r=run_case(c,name,a.out/name,common);results.append(r);rt.write(a.out/'STATUS.json',dict(state='CLOSED' if len(results)==2 else 'RUNNING',results=results))
        print('CLOSED',name,r['status'],r['accepted_native'],None if not r['first_failure'] else r['first_failure']['reason'],flush=True)

if __name__=='__main__':main()
