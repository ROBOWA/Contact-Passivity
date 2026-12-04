"""Paired sphere runs: one mj_step per1ms, synchronized DS/torque at500Hz.

Frozen sphere geometry/controllers are imported. Only clock scheduling changes;
the revised private time base is explicitly2ms. Previous native START wristFT
is published at END, consumed once on even control ticks. No future sensing.
"""
from __future__ import annotations
import argparse,copy,hashlib,json,os,platform,subprocess,sys,time,traceback
from pathlib import Path
import mujoco
import numpy as np
from . import sphere_wiping as sw
from .amanhoud_rss2019 import CompactLog
from .ft_sensor import FTSensor

ROOT=sw.ROOT
METHODS=['amanhoud_500_1000','revised50_500_1000']


class ControlClockDS(sw.SphereRevisedDS):
    def __init__(self,c):
        super().__init__(c)
        self.h=c['control_dt_s']


def limit_at_control(raw,previous,limits,rates,dt):
    bounded=np.clip(raw,-limits,limits)
    command=np.clip(bounded,previous-np.asarray(rates)*dt,previous+np.asarray(rates)*dt)
    return command,bool(np.any(abs(raw)>=limits)),bool(np.any(abs(command-bounded)>1e-10))


def run_case(base,name,out,common,reference_initial=None):
    out.mkdir();log=CompactLog(out);author=name.startswith('amanhoud')
    c=copy.deepcopy(base)
    c.update(method=name,outer_rate_hz=500,inner_rate_hz=500,physics_rate_hz=1000)
    if author:c.update(d_normal_Ns_m=150.,d_tangent_Ns_m=150.,force_distance_m=.05,force_threshold_N=3.,
        precontact_force_N=3.,desired_force_N=10.,tank_cap_J=60.,tank_transition_J=6.,tank_enabled=True)
    else:c.update(tank_enabled=False)
    sw.rt.write(out/'CONFIG.json',c)
    h=c['native_dt_s'];dt=c['control_dt_s'];N=round(c['duration_s']/h)
    assert h==.001 and dt==.002 and N==60000
    context=dict(stage='construct',tick=None);failed=None;secondary=[];integrated=0;ds_calls=0;tau_calls=0;commits=0;start=time.monotonic()
    try:
        m,d,arm,home=sw.fresh_robot(c,np.array(common['q']));plant=sw.SpherePlant(m,c);sensor=FTSensor(m)
        assert float(m.opt.timestep)==h
        ctl=sw.SphereAmanhoud(c) if author else ControlClockDS(c)
        assert author or ctl.h==dt
        noise=np.random.Generator(np.random.PCG64(c['noise_seed'])).normal(size=(N,3))*c['noise_sigma_N']
        noise_sha=hashlib.sha256(noise.astype('<f8').tobytes()).hexdigest()
        g=plant.geometry(d)
        init=dict(q=d.qpos.copy(),v=d.qvel.copy(),geometry=sw.endpoint(g,plant.sample(g)[0],1,c),
            noise_SHA=noise_sha,noise_grid_dt_s=h,noise_rows=N,sensor=sensor.audit(d),model_dt=float(m.opt.timestep),
            integrator=int(m.opt.integrator),initial_torque_reference=d.qfrc_bias.copy())
        sw.rt.write(out/'INITIAL.json',init)
        if reference_initial is not None and sw.rt.safe(init)!=reference_initial:raise ValueError('paired full initial/noise identity mismatch')
        previous=d.qfrc_bias.copy();measured=np.zeros(3);last_fn=0.;packet_g=None;held=None;warnings=np.array(d.warning.number).copy()
        for k in range(N):
            context=dict(stage='native_START',tick=k,time_s=k*h,integrated_native=integrated)
            if time.monotonic()-start>c['wall_limit_s']:raise TimeoutError('original wall bound')
            # Refresh current kinematics/dynamics; forward never integrates.
            mujoco.mj_forward(m,d);g=plant.geometry(d);Fn,F=plant.sample(g)
            check=sw.rt.physical(m,d,g,Fn,c,arm,normal_force_record_only=True)
            q=d.qpos.copy();v=d.qvel.copy();o=sw.orientation_reference(g['rotation'],g['normal'],g['gap'],c)
            due=k%2==0;update=None
            if due:
                if not author and packet_g is not None:
                    # One fresh, synchronized previous physical packet per control.
                    ctl.n=packet_g['normal'].copy()
                    completed={**packet_g,'tick':ctl.state['tick'],'measured_force':measured.copy(),'valid':True}
                    update=ctl.commit(completed,held,intervened=amp or slew);commits+=1
                before=copy.deepcopy(ctl.state) if not author else None
                g.update(tick=k//2,measured_force=measured.copy(),valid=k>0)
                held=ctl.decision(k,g,last_fn) if author else ctl.query(g);ds_calls+=1
                qd=o['qd'].copy();control_tick=k
                if author:
                    Fc=c['d_normal_Ns_m']*(held['vd']-g['v']);parallel=g['P']@Fc;inward=-float(g['normal']@Fc)
                else:parallel=held['Fparallel'];inward=held['Fn_inward'];Fc=parallel-inward*g['normal']
                raw,parts=sw.torque(m,d,g,parallel,inward,qd,c,home);tau_calls+=1
                command,amp,slew=limit_at_control(raw,previous,arm.torque_limit,c['slew_Nm_s'],dt)
                ratio=float(np.max(abs(command-previous)/(np.array(c['slew_Nm_s'])*dt)))
                if ratio>1+1e-8:raise RuntimeError('control-time torque slew')
                previous=command.copy();ref_o=o
            context.update(stage='integrate',q=q,v=v,raw_tau=raw,command_tau=command,Fn_true_START=Fn,gap_START=g['gap'],
                mode=held['mode'] if author else 1 if not held['contact'] else 2 if held['Fref']<10-1e-10 else 3)
            used_measured=measured.copy();used_sample=k-1 if due and k else -1 if due else input_tick
            if due:input_tick=used_sample
            plant.apply(d,g,F);d.ctrl[:]=command
            mujoco.mj_step(m,d);integrated+=1  # EXACTLY one1ms integration.
            packet=sensor.sample(d,k*h);corrected=packet.corrected.copy();measured=corrected+noise[k];last_fn=float(measured@g['normal'])
            if np.max(abs(corrected-F))>1e-6:raise RuntimeError('FT provenance mismatch')
            packet_g=g
            actual=d.qfrc_actuator.copy()
            mujoco.mj_kinematics(m,d);mujoco.mj_comPos(m,d);mujoco.mj_collision(m,d)
            end=plant.geometry(d);Fn_end,_=plant.sample(end)
            context.update(stage='native_END',q_end=d.qpos.copy(),v_end=d.qvel.copy(),endpoint=sw.endpoint(end,Fn_end,context['mode'],c),actual_tau=actual)
            ec=sw.rt.physical(m,d,end,Fn_end,c,arm,normal_force_record_only=True)
            if not np.array_equal(actual,command):raise RuntimeError('actual actuator mismatch')
            if abs(d.time-(k+1)*h)>1e-8:raise RuntimeError('simulation clock mismatch')
            if np.any(np.array(d.warning.number)!=warnings):raise RuntimeError('MuJoCo solver warning')
            row=dict(tick=k,time=k*h,available_time=(k+1)*h,simulation_END=d.time,model_dt=float(m.opt.timestep),
                control_due=due,control_tick=control_tick,control_dt=dt,controller_h=dt if author else ctl.h,measurement_tick=input_tick,
                q=q,v=v,tcp=g['x'],point=g['point'],projection=g['projection'],normal=g['normal'],gap=g['gap'],delta_dot=g['delta_dot'],
                point_end=end['point'],gap_end=end['gap'],normal_end=end['normal'],Fn_true=Fn,Fn_true_end=Fn_end,
                Fn_measured=last_fn,measured_force=measured,corrected_ft=corrected,noise=noise[k],plant_force=F,
                control_input_measured_force=used_measured if due else query_measured,task_velocity=g['v'],contact_velocity=g['contact_velocity'],material_slip=g['slip'],
                tool_axis=g['rotation'][:,2],ori_err_deg=o['axis_error_deg'],qd=qd,qn=ref_o['qn'],orientation_weight=ref_o['weight'],
                mode=context['mode'],Fref=held['Fref'],force_command_world=Fc,normal_command_at_control=inward,
                raw_tau=raw,command_tau=command,actual_tau=actual,amplitude=amp,slew=slew,slew_ratio=ratio,
                tau_task=parts['tau_task'],tau_ori=parts['tau_ori'],tau_post=parts['tau_post'],tau_bias=parts['tau_bias'],
                force_margin=min(check['force_margin'],ec['force_margin']),speed_margin=min(check['joint_speed_margin'],ec['joint_speed_margin']),
                joint_margin=min(check['joint_position_margin'],ec['joint_position_margin']),workspace_margin=min(check['workspace_margin'],ec['workspace_margin']),ft_residual=float(np.max(abs(corrected-F))))
            if due:query_measured=used_measured.copy()
            if author:
                row.update(muF=held['muF_N'],window_n=held['window_n'],sensor_tick=held['sensor_tick'],
                    tank_pre=held['tank_pre_J'],tank_post=held['tank_post_J'],tank_clip=held['tank_clip_J'],
                    beta_r=held['beta_r_prime'],beta_n=held['beta_n_prime'],pr=held['pr_W'],pn=held['pn_W'],pd=held['pd_W'],alpha=held['alpha'],vd=held['vd'])
            else:
                row.update({key:held[key] for key in ['delta_c','delta_star','v_delta','L','Fn_hat','Fn_inward','model_ff','preload_ff','a_n','a_T','chi','gates','Fff','Fparallel','v_wipe','psi','beta','mu','rho','contact']})
                row.update(state_tick=before['tick'],ramp_age=before['ramp_age'],entry_count=before['entry'],exit_count=before['exit'],
                    blend_age=before['blend_age'],u_beta=bool(due and update and update['u_beta']),u_mu=bool(due and update and update['u_mu']),
                    estimator_commit=bool(due and update),estimator_packet_tick=k-1 if due and update else -1,transition=bool(due and update and update['transition']))
            log.append(row)
            if (k+1)%1000==0:
                if os.statvfs(ROOT).f_bavail*os.statvfs(ROOT).f_frsize<c['minimum_remaining_free_bytes']:raise RuntimeError('storage reserve')
                sw.rt.write(out/'PROGRESS.json',dict(native=k+1,time_s=(k+1)*h,simulation_time=d.time,Fn=Fn_end,mode=context['mode']))
        sw.rt.write(out/'FINAL.json',dict(tick=N,time_s=N*h,simulation_time=d.time,q=d.qpos,v=d.qvel,endpoint=sw.endpoint(end,Fn_end,context['mode'],c),
            controller=dict(window=list(ctl.window),energy=ctl.energy) if author else ctl.state))
    except Exception as e:
        failed=dict(reason=str(e),type=type(e).__name__,native_tick=context.get('tick'),context=context,traceback=traceback.format_exc())
        sw.rt.write(out/'FIRST_FAILURE.json',failed)
    finally:
        try:log.close()
        except Exception as e:secondary.append(repr(e))
    result=dict(id=name,status='COMPLETE' if failed is None and log.count==N and not secondary else 'FAILED',
        integrated_native=integrated,accepted_native=log.count,requested_native=N,n_steps=integrated,mj_step_calls=integrated,
        DS_updates=ds_calls,tau_updates=tau_calls,estimator_commits=commits,model_dt=h,ctrl_dt=dt,sim_end_s=integrated*h,
        first_failure=failed,secondary=secondary,wall_s=time.monotonic()-start,QP_calls=0,Brake_calls=0,normal_force_record_only=True)
    sw.rt.write(out/'summary.json',result);return result


def main():
    ap=argparse.ArgumentParser();ap.add_argument('--config',type=Path,required=True);ap.add_argument('--out',type=Path,required=True);a=ap.parse_args()
    if a.out.exists():raise FileExistsError(a.out)
    c=json.loads(a.config.read_text());assert c['native_dt_s']==.001 and c['control_dt_s']==.002
    if c['QP_enabled'] or c['Brake_enabled'] or c['orientation_integral_enabled']:raise ValueError('isolated nominal only')
    fs=os.statvfs(ROOT)
    if fs.f_bavail*fs.f_frsize<c['storage_forecast_bytes']+c['minimum_remaining_free_bytes']:raise RuntimeError('storage preflight')
    a.out.mkdir(parents=True);sw.rt.write(a.out/'CONFIG.json',c)
    old=ROOT/'results/track-compliance/outputs/sphere_wiping_20261203/attempt01'
    common=json.loads((old/'COMMON_INITIAL.json').read_text());sw.rt.write(a.out/'COMMON_INITIAL.json',common)
    paths=[Path(__file__),a.config.resolve()]+[ROOT/rel for rel in json.loads((old/'SOURCE.json').read_text())['files']]
    paths=list(dict.fromkeys(paths))
    sw.rt.write(a.out/'SOURCE.json',dict(commit=subprocess.check_output(['git','rev-parse','HEAD'],text=True).strip(),
        frozen_geometry_controller_commit='dd108f67351543644059942179aefcd79c450f6f',files={str(p.relative_to(ROOT)):sw.rt.sha(p) for p in paths},
        pid=os.getpid(),pid_start=subprocess.check_output(['ps','-p',str(os.getpid()),'-o','lstart='],text=True).strip(),argv=sys.argv,
        python=platform.python_version(),numpy=np.__version__,mujoco=mujoco.__version__,initial_reference_SHA=sw.rt.sha(old/'COMMON_INITIAL.json')))
    results=[];initial=None
    for name in METHODS:
        sw.rt.write(a.out/'STATUS.json',dict(state='RUNNING',next_method=name,results=results))
        print('START',name,flush=True);res=run_case(c,name,a.out/name,common,initial);results.append(res)
        print('CLOSED',name,res['status'],res['accepted_native'],None if res['first_failure'] is None else res['first_failure']['reason'],flush=True)
        if initial is None and (a.out/name/'INITIAL.json').exists():initial=json.loads((a.out/name/'INITIAL.json').read_text())
    sw.rt.write(a.out/'STATUS.json',dict(state='CLOSED',physics_trajectories=len(results),results=results))
    return 0 if all(x['status']=='COMPLETE' for x in results) else 2


if __name__=='__main__':raise SystemExit(main())
