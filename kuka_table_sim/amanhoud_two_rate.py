"""RSS2019 corrected two-rate interface, isolated from archived torque-ZOH run.

Outer Eq33/Eq34/tank Policy imported BYTE-UNCHANGED from frozen C source.
Only velocity and fixed shared orientation are held at200Hz. The selected
inner loop recomputes damping from actual twist and current Jacobian/model.
"""
from __future__ import annotations
import argparse,hashlib,json,os,platform,subprocess,time,traceback
from pathlib import Path
import numpy as np
import mujoco
from .amanhoud_rss2019 import Policy,CompactLog,rt,FTSensor,ROOT


def inner_due(tick, stride):
    return tick % stride == 0


def inner_force(desired, actual, damping):
    return damping*(np.asarray(desired)-np.asarray(actual))


def run_case(c, scenario, out, reference):
    out.mkdir();rt.write(out/'SCENARIO.json',scenario);log=CompactLog(out)
    context=dict(stage='initial',tick=None);failure=None;secondaries=[]
    attempted=0;integrated=0;decisions=0;start=time.monotonic();solver_warnings=0
    try:
        m,d,arm,home,quat,init=rt.initial(c)
        plant=rt.Plant(m,c,scenario['k_N_m'],scenario['c_Ns_m']);sensor=FTSensor(m)
        ctl=Policy(c);h=c['native_dt_s'];N=round(c['duration_s']/h)
        noise=np.random.Generator(np.random.PCG64(c['noise_seed'])).normal(size=(N,3))*c['noise_sigma_N']
        initial=dict(**init,initial_gap=-plant.geometry(d)['delta'],noise_sha256=hashlib.sha256(noise.astype('<f8').tobytes()).hexdigest(),sensor=sensor.audit(d))
        rt.write(out/'INITIAL.json',initial)
        for key in ['q','qvel','target','home','quat','initial_gap','noise_sha256','sensor']:
            if rt.safe(initial[key]) != reference[key]:raise ValueError('common initial mismatch: '+key)
        previous=d.qfrc_bias.copy();measured=np.zeros(3);ri=np.zeros(3);prior_intervention=False
        stride=20; inner_stride=round(c['inner_dt_s']/h)
        inner_c={**c,'control_dt_s':c['inner_dt_s']}
        inner_updates=0; expected_warnings=np.array(d.warning.number).copy()
        for k in range(N):
            context=dict(stage='native_start',tick=k,time_s=k*h,integrated_native=integrated)
            if time.monotonic()-start>c['wall_limit_s']:raise TimeoutError('operational wall limit')
            mujoco.mj_step1(m,d);g=plant.geometry(d);Fn,F=plant.sample(g);checks=rt.physical(m,d,g,Fn,c,arm)
            q0=d.qpos.copy();v0=d.qvel.copy()
            if k%stride==0:
                held=ctl.decision(k,g,measured);decisions+=1
                held['orientation_command']=quat.copy()  # fixed shared reference, published at outer rate
            if inner_due(k,inner_stride):
                inner_updates+=1; inner_tick=k; used_outer_tick=held['decision_tick']
                inner_v_desired=held['v_desired'].copy();inner_v_actual=g['v'].copy()
                inner_quat=held['orientation_command'].copy()
                inner_Fc=inner_force(inner_v_desired,inner_v_actual,c['d_normal_Ns_m'])
                trans=dict(Fparallel=np.r_[inner_Fc[:2],0.],Fn_inward=-inner_Fc[2])
                raw,ri,parts=rt.torque(m,d,g,trans,home,inner_quat,ri,inner_c,held['mode']==2,prior_intervention)
            limited=np.clip(raw,-arm.torque_limit,arm.torque_limit)
            command=np.clip(limited,previous-np.asarray(c['slew_Nm_s'])*h,previous+np.asarray(c['slew_Nm_s'])*h)
            amp=bool(np.any(abs(raw)>=arm.torque_limit));slew=bool(np.any(abs(command-limited)>1e-10))
            prior_intervention=amp or slew
            context.update(stage='integrate',raw_tau=raw,command_tau=command,field=held,Fn_true_N=Fn)
            plant.apply(d,g,F,np.zeros(3));d.ctrl[:]=command;attempted+=1
            mujoco.mj_step2(m,d);integrated+=1
            packet=sensor.sample(d,k*h);corrected=packet.corrected.copy();measured=corrected+noise[k]
            if np.max(abs(corrected-F))>1e-6:raise RuntimeError('FT physical provenance mismatch')
            actual=d.qfrc_actuator.copy()
            mujoco.mj_kinematics(m,d);mujoco.mj_comPos(m,d);mujoco.mj_collision(m,d)
            end=plant.geometry(d);Fn_end,_=plant.sample(end)
            context.update(stage='native_end',q_end=d.qpos.copy(),v_end=d.qvel.copy(),Fn_true_end_N=Fn_end,actual_tau=actual)
            ec=rt.physical(m,d,end,Fn_end,c,arm)
            if np.max(abs(actual-command))>1e-10:raise RuntimeError('actuator delivery mismatch')
            ratio=float(np.max(abs(actual-previous)/(np.asarray(c['slew_Nm_s'])*h)))
            if ratio>1+1e-8:raise RuntimeError('actual slew violation')
            newwarnings=np.array(d.warning.number)-expected_warnings
            if np.any(newwarnings):solver_warnings=int(newwarnings.sum());raise RuntimeError('MuJoCo solver warning: '+str(newwarnings))
            row=dict(tick=k,time=k*h,available_time=(k+1)*h,q=q0,v=v0,q_end=d.qpos.copy(),v_end=d.qvel.copy(),
                     tcp=g['x'],point=g['point'],task_velocity=g['v'],slip=g['slip'],gap=-g['delta'],gap_end=-end['delta'],
                     delta_dot=g['delta_dot'],Fn_true=Fn,Fn_true_end=Fn_end,Fn_measured=float(measured[2]),
                     corrected_ft=corrected,raw_ft=packet.raw_site,noise=noise[k],plant_force=F,
                     raw_tau=raw,command_tau=command,actual_tau=actual,amplitude=amp,slew=slew,slew_ratio=ratio,
                     inner_tick=inner_tick,inner_used_outer_tick=used_outer_tick,inner_v_desired=inner_v_desired,inner_v_actual=inner_v_actual,inner_Fc=inner_Fc,inner_quat=inner_quat,
                     tau_task=parts['tau_task'],tau_ori=parts['tau_ori'],tau_post=parts['tau_post'],tau_bias=parts['tau_bias'],
                     force_margin=min(checks['force_margin'],ec['force_margin']),speed_margin=min(checks['joint_speed_margin'],ec['joint_speed_margin']),
                     joint_margin=min(checks['joint_position_margin'],ec['joint_position_margin']),workspace_margin=min(checks['workspace_margin'],ec['workspace_margin']),
                     ft_residual=float(np.max(abs(corrected-F))),**held)
            log.append(row);previous=actual.copy()
            if (k+1)%4000==0:
                if os.statvfs(ROOT).f_bavail*os.statvfs(ROOT).f_frsize<c['minimum_remaining_free_bytes']:raise RuntimeError('storage reserve reached')
                rt.write(out/'PROGRESS.json',dict(completed=k+1,time_s=(k+1)*h,Fn_true_N=Fn_end,Fd_N=held['Fd_N'],tank_J=ctl.energy,inner_updates=inner_updates))
        rt.write(out/'FINAL.json',dict(q=d.qpos,v=d.qvel,time_s=d.time,previous_tau=previous,orientation_integral=ri,tank_J=ctl.energy,FT_window=list(ctl.window)))
    except Exception as e:
        failure=dict(reason=str(e),type=type(e).__name__,native_tick=context.get('tick'),context=context,traceback=traceback.format_exc())
        rt.write(out/'FIRST_FAILURE.json',failure)
    finally:
        try:log.close()
        except Exception as e:secondaries.append(repr(e))
    result=dict(id=scenario['id'],status='COMPLETE' if failure is None and log.count==round(c['duration_s']/c['native_dt_s']) and not secondaries else 'FAILED',
                constructor_count=1,run_count=1,attempted_native=attempted,integrated_native=integrated,accepted_logged_native=log.count,
                control_decisions=decisions,inner_updates=locals().get('inner_updates',0),inner_rate_hz=c['inner_rate_hz'],requested_native=round(c['duration_s']/c['native_dt_s']),wall_s=time.monotonic()-start,
                first_failure=failure,secondary_errors=secondaries,solver_warnings=solver_warnings,QP_calls=0,Brake_calls=0)
    rt.write(out/'summary.json',result);return result


def main():
    ap=argparse.ArgumentParser();ap.add_argument('--config',type=Path,required=True);ap.add_argument('--out',type=Path,required=True);a=ap.parse_args()
    c=json.loads(a.config.read_text());a.out.mkdir(parents=True,exist_ok=False)
    free=os.statvfs(ROOT).f_bavail*os.statvfs(ROOT).f_frsize
    if free<c['storage_forecast_bytes']+c['minimum_remaining_free_bytes']:raise RuntimeError('insufficient fresh storage')
    if c['inner_rate_hz'] not in [4000,500] or c['inner_dt_s']!=1/c['inner_rate_hz'] or c['control_dt_s']/c['native_dt_s']!=20 or c['d_normal_Ns_m']!=c['d_tangent_Ns_m'] or any(c[k] for k in ['QP_enabled','Brake_enabled']):raise ValueError('invalid mode/cadence')
    old=ROOT/c['reference_output_relative'];oldstatus=json.loads((old/'STATUS.json').read_text())
    oldsource=json.loads((old/'SOURCE.json').read_text())
    for name, expected in oldsource['source_files'].items():
        if name.startswith('assets/') or name in ['kuka_table_sim/revised_ds_experiment.py','kuka_table_sim/ft_sensor.py','kuka_table_sim/scene.py','kuka_table_sim/ik.py','kuka_table_sim/holding.py']:
            if rt.sha(ROOT/name)!=expected:raise ValueError('shared physical source drift: '+name)
    reference=json.loads((old/'cold__matched__contact_gated_open/INITIAL.json').read_text())
    reuse=[]
    oldcfg=json.loads((old/'CONFIG.json').read_text())
    for field in ['native_dt_s','duration_s','centre_xy_m','radius_m','speed_m_s','initial_gap_m','noise_seed','noise_sigma_N','mu_plant','slip_regularization_m_s','Fn_hard_N','joint_speed_limit_rad_s','workspace_min_m','workspace_max_m','slew_Nm_s','rotation_frequency_hz']:
        if c[field]!=oldcfg[field]:raise ValueError('common config drift: '+field)
    for cell in oldstatus['cells']:
        if not cell.get('reused'):continue
        p=Path(cell['path']);i=json.loads((p/'INITIAL.json').read_text());s=json.loads((p/'SCENARIO.json').read_text())
        for field in ['q','qvel','target','home','quat','initial_gap','noise_sha256','sensor']:
            if i[field]!=reference[field]:raise ValueError('existing nine-cell cold/noise drift: '+cell['id']+':'+field)
        if s['k_N_m']!=38000*{'minus30':.7,'matched':1.,'plus30':1.3}[cell['plant']] or s['c_Ns_m']!=40:raise ValueError('reference plant drift')
        reuse.append(dict(id=cell['id'],path=str(p),INITIAL_SHA=rt.sha(p/'INITIAL.json'),SCENARIO_SHA=rt.sha(p/'SCENARIO.json'),native_manifest_SHA=rt.sha(p/'native/manifest.json')))
    rt.write(a.out/'REFERENCE_COMPARABILITY.json',dict(reference_initial_SHA=rt.sha(old/'cold__matched__contact_gated_open/INITIAL.json'),verified_existing_nine=reuse,not_rerun=True))
    rt.write(a.out/'CONFIG.json',c)
    paths=[Path(__file__),a.config.resolve(),ROOT/'kuka_table_sim/amanhoud_rss2019.py']+[ROOT/'kuka_table_sim'/p for p in ['revised_ds_experiment.py','ft_sensor.py','scene.py','ik.py','holding.py']]+[ROOT/'assets'/p for p in ['revised_ds_scene.xml','iiwa14_torque.xml','polishing_tool.xml']]
    rt.write(a.out/'SOURCE.json',dict(commit=subprocess.check_output(['git','rev-parse','HEAD'],cwd=ROOT,text=True).strip(),files={str(p.relative_to(ROOT)):rt.sha(p) for p in paths},author_commit='9f7c58099e7d854ee387ea0f9c2423d6ee238f78',author_cpp_SHA=rt.sha(ROOT/'docs/amanhoud_rss2019_20261203/sources/src/SurfacePolishing.cpp'),paper_SHA=rt.sha(ROOT/'docs/amanhoud_rss2019_20261203/sources/Amanhoud_RSS2019.pdf'),plan_SHA=rt.sha(ROOT/'docs/amanhoud_two_rate_20261203/PRE_RUN_PLAN.json'),pid=os.getpid(),pid_start=subprocess.check_output(['ps','-p',str(os.getpid()),'-o','lstart='],text=True).strip(),argv=os.sys.argv,python=platform.python_version(),numpy=np.__version__,mujoco=mujoco.__version__,free_before_bytes=free))
    results=[]
    for name,factor in [('minus30',.7),('matched',1.),('plus30',1.3)]:
        scenario=dict(id=name,k_N_m=38000*factor,c_Ns_m=40.,events=[])
        print('START',name,flush=True)
        result=run_case(c,scenario,a.out/name,reference);results.append(result)
        rt.write(a.out/'STATUS.json',dict(state='RUNNING' if len(results)<3 else 'CLOSED',results=results))
        print('CLOSED',name,result['status'],result['accepted_logged_native'],'failure',None if result['first_failure'] is None else result['first_failure']['reason'],flush=True)
        # Three distinct predeclared physical plants; a failure is never retried.
    rt.write(a.out/'STATUS.json',dict(state='CLOSED',results=results))

if __name__=='__main__':main()
