"""Task-matched RSS2019 polishing, independent entry; GPL-3.0-or-later.

Eq33 rotation follows epfl-lasa/ds_based_contact_tasks commit 9f7c580,
SurfacePolishing.cpp:451-470,511-574. Eq34 uses the paper's <= boundary.
No force-error adaptation, EMA, hysteresis, ramp or hidden force feedback.
"""
from __future__ import annotations
import argparse, collections, copy, hashlib, json, math, os, platform
from pathlib import Path
import subprocess, time, traceback
import mujoco
import numpy as np
from . import revised_ds_experiment as rt
from .ft_sensor import FTSensor

ROOT = Path(__file__).resolve().parents[1]


def rotation_field(x, gap, contact, c):
    """Author clamped Gamma, normalized polishingDS, Rodrigues, inward n."""
    n = np.array([0., 0., -1.])
    p = np.asarray(x)[:2] - c['centre_xy_m']
    r = float(np.linalg.norm(p))
    if r < c['radial_domain_min_m']:
        raise ValueError('undefined circular field')
    er = np.r_[p/r, 0.]
    et = np.cross(-n, er)
    w = -(r-c['radius_m'])*er + r*c['author_circle_omega_rad_s']*et
    tangent = w/np.linalg.norm(w)
    angle = math.acos(float(np.clip(n@tangent, -1., 1.)))
    gamma = max(float(gap), 0.)  # public source:438-440
    theta = angle if contact else (1-math.tanh(c['rotation_distance_gain_per_m']*gamma))*angle
    u = np.cross(n, tangent); u /= np.linalg.norm(u)
    K = np.array([[0., -u[2], u[1]], [u[2], 0., -u[0]], [-u[1], u[0], 0.]])
    R = np.eye(3)+math.sin(theta)*K+(1-math.cos(theta))*(K@K)
    return R@n*c['speed_m_s'], tangent, theta, gamma


def eq34(gamma, muF, c):
    if gamma > c['force_distance_m']: return 0., 0
    if muF < c['force_threshold_N']: return c['precontact_force_N'], 1
    return c['desired_force_N'], 2


def tank_step(s, v, f, fn, c):
    """Paper23-28 with explicit Euler at200Hz; author upper/lower clipping.

    All nominal f is nonconservative. Account is translational only; shared
    orientation/nullspace terms are not a whole-robot passivity certificate.
    """
    cap = c['tank_cap_J']; ds = c['tank_transition_J']; d = c['d_normal_Ns_m']
    alpha = 1. if s < cap-ds else 0. if s > cap else .5*(1+math.cos(math.pi*(s-(cap-ds))/ds))
    pr, pn, pd = float(d*(v@f)), float(d*(v@fn)), float(d*(v@v))
    def beta(p): return 0. if (s < 0. and p > 0.) or (s > cap and p < 0.) else 1.
    br, bn = beta(pr), beta(pn)
    brp, bnp = (1. if pr < 0. else br), (1. if pn < 0. else bn)
    unbounded = s+c['control_dt_s']*(alpha*pd-br*pr-bn*pn)
    post = float(np.clip(unbounded, 0., cap))
    return dict(tank_pre_J=s, tank_post_J=post, alpha=alpha, pr_W=pr,
                pn_W=pn, pd_W=pd, beta_r=br, beta_n=bn, beta_r_prime=brp,
                beta_n_prime=bnp, tank_clip_J=post-unbounded), brp*f+bnp*fn


class Policy:
    def __init__(self, c):
        self.c = c; self.window = collections.deque(maxlen=c['force_window_samples'])
        self.energy = c['tank_initial_J']

    def decision(self, tick, g, last_measured):
        c = self.c
        # At tick20j the previous native START measurement is now available.
        # No fabricated initial FT sample. Mean remains0 until ten real samples.
        if tick:
            self.window.append(float(last_measured[2]))
        muF = float(np.mean(self.window)) if len(self.window)==c['force_window_samples'] else 0.
        gamma = max(-g['delta'], 0.)
        fd, mode = eq34(gamma, muF, c)
        f, tangent, theta, gamma = rotation_field(g['x'], -g['delta'], mode==2, c)
        fn = np.array([0., 0., -fd/c['d_normal_Ns_m']])
        account, vd = tank_step(self.energy, g['v'], f, fn, c)
        self.energy = account['tank_post_J']
        force = c['d_normal_Ns_m']*(vd-g['v'])
        return dict(decision_tick=tick, sensor_tick=tick-1 if tick else -1,
                    FT_window_count=len(self.window), muF_N=muF, Gamma_m=gamma,
                    Fd_N=fd, mode=mode, theta_rad=theta, f_nominal=f,
                    tangent=tangent, v_desired=vd, Fc=force, **account)


class CompactLog:
    def __init__(self, out):
        self.out=out; self.rows=[]; self.count=0; self.parts=[]
        (out/'native').mkdir()
    def append(self,row):
        self.rows.append(row); self.count+=1
        if len(self.rows)==4000: self.flush()
    def flush(self):
        if not self.rows:return
        p=self.out/'native'/f'chunk_{len(self.parts):06d}.npz'
        np.savez_compressed(p, **{k:np.asarray([r[k] for r in self.rows]) for k in self.rows[0]})
        self.parts.append(dict(path=str(p.relative_to(self.out)),rows=len(self.rows),bytes=p.stat().st_size,sha256=rt.sha(p)))
        self.rows=[];rt.write(self.out/'native/manifest.json',dict(rows=self.count,chunks=self.parts))
    def close(self):self.flush()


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
        stride=round(c['control_dt_s']/h);expected_warnings=np.array(d.warning.number).copy()
        for k in range(N):
            context=dict(stage='native_start',tick=k,time_s=k*h,integrated_native=integrated)
            if time.monotonic()-start>c['wall_limit_s']:raise TimeoutError('operational wall limit')
            mujoco.mj_step1(m,d);g=plant.geometry(d);Fn,F=plant.sample(g);checks=rt.physical(m,d,g,Fn,c,arm)
            q0=d.qpos.copy();v0=d.qvel.copy()
            if k%stride==0:
                held=ctl.decision(k,g,measured);decisions+=1
                # Shared original exact torque-null posture and fixed2Hz orientation.
                # Translation is exclusively RSS2019 Fc, not either old baseline.
                trans=dict(Fparallel=np.r_[held['Fc'][:2],0.],Fn_inward=-held['Fc'][2])
                raw,ri,parts=rt.torque(m,d,g,trans,home,quat,ri,c,held['mode']==2,prior_intervention)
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
                     force_margin=min(checks['force_margin'],ec['force_margin']),speed_margin=min(checks['joint_speed_margin'],ec['joint_speed_margin']),
                     joint_margin=min(checks['joint_position_margin'],ec['joint_position_margin']),workspace_margin=min(checks['workspace_margin'],ec['workspace_margin']),
                     ft_residual=float(np.max(abs(corrected-F))),**held)
            log.append(row);previous=actual.copy()
            if (k+1)%4000==0:rt.write(out/'PROGRESS.json',dict(completed=k+1,time_s=(k+1)*h,Fn_true_N=Fn_end,Fd_N=held['Fd_N'],tank_J=ctl.energy))
        rt.write(out/'FINAL.json',dict(q=d.qpos,v=d.qvel,time_s=d.time,previous_tau=previous,orientation_integral=ri,tank_J=ctl.energy,FT_window=list(ctl.window)))
    except Exception as e:
        failure=dict(reason=str(e),type=type(e).__name__,native_tick=context.get('tick'),context=context,traceback=traceback.format_exc())
        rt.write(out/'FIRST_FAILURE.json',failure)
    finally:
        try:log.close()
        except Exception as e:secondaries.append(repr(e))
    result=dict(id=scenario['id'],status='COMPLETE' if failure is None and log.count==round(c['duration_s']/c['native_dt_s']) and not secondaries else 'FAILED',
                constructor_count=1,run_count=1,attempted_native=attempted,integrated_native=integrated,accepted_logged_native=log.count,
                control_decisions=decisions,requested_native=round(c['duration_s']/c['native_dt_s']),wall_s=time.monotonic()-start,
                first_failure=failure,secondary_errors=secondaries,solver_warnings=solver_warnings,QP_calls=0,Brake_calls=0)
    rt.write(out/'summary.json',result);return result


def main():
    ap=argparse.ArgumentParser();ap.add_argument('--config',type=Path,required=True);ap.add_argument('--out',type=Path,required=True);a=ap.parse_args()
    c=json.loads(a.config.read_text());a.out.mkdir(parents=True,exist_ok=False)
    free=os.statvfs(ROOT).f_bavail*os.statvfs(ROOT).f_frsize
    if free<c['storage_forecast_bytes']+c['minimum_remaining_free_bytes']:raise RuntimeError('insufficient fresh storage')
    if c['control_dt_s']/c['native_dt_s']!=20 or c['d_normal_Ns_m']!=c['d_tangent_Ns_m'] or any(c[k] for k in ['QP_enabled','Brake_enabled']):raise ValueError('invalid mode/cadence')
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
    paths=[Path(__file__),ROOT/'configs/amanhoud_rss2019_20261203.json']+[ROOT/'kuka_table_sim'/p for p in ['revised_ds_experiment.py','ft_sensor.py','scene.py','ik.py','holding.py']]+[ROOT/'assets'/p for p in ['revised_ds_scene.xml','iiwa14_torque.xml','polishing_tool.xml']]
    rt.write(a.out/'SOURCE.json',dict(commit=subprocess.check_output(['git','rev-parse','HEAD'],cwd=ROOT,text=True).strip(),files={str(p.relative_to(ROOT)):rt.sha(p) for p in paths},author_commit='9f7c58099e7d854ee387ea0f9c2423d6ee238f78',author_cpp_SHA=rt.sha(ROOT/'docs/amanhoud_rss2019_20261203/sources/src/SurfacePolishing.cpp'),paper_SHA=rt.sha(ROOT/'docs/amanhoud_rss2019_20261203/sources/Amanhoud_RSS2019.pdf'),plan_SHA=rt.sha(ROOT/'docs/amanhoud_rss2019_20261203/PRE_RUN_PLAN.json'),pid=os.getpid(),pid_start=subprocess.check_output(['ps','-p',str(os.getpid()),'-o','lstart='],text=True).strip(),argv=os.sys.argv,python=platform.python_version(),numpy=np.__version__,mujoco=mujoco.__version__,free_before_bytes=free))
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
