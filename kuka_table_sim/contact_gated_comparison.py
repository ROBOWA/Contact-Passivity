"""User-corrected pure-geometric, contact-gated open-loop DS experiment.

Only known geometry/velocity enter baseline output. The old spring baseline
is never constructed/called. Reuse R2 physical loop without changing its bytes.
"""
from __future__ import annotations
import argparse
import copy
import json
import math
import os
from pathlib import Path
import platform
import shutil
import subprocess
import time
import numpy as np
from . import revised_ds_experiment as runtime
from . import rss_stage1_comparison as previous

ROOT = Path(__file__).resolve().parents[1]
DOC = ROOT/'docs/contact_gated_open_loop_20261203'
PLAN = DOC/'PRE_RUN_PLAN.json'
SPEC_PATH = ROOT/'configs/contact_gated_open_loop_20261203.json'
BASE_CONFIG = ROOT/'configs/revised_ds_20261203.json'
BASE_INITIAL = runtime.initial
ACTIVE = None


def geometric_terms(s, spec):
    """No epsilon/snap. Stable cos(theta)=sin(a); exactly zero for s<=0."""
    a = math.pi/2*math.tanh(max(float(s), 0.)/spec['approach_La_m'])
    psi = math.cos(a)
    raw_in = spec['approach_va_m_s']*math.sin(a)
    inward_geo = float(np.clip(raw_in, -spec['geometry_normal_limit_m_s'],
                              spec['geometry_normal_limit_m_s']))
    ac = float(float(s) <= 0.)
    bias = ac*spec['Fdesired_N']/spec['d_normal_Ns_m']
    return psi, inward_geo, ac, bias, inward_geo != raw_in


class ContactGatedDS:
    """Pure query: no position spring/target depth/model/preload or force input.

    Separate FT contact monitor only permits the COMMON orientation integral;
    it never selects the normal bias. Zero model fields are logger placeholders,
    not implemented estimators. The gap is the same known tool-bottom geometry
    available to every method; no plant force or stiffness enters this class.
    """
    def __init__(self, cfg, spec):
        self.cfg, self.spec = copy.deepcopy(cfg), copy.deepcopy(spec)
        self.n = np.array([0., 0., 1.]); self.gain = 0.
        assert cfg['d_normal_Ns_m'] == cfg['d_tangent_Ns_m'] == spec['d_normal_Ns_m'] == 400.
        self.state = dict(tick=0, contact=False, entry=0, exit=0, switches=0,
                          confirmed_tick=None, beta=0., mu=.15)

    def query(self, g):
        c = self.cfg; x = np.asarray(g['x']); v = np.asarray(g['v'])
        p = x[:2]-c['centre_xy_m']; r = float(np.linalg.norm(p))
        if not np.isfinite(r) or r < c['radial_domain_min_m']:
            raise ValueError('undefined radial direction')
        er = np.r_[p/r, 0.]; et = np.cross(self.n, er)
        wipe = c['speed_m_s']*et-c['radial_gain_s']*(r-c['radius_m'])*er
        psi, geo_in, ac, bias, clipped = geometric_terms(-float(g['delta']), self.spec)
        # The .025m/s contact bias is appended AFTER geometry-only saturation.
        vd = geo_in+bias
        vt = v.copy(); vt[2] = 0.
        parallel = c['d_tangent_Ns_m']*(psi*wipe-vt)
        inward = c['d_normal_Ns_m']*(vd-float(g['delta_dot']))
        return dict(Fref=10., delta_star=0., target_depth_limited=False,
            delta_c=0., v_delta=vd, normal_speed_limited=clipped,
            L=0., Fn_hat=0., model_prediction_limited=False, Fn_inward=inward,
            model_ff=0., preload_ff=0., a_n=0., a_T=0., chi=0., gates=np.zeros(6),
            Fff=np.zeros(3), Fparallel=parallel, v_wipe=wipe,
            v_geo=psi*wipe-geo_in*self.n, v_cmd=psi*wipe-vd*self.n,
            a_c=ac, normal_bias_in_m_s=bias, normal_geo_in_m_s=geo_in,
            psi=psi, beta=0., mu=.15, rho=0., contact=self.state['contact'],
            radial_error=r-c['radius_m'], tangent_speed=float(et@vt),
            task_error=float(np.linalg.norm(vt-wipe)), resistance=0.)

    def commit(self, g, applied, *, intervened=False):
        st, c = self.state, self.cfg
        if g['tick'] != st['tick']: raise ValueError('duplicate/skipped native commit')
        f = np.asarray(g['measured_force']); valid = bool(g['valid'] and np.isfinite(f).all())
        was = st['contact']; fn = float(f[2]) if valid else None
        entry = valid and g['delta'] > 0. and fn >= c['contact_enter_N']
        absent = valid and (g['delta'] < -c['separation_tolerance_m'] or fn < c['contact_exit_N'])
        st['entry'] = st['entry']+1 if entry else 0
        st['exit'] = st['exit']+1 if absent else 0
        if not was and st['entry'] >= round(c['contact_entry_s']/c['native_dt_s']): st['contact'] = True
        if was and st['exit'] >= round(c['contact_exit_s']/c['native_dt_s']): st['contact'] = False
        if st['contact'] != was:
            st['switches'] += 1
            st['confirmed_tick'] = g['tick']+1 if st['contact'] else None
        st['tick'] += 1
        return dict(u_beta=False, u_mu=False, transition=st['contact'] != was)


class Logs(previous.CompressedLogs):
    def append(self, row):
        is_baseline = isinstance(ACTIVE, ContactGatedDS)
        row = dict(row, baseline_contact_gated=is_baseline)
        if is_baseline:
            psi, geo, ac, _, _ = geometric_terms(row['gap'], ACTIVE.spec)
            row.update(a_c=ac, normal_geo_in_m_s=geo,
                       normal_bias_in_m_s=row['v_delta']-geo,
                       v_geo=psi*row['v_wipe']-geo*ACTIVE.n,
                       v_cmd=psi*row['v_wipe']-row['v_delta']*ACTIVE.n)
        else:
            # These fields are declared baseline-only, not new-method force gates.
            row.update(a_c=0., normal_geo_in_m_s=0., normal_bias_in_m_s=0.,
                       v_geo=np.zeros(3), v_cmd=np.zeros(3))
        super().append(row)


def contact_initial(c):
    """One common auxiliary fixture, no native integration or restored state."""
    m, data, arm, home, quat, info = BASE_INITIAL(c)
    a = json.loads(PLAN.read_text())['conditional_auxiliary']
    target = np.array(info['target']); target[2] = .15+.009-a['nominal_penetration_m']
    ik = runtime.solve_site_ik(m, 'tcp', target, quat, arm=arm, q_seed=data.qpos.copy(),
        q_pref=home, pos_tol=a['IK_pos_tol_m'], ori_tol=a['IK_ori_tol_rad'],
        null_gain=a['IK_null_gain'], n_restarts=0, rng_seed=27112026)
    if not ik.converged: raise RuntimeError('auxiliary shared IK failed: '+ik.summary())
    data.qpos[:] = ik.q; data.qvel[:] = 0.; runtime.mujoco.mj_forward(m, data)
    info = dict(q=ik.q, qvel=data.qvel.copy(), ik=vars(ik), target=target,
                home=home, quat=quat, auxiliary_contact_initial=True)
    return m, data, arm, home, quat, info


def quick_contact(path):
    """Small closed-row read only, solely the preregistered auxiliary decision."""
    p = path/'native/manifest.json'
    if not p.exists(): return dict(loaded_n=0, longest_loaded_s=0., rows=0)
    man = json.loads(p.read_text()); loaded=[]; gaps=[]
    for ch in man['chunks']:
        with np.load(path/ch['path'], allow_pickle=False) as z:
            loaded.append((z['gap'] < 0.) & (z['Fn_true'] > 0.)); gaps.append(z['gap'])
    mask=np.concatenate(loaded) if loaded else np.zeros(0,bool)
    longest=run=0
    for v in mask:
        run=run+1 if v else 0; longest=max(longest,run)
    return dict(loaded_n=int(mask.sum()), longest_loaded_s=longest*.00025,
                rows=len(mask), final_gap_m=None if not gaps else float(gaps[-1][-1]))


def verify_reused(c):
    plan=json.loads(PLAN.read_text()); old_manifest=ROOT/'docs/rss_stage1_ds_comparison_20261203/FINAL_MANIFEST.json'
    assert runtime.sha(old_manifest)==plan['prior_manifest_sha256']
    frozen=json.loads(old_manifest.read_text())
    for p in frozen['inherited_model_asset_environment_files_verified']:
        assert runtime.sha(ROOT/p['path'])==p['sha256'],p['path']
    old_index=json.loads((ROOT/plan['prior_corrected_new_matrix_index']).read_text())
    refs=[]; expected_init=None;noise=None
    for item in old_index['cells']:
        if '__new_' not in item['id']: continue
        path=Path(item['path']); summary=json.loads((path/'summary.json').read_text())
        assert summary['status']=='COMPLETE' and summary['native_intervals']==96000
        source=path.parent/'SOURCE.json';src=json.loads(source.read_text())
        assert src['config_sha256']==runtime.sha(BASE_CONFIG) if 'config_sha256' in src else True
        for name,h in src['source_files'].items(): assert runtime.sha(ROOT/name)==h,name
        assert json.loads((path.parent/'CONFIG.json').read_text())==c
        scenario=json.loads((path/'SCENARIO.json').read_text()); assert not scenario['events'] and not scenario['freeze_beta']
        plant,mode=item['id'].split('__');factor={'minus30':.7,'matched':1.,'plus30':1.3}[plant]
        assert scenario['k_N_m']==38000.*factor and scenario['c_Ns_m']==40.
        for rec in item['metadata']: assert runtime.sha(rec['path'])==rec['sha256'],rec['path']
        man=json.loads((path/'native/manifest.json').read_text());seen=0
        for ch in man['chunks']:
            f=path/ch['path'];assert f.stat().st_size==ch['bytes'] and runtime.sha(f)==ch['sha256']
            with np.load(f,allow_pickle=False) as z:
                assert np.array_equal(z['tick'],np.arange(seen,seen+ch['rows']))
            seen+=ch['rows']
        assert seen==man['rows']==96000
        ini=json.loads((path/'INITIAL.json').read_text());q={k:ini[k] for k in ['q','qvel','target','home','quat','initial_gap']}
        if expected_init is None: expected_init,noise=q,ini['noise_sha256']
        assert q==expected_init and ini['noise_sha256']==noise
        refs.append(dict(id=plant+'__'+mode,cohort='cold',plant=plant,mode=mode,
            path=str(path),reused=True,status='COMPLETE',source_receipt_sha256=runtime.sha(source),
            native_manifest_sha256=runtime.sha(path/'native/manifest.json')))
    assert len(refs)==9
    return refs,expected_init,noise


def source_receipt():
    paths=[Path(__file__),PLAN,SPEC_PATH,BASE_CONFIG]
    paths += [ROOT/'kuka_table_sim'/n for n in ['rss_stage1_comparison.py','revised_ds_experiment.py','revised_normal_ds.py','scene.py','ik.py','holding.py','ft_sensor.py']]
    paths += [ROOT/'assets'/n for n in ['revised_ds_scene.xml','iiwa14_torque.xml','polishing_tool.xml']]
    return dict(source_commit=subprocess.check_output(['git','rev-parse','HEAD'],cwd=ROOT,text=True).strip(),
        source_files={str(p.relative_to(ROOT)):runtime.sha(p) for p in paths},pid=os.getpid(),
        pid_start=subprocess.check_output(['ps','-p',str(os.getpid()),'-o','lstart='],text=True).strip(),argv=os.sys.argv,
        versions=dict(python=platform.python_version(),numpy=np.__version__,mujoco=runtime.mujoco.__version__))


def main():
    global ACTIVE
    ap=argparse.ArgumentParser(description=__doc__);ap.add_argument('--out',type=Path,required=True);args=ap.parse_args()
    plan=json.loads(PLAN.read_text());c=json.loads(BASE_CONFIG.read_text());spec=json.loads(SPEC_PATH.read_text());out=args.out.resolve()
    assert out==ROOT/plan['output_relative'] and not out.exists(),'Exact new output only'
    assert runtime.sha(BASE_CONFIG)==plan['base_config_sha256'] and runtime.sha(SPEC_PATH)==plan['baseline_spec_sha256']
    assert shutil.disk_usage(ROOT).free>=plan['storage']['forecast_max_new_bytes']+plan['storage']['minimum_free_bytes'],'HOLD_STORAGE'
    refs,initial,noise=verify_reused(c)
    out.mkdir(parents=True);runtime.write(out/'SOURCE.json',source_receipt());runtime.write(out/'CONFIG.json',c)
    runtime.write(out/'BASELINE_SPEC.json',spec);runtime.write(out/'PLAN.json',plan);runtime.write(out/'REUSE.json',refs)
    cells=[];started=time.time();aux_initial=None
    saved=(runtime.RevisedDS,runtime.Logs,runtime.initial,previous.ACTIVE,previous.PLAN)
    previous.PLAN=PLAN;runtime.Logs=Logs
    def run_cell(plant,mode,cohort):
        global ACTIVE
        gain={'new_0':0.,'new_50':.5,'new_100':1.}.get(mode)
        def factory(cfg,**ignored):
            global ACTIVE
            ACTIVE=ContactGatedDS(cfg,spec) if gain is None else previous.GainDS(cfg,gain)
            previous.ACTIVE=ACTIVE
            return ACTIVE
        runtime.RevisedDS=factory;runtime.initial=BASE_INITIAL if cohort=='cold' else contact_initial
        ident=cohort+'__'+plant+'__'+mode;path=out/ident;factor={'minus30':.7,'matched':1.,'plus30':1.3}[plant]
        scenario=dict(id=ident,k_N_m=38000.*factor,c_Ns_m=40.,freeze_beta=False,events=[])
        runtime.write(out/'STATUS.json',dict(state='RUNNING',pid=os.getpid(),current=ident,elapsed_wall_s=time.time()-started))
        print('START',ident,flush=True);result=runtime.run_one(c,scenario,path)
        ini=json.loads((path/'INITIAL.json').read_text()) if (path/'INITIAL.json').exists() else None
        if ini is not None:
            q={k:ini[k] for k in initial}
            if cohort=='cold': assert q==initial
            assert ini['noise_sha256']==noise
        cell=dict(result,cohort=cohort,plant=plant,mode=mode,path=str(path),reused=False)
        cell['contact_check']=quick_contact(path);cells.append(cell)
        runtime.write(out/'RESULTS.json',cells)
        print('CLOSED',ident,result['status'],result['native_intervals'],json.dumps(cell['contact_check']),flush=True)
        return q if ini is not None else None
    try:
        for p in ['minus30','matched','plus30']:run_cell(p,'contact_gated_open','cold')
        cells.extend(refs);runtime.write(out/'RESULTS.json',cells)
        trigger=any(x['contact_check']['longest_loaded_s']<.5 or x['status']!='COMPLETE' for x in cells if not x.get('reused'))
        runtime.write(out/'AUXILIARY_DECISION.json',dict(triggered=trigger,criterion=plan['conditional_auxiliary']['trigger'],cold_baseline_checks=[x for x in cells if x['mode']=='contact_gated_open']))
        if trigger:
            print('AUXILIARY_SHARED_CONTACT_FIXTURE_TRIGGERED',flush=True)
            for p in ['minus30','matched','plus30']:
                for mode in plan['modes']:
                    q=run_cell(p,mode,'contact_initial')
                    if q is not None:
                        if aux_initial is None:aux_initial=q
                        assert q==aux_initial,'Auxiliary common physical initial mismatch'
    finally:
        runtime.RevisedDS,runtime.Logs,runtime.initial,previous.ACTIVE,previous.PLAN=saved
    runtime.write(out/'STATUS.json',dict(state='CLOSED',cells=cells,auxiliary_triggered=trigger,
        elapsed_wall_s=time.time()-started,new_cases=sum(not x.get('reused') for x in cells),
        all_runtime_complete=all(x['status']=='COMPLETE' for x in cells),QP_calls=0,Brake_calls=0,tank_events=0,
        free_bytes=shutil.disk_usage(ROOT).free))
    print('CAMPAIGN_CLOSED',len(cells),'cells','auxiliary',trigger,flush=True)


if __name__=='__main__': main()
