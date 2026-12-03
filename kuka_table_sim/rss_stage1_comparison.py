"""Twelve-cell DS comparison. Nine new cold runs; three verified reused runs.

Historical translational code is called, not reconstructed from RevisedDS.
The existing R2 MuJoCo loop/plant/torque guards are reused unchanged. Only its
controller factory and compressed logger are bound privately for one worker.
"""
from __future__ import annotations
import argparse
import hashlib
import json
import os
from pathlib import Path
import platform
import shutil
import subprocess
import time
from types import SimpleNamespace
import numpy as np

from . import revised_ds_experiment as runtime
from .revised_normal_ds import RevisedDS, S
from .rss_legacy_ds import ds_nominal, ds_direct_track, ds_equal_translation

ROOT = Path(__file__).resolve().parents[1]
DOC = ROOT / 'docs/rss_stage1_ds_comparison_20261203'
CONFIG = ROOT / 'configs/revised_ds_20261203.json'
PLAN = DOC / 'PRE_RUN_PLAN.json'
ACTIVE = None


class GainDS(RevisedDS):
    def __init__(self, cfg, gain):
        super().__init__(cfg)
        if gain not in (0., .5, 1.):
            raise ValueError('only preregistered FF coefficients')
        self.gain = gain

    def query(self, g):
        f = super().query(g)
        # The .5 branch is byte-identical to the previous R2 implementation.
        if self.gain != .5:
            ff = (2. * self.gain) * f['Fff']
            f['Fparallel'] = f['Fparallel'] - f['Fff'] + ff
            f['Fff'] = ff
        return f


class LegacyOpenLoop(RevisedDS):
    """Historical control output; inherited commit is a disconnected monitor.

    Contact/rotation permission and shadow mu share the same causal FT detector
    as all other arms. Beta is frozen only in this unused monitoring state;
    neither its delta_c nor its model/ref ever enters the legacy wrench.
    """
    def __init__(self, cfg):
        super().__init__(cfg, freeze_beta=True)
        self.gain = -1.
        self.legacy_calls = 0
        p = dict(center_m=[*cfg['centre_xy_m'], .159], radius_m=cfg['radius_m'],
                 speed_m_s=cfg['speed_m_s'], radial_gain_s=cfg['radial_gain_s'],
                 d_tangent_Ns_m=400., d_radial_Ns_m=400., K_delta_N_m=1000.,
                 B_normal_Ns_m=400., target_force_N=10.,
                 delta_ref_m=10./cfg['km_N_m'], admission_time_s=-1., handoff_s=.3)
        self.old = SimpleNamespace(ds_parameters=p, normal=np.array([0., 0., 1.]),
                                   phase='slide', normal_traj=None, z_surface=.159,
                                   tcp=0, f_n=0., contact_model_stable=False)
        ds_direct_track.configure(self.old)
        ds_equal_translation.configure(self.old, 400.)
        self.applied_legacy_blend = 0.

    def query(self, g):
        c, st, old = self.cfg, self.state, self.old
        old.f_n = float(g['measured_force'][2])
        old.contact_model_stable = st['contact']
        # Runtime geometry only. No shadow beta/delta_c/model/plant truth input.
        data = SimpleNamespace(time=g['tick']*self.h,
                               site_xpos=np.asarray([g['x']]))
        wrench = ds_nominal.nominal_wrench(old, data, np.zeros(6), g['v'], np.zeros(3))
        self.legacy_calls += 1
        if not old.ds_active or old.ds_weight != 1.:
            raise RuntimeError('historical DS branch did not actually execute')
        self.applied_legacy_blend = old.ds_normal_weight
        wipe = old.ds_field_m_s.copy()
        v = np.asarray(g['v']); vt = v.copy(); vt[2] = 0.
        r = np.linalg.norm(np.asarray(g['x'])[:2]-c['centre_xy_m'])
        er = np.r_[(np.asarray(g['x'])[:2]-c['centre_xy_m'])/r, 0.]
        delta, dd = float(g['delta']), float(g['delta_dot'])
        # Model below is a labeled diagnostic only, never part of this wrench.
        L = c['km_N_m']*max(delta, 0.)+c['cm_Ns_m']*dd
        parallel = wrench[:3].copy(); parallel[2] = 0.
        un = -float(wrench[2])
        return dict(Fref=10., delta_star=old.ds_parameters['delta_ref_m'],
                    target_depth_limited=False, delta_c=old.ds_parameters['delta_ref_m'],
                    v_delta=old.ds_acquisition_speed_m_s, normal_speed_limited=False,
                    L=L, Fn_hat=float(np.clip(L, 0., c['model_Fmax_N'])),
                    model_prediction_limited=False, Fn_inward=un,
                    model_ff=0., preload_ff=10.*old.ds_normal_weight,
                    a_n=0., a_T=0., chi=0., gates=np.zeros(6), Fff=np.zeros(3),
                    Fparallel=parallel, v_wipe=wipe,
                    v_geo=wipe-old.ds_acquisition_speed_m_s*self.n,
                    psi=1., beta=0., mu=st['mu'], rho=st['rho'], contact=st['contact'],
                    radial_error=r-c['radius_m'], tangent_speed=float(np.cross(self.n, er)@vt),
                    task_error=float(np.linalg.norm(vt-wipe)), resistance=0.)


class CompressedLogs:
    """All original native fields, lossless NPZ; omit duplicate dense CSV."""
    def __init__(self, out):
        self.out, self.rows, self.parts, self.count = out, [], [], 0

    def append(self, row):
        row = dict(row, ff_coefficient=ACTIVE.gain,
                   legacy_function_calls=getattr(ACTIVE, 'legacy_calls', 0),
                   legacy_normal_blend=getattr(ACTIVE, 'applied_legacy_blend', 0.))
        self.rows.append(row); self.count += 1
        if len(self.rows) >= 4000:
            self.flush()

    def flush(self):
        if not self.rows:
            return
        plan = json.loads(PLAN.read_text())
        if shutil.disk_usage(ROOT).free < plan['storage']['minimum_free_bytes']:
            raise RuntimeError('HOLD_STORAGE: no deletion or reserve waiver')
        p = self.out/'native'/f'chunk_{len(self.parts):06d}.npz'
        np.savez_compressed(p, **{k: np.asarray([r[k] for r in self.rows])
                                 for k in self.rows[0]})
        self.parts.append(dict(path=str(p.relative_to(self.out)), rows=len(self.rows),
                               bytes=p.stat().st_size, sha256=runtime.sha(p)))
        self.rows = []
        runtime.write(self.out/'native/manifest.json', dict(rows=self.count, chunks=self.parts))

    def close(self):
        self.flush()


def verify_reuse(cfg):
    plan = json.loads(PLAN.read_text()); spec = plan['reuse_new_50']
    old = ROOT/spec['source_root']
    if json.loads((old/'CONFIG.json').read_text()) != cfg:
        raise ValueError('reuse configuration mismatch')
    src = json.loads((old/'SOURCE.json').read_text())
    for name, h in src['source_files'].items():
        if runtime.sha(ROOT/name) != h:
            raise ValueError('reuse source mismatch: '+name)
    refs, initial, noise = {}, None, None
    for plant, name in spec['cases'].items():
        path = old/name; s = json.loads((path/'SCENARIO.json').read_text())
        summary = json.loads((path/'summary.json').read_text())
        if (summary['status'] != 'COMPLETE' or summary['native_intervals'] != 96000
                or s['events'] or s['freeze_beta']):
            raise ValueError('reuse status/scenario mismatch')
        factor = {'minus30': .7, 'matched': 1., 'plus30': 1.3}[plant]
        if s['k_N_m'] != cfg['km_N_m']*factor or s['c_Ns_m'] != cfg['cm_Ns_m']:
            raise ValueError('reuse plant mismatch')
        m = json.loads((path/'native/manifest.json').read_text()); seen = 0
        keys = None
        for chunk in m['chunks']:
            f = path/chunk['path']
            if f.stat().st_size != chunk['bytes'] or runtime.sha(f) != chunk['sha256']:
                raise ValueError('reuse raw bytes/hash mismatch')
            with np.load(f, allow_pickle=False) as z:
                if keys is None: keys = set(z.files)
                if set(z.files) != keys or not np.array_equal(z['tick'], np.arange(seen, seen+chunk['rows'])):
                    raise ValueError('reuse native schema/ticks mismatch')
                if not np.array_equal(z['time'], z['tick']*.00025):
                    raise ValueError('reuse clock mismatch')
            seen += chunk['rows']
        if seen != 96000 or m['rows'] != seen:
            raise ValueError('reuse incomplete native envelope')
        q = json.loads((path/'INITIAL.json').read_text())
        physical = {k: q[k] for k in ['q', 'qvel', 'target', 'home', 'quat', 'initial_gap']}
        if initial is None: initial, noise = physical, q['noise_sha256']
        if physical != initial or q['noise_sha256'] != noise:
            raise ValueError('reuse cold/noise mismatch')
        refs[plant] = dict(path=str(path), reused=True, native_rows=seen,
                           initial_sha256=runtime.sha(path/'INITIAL.json'),
                           native_manifest_sha256=runtime.sha(path/'native/manifest.json'),
                           source_sha256=runtime.sha(old/'SOURCE.json'))
    return refs, initial, noise


def source_receipt():
    files = [Path(__file__), CONFIG, PLAN,
             ROOT/'docs/rss_stage1_ds_comparison_20261203/BASELINE_PROVENANCE.json']
    files += list((ROOT/'kuka_table_sim/rss_legacy_ds').glob('*.py'))
    files += [ROOT/'kuka_table_sim'/p for p in ['revised_ds_experiment.py',
              'revised_normal_ds.py', 'force_control.py', 'ft_sensor.py', 'holding.py',
              'scene.py', 'ik.py']]
    files += [ROOT/'assets'/p for p in ['revised_ds_scene.xml', 'iiwa14_torque.xml', 'polishing_tool.xml']]
    return dict(source_commit=subprocess.check_output(['git', 'rev-parse', 'HEAD'], cwd=ROOT, text=True).strip(),
                source_files={str(p.relative_to(ROOT)): runtime.sha(p) for p in files},
                versions=dict(python=platform.python_version(), numpy=np.__version__,
                              mujoco=runtime.mujoco.__version__), argv=os.sys.argv,
                pid=os.getpid(), pid_start=subprocess.check_output(['ps', '-p', str(os.getpid()), '-o', 'lstart='], text=True).strip())


def main():
    global ACTIVE
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument('--out', type=Path, required=True)
    args = ap.parse_args(); out = args.out.resolve()
    plan = json.loads(PLAN.read_text()); cfg = json.loads(CONFIG.read_text())
    if out != ROOT/plan['new_output'] or out.exists():
        raise ValueError('exact fresh output required; no attempt02/resume')
    if runtime.sha(CONFIG) != plan['configuration_sha256']:
        raise ValueError('configuration drift')
    free = shutil.disk_usage(ROOT).free
    if free < plan['storage']['new_forecast_upper_bytes']+plan['storage']['minimum_free_bytes']:
        raise RuntimeError('HOLD_STORAGE: forecast does not fit')
    refs, expected_init, expected_noise = verify_reuse(cfg)
    out.mkdir(parents=True, exist_ok=False)
    runtime.write(out/'SOURCE.json', source_receipt())
    runtime.write(out/'CONFIG.json', cfg); runtime.write(out/'PLAN.json', plan)
    runtime.write(out/'REUSE.json', refs)
    cells = []
    for plant in ['minus30', 'matched', 'plus30']:
        for mode in plan['modes']:
            cells.append(dict(id=plant+'__'+mode, plant=plant, mode=mode))
    results = []; aborted = False; started = time.time()
    old_factory, old_logs = runtime.RevisedDS, runtime.Logs
    try:
        runtime.Logs = CompressedLogs
        for cell in cells:
            if aborted:
                results.append(dict(**cell, status='NOT_RUN')); continue
            if cell['mode'] == 'new_50':
                results.append(dict(**cell, status='COMPLETE', **refs[cell['plant']]))
                runtime.write(out/'RESULTS.json', results); continue
            gain = {'new_0': 0., 'new_100': 1.}.get(cell['mode'])
            def factory(c, **unused):
                global ACTIVE
                ACTIVE = LegacyOpenLoop(c) if gain is None else GainDS(c, gain)
                return ACTIVE
            runtime.RevisedDS = factory
            factor = {'minus30': .7, 'matched': 1., 'plus30': 1.3}[cell['plant']]
            scenario = dict(id=cell['id'], k_N_m=cfg['km_N_m']*factor,
                            c_Ns_m=cfg['cm_Ns_m'], freeze_beta=False, events=[])
            path = out/cell['id']
            runtime.write(out/'STATUS.json', dict(state='RUNNING', current=cell,
                pid=os.getpid(), elapsed_wall_s=time.time()-started,
                completed_cells=len(results), free_bytes=shutil.disk_usage(ROOT).free))
            print('START', cell['id'], flush=True)
            result = runtime.run_one(cfg, scenario, path)
            try:
                init = json.loads((path/'INITIAL.json').read_text())
                actual_init = {k: init[k] for k in expected_init}
                if actual_init != expected_init or init['noise_sha256'] != expected_noise:
                    raise ValueError('new cold physical/noise state differs from reused reference')
                if isinstance(ACTIVE, LegacyOpenLoop) and ACTIVE.legacy_calls != result['native_intervals']:
                    raise ValueError('actual historical call count mismatch')
            except Exception as exc:
                runtime.write(path/'ADAPTER_FAILURE.json', dict(reason=str(exc)))
                result['status'] = 'FAILED_INTEGRITY'
            results.append({**cell, 'path': str(path), 'reused': False, **result})
            runtime.write(out/'RESULTS.json', results)
            print('CLOSED', cell['id'], result['status'], result['native_intervals'],
                  'wall', round(result['wall_s'], 2), flush=True)
            aborted = result['status'] != 'COMPLETE'
    finally:
        runtime.RevisedDS, runtime.Logs = old_factory, old_logs
    runtime.write(out/'STATUS.json', dict(state='FAILED' if aborted else 'COMPLETE',
        results=results, elapsed_wall_s=time.time()-started,
        new_constructed_cases=sum(not r.get('reused', False) and r['status'] != 'NOT_RUN' for r in results),
        free_bytes=shutil.disk_usage(ROOT).free, QP_calls=0, Brake_calls=0, tank_events=0))
    print('CAMPAIGN_CLOSED', 'FAILED' if aborted else 'COMPLETE', flush=True)
    if aborted: raise SystemExit(1)


if __name__ == '__main__':
    main()
