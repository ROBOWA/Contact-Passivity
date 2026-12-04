"""Normal-force tracking study: one parameterized closed loop for the sphere wiping task.

Branch research/normal-force-tracking-20261204.  Methods (all at D_n = D_t = 150 Ns/m):

  amanhoud           original RSS2019 constant-force modulation with its tank (baseline)
  amanhoud_mirror50  amanhoud plus the same 50% measured-drag tangential feedforward as ours
  ours               contact-model DS + online bias estimator (Revised50).  ``ff_eval`` selects
                     where the contact model is evaluated for the normal feedforward:
                       'measured'  : phi(delta, delta_dot)        (archived law, paper eq. 2)
                       'reference' : phi(delta_c, delta_c_dot)    (proposed)
                     ``ff_gamma`` (optional) blends them: (1-g)*reference + g*measured.

The loop is copied operation-for-operation from sphere_common_hz.run_case and
sphere_amanhoud_mirror50.run_case (1 kHz physics, 500 Hz DS/torque, previous FT packet), so the
nominal condition reproduces the archived trajectories exactly (checked by nf_validate).
New: the physical plant (k_s, c_s, mu) is separate from the controller's contact model (k_m, c_m);
target force/speed, noise, control rate and human point forces on link6 are condition fields.

    python -m kuka_table_sim.nf_runner --condition c.json --out DIR
    python -m kuka_table_sim.nf_runner --grid grid.json --out DIR --jobs 6
"""
from __future__ import annotations
import argparse, copy, json, math, os, sys, time, traceback
from pathlib import Path
import numpy as np

os.environ.setdefault('OPENBLAS_NUM_THREADS', '1'); os.environ.setdefault('OMP_NUM_THREADS', '1')
import mujoco  # noqa: E402
from . import sphere_common_hz as hz  # noqa: E402
from .sphere_common_hz import sw, limit_at_control, FTSensor  # noqa: E402
from .revised_normal_ds import S  # noqa: E402
from .revised_ds_experiment import force_schedule  # noqa: E402

ROOT = sw.ROOT
CFG_DIR = ROOT / 'configs/normal_force_tracking_20261204'
BASE_CONFIG = ROOT / 'configs/sphere_revised50_D150_v12p5_20261203.json'
METHODS = ('amanhoud', 'amanhoud_mirror50', 'ours')

DEFAULT_CONDITION = dict(
    method='ours', ff_eval='measured', ff_gamma=None,
    plant_k_N_m=38000., plant_c_Ns_m=40., mu_plant=0.15,
    model_k_N_m=38000., model_c_Ns_m=40.,
    target_force_N=10., speed_m_s=0.0125,
    noise_sigma_N=0.01, noise_seed=3122026,
    duration_s=60., control_period_ticks=2,
    human_events=[], steady_window_s=[10., 60.],
    log_decimate=1, tag='', freeze_beta=False, ctrl_overrides={},
    robot=None,    # None (archived ideal arm) or dict(armature=[7], frictionloss=[7], damping=[7]); unknown to controllers except armature via M
    surface=None,  # None or dict(offset_m, wave_amp_m, wave_len_m): true surface height error unknown to controllers
)


# --------------------------------------------------------------------------- controller
class OursDS(hz.ControlClockDS):
    """SphereRevisedDS.query with (i) the 10 N task constants scaled by target/10 (bit-identical at
    10 N), (ii) a selectable evaluation point for the contact-model feedforward."""

    def __init__(self, c, ff_eval='measured', ff_gamma=None):
        super().__init__(c)
        if ff_eval not in ('measured', 'reference', 'target'):  # 'target': teammate's a_n*F_ref (track/compliance 1e7b087)
            raise ValueError(ff_eval)
        self.ff_eval = ff_eval; self.ff_gamma = ff_gamma
        self.scale = float(c['target_force_N']) / 10.
        self.delta_c_rate = 0.

    def reference(self):
        st = self.state; Ft = float(self.cfg['target_force_N'])
        return 2. + (Ft - 2.) * S(st['ramp_age'] / self.cfg['force_ramp_s']) if st['contact'] else 2.

    def commit(self, g, applied, *, intervened=False):
        before = self.state['delta_c']
        out = super().commit(g, applied, intervened=intervened)
        self.delta_c_rate = (self.state['delta_c'] - before) / self.h
        return out

    def query(self, g):
        self.n = np.asarray(g['normal']).copy()
        c, st, n = self.cfg, self.state, self.n
        sc = self.scale
        v = np.asarray(g['v']); delta = float(g['delta']); dd = float(g['delta_dot'])
        radial = np.asarray(g['point'])[:2] - np.array(c['centre_xy_m']); r = float(np.linalg.norm(radial))
        if not np.isfinite(r) or r < c['radial_domain_min_m']:
            raise ValueError('undefined radial direction')
        er = g['meridian']; et = g['azimuth']
        wipe = g['lift_scale'] * (c['speed_m_s'] * et - c['radial_gain_s'] * (r - c['radius_m']) * er)
        wn = float(np.linalg.norm(wipe)); ell = wipe / wn if wn > 0 else np.zeros(3)
        psi = math.sin(math.pi / 2 * (1 - math.tanh(max(-delta, 0.) / c['approach_La_m'])))
        vd_raw = c['penetration_gain_s'] * (st['delta_c'] - delta)
        vd = float(np.clip(vd_raw, -c['normal_speed_out_m_s'], c['normal_speed_in_m_s']))
        Fmax = c['model_Fmax_N'] * sc
        L = c['km_N_m'] * max(delta, 0.) + c['cm_Ns_m'] * dd + st['beta']
        hat = float(np.clip(L, 0., Fmax))
        Lref = c['km_N_m'] * st['delta_c'] + c['cm_Ns_m'] * self.delta_c_rate + st['beta']
        hat_ref = float(np.clip(Lref, 0., Fmax))
        an = st['rho'] * S(max(delta, 0.) / c['blend_depth_m'])
        if self.ff_gamma is not None:
            gm = float(self.ff_gamma); used = (1. - gm) * hat_ref + gm * hat
        elif self.ff_eval == 'target':
            used = self.reference()  # current force reference itself, no model evaluation
        else:
            used = hat if self.ff_eval == 'measured' else hat_ref
        model_ff = an * used
        preload = (1 - an) * psi * 2.
        inward = c['d_normal_Ns_m'] * (vd - dd) + preload + model_ff
        measured = np.asarray(g['measured_force']); fn = float(n @ measured); vt = v - n * (n @ v)
        speed = float(np.linalg.norm(vt))
        chi = S(float(ell @ vt) / speed) if speed > 0 and wn > 0 else 0.
        gates = np.array([S(max(delta, 0.) / c['blend_depth_m']), S((fn - 5. * sc) / (3. * sc)),
                          1 - S((fn - 13. * sc) / (2. * sc)), S(speed / .002), 1 - S((speed - .04) / .04),
                          1 - S((abs(r - c['radius_m']) - .005) / .020)])
        aT = st['rho'] * float(np.prod(gates))
        resistance = max(-float(ell @ (measured - n * fn)), 0.)
        ff = .5 * aT * chi * resistance * ell
        parallel = c['d_tangent_Ns_m'] * (psi * wipe - vt) + ff
        Fref = self.reference()
        raw_star = (Fref - st['beta']) / c['km_N_m'] if st['contact'] else 2. / c['km_N_m']
        star = float(np.clip(raw_star, 0., c['max_target_depth_m']))
        return dict(Fref=Fref, delta_star=star, delta_c=st['delta_c'], v_delta=vd, L=L, Fn_hat=hat,
                    Fn_hat_ref=hat_ref, Fn_inward=inward, model_ff=model_ff, preload_ff=preload, a_n=an,
                    a_T=aT, chi=chi, gates=gates, Fff=ff, Fparallel=parallel, v_wipe=wipe, psi=psi,
                    beta=st['beta'], mu=st['mu'], rho=st['rho'], contact=st['contact'])


class MirrorFF:
    """Exact copy of sphere_amanhoud_mirror50.MirrorFF using OursDS (only Fff is consumed)."""

    def __init__(self, c):
        self.core = OursDS(c); self.previous = None; self.commits = 0

    def advance(self, g, packet, measured, intervened=False):
        if packet is not None:
            self.core.n = packet['normal'].copy()
            completed = {**packet, 'tick': self.core.state['tick'], 'measured_force': measured.copy(), 'valid': True}
            self.core.commit(completed, self.previous, intervened=intervened)
            self.commits += 1
        q = self.core.query(g)
        self.previous = q
        return q


# --------------------------------------------------------------------------- configuration
def resolve(condition):
    cond = copy.deepcopy(DEFAULT_CONDITION); cond.update(condition or {})
    if cond['method'] not in METHODS:
        raise ValueError(cond['method'])
    base = json.loads(BASE_CONFIG.read_text())
    base.update(speed_m_s=float(cond['speed_m_s']), noise_sigma_N=float(cond['noise_sigma_N']),
                noise_seed=int(cond['noise_seed']), mu_plant=float(cond['mu_plant']),
                duration_s=float(cond['duration_s']), target_force_N=float(cond['target_force_N']),
                control_dt_s=0.001 * int(cond['control_period_ticks']))
    plant_c = copy.deepcopy(base); plant_c.update(km_N_m=float(cond['plant_k_N_m']), cm_Ns_m=float(cond['plant_c_Ns_m']))
    ctrl_c = copy.deepcopy(base); ctrl_c.update(km_N_m=float(cond['model_k_N_m']), cm_Ns_m=float(cond['model_c_Ns_m']))
    ctrl_c.update(method=cond['method'], outer_rate_hz=1000 // int(cond['control_period_ticks']),
                  inner_rate_hz=1000 // int(cond['control_period_ticks']), physics_rate_hz=1000)
    if cond['method'].startswith('amanhoud'):
        ctrl_c.update(d_normal_Ns_m=150., d_tangent_Ns_m=150., force_distance_m=.05, force_threshold_N=3.,
                      precontact_force_N=3., desired_force_N=float(cond['target_force_N']), tank_cap_J=60.,
                      tank_transition_J=6., tank_enabled=True)
    else:
        ctrl_c.update(tank_enabled=False)
    for key, val in (cond['ctrl_overrides'] or {}).items():  # diagnostic-only controller overrides
        if key in ('d_normal_Ns_m', 'd_tangent_Ns_m') or key not in ctrl_c:
            raise ValueError('override not allowed: ' + key)
        ctrl_c[key] = val
    if ctrl_c['d_normal_Ns_m'] != 150. or ctrl_c['d_tangent_Ns_m'] != 150.:
        raise ValueError('all methods must run at D_n = D_t = 150')
    return cond, base, plant_c, ctrl_c


# --------------------------------------------------------------------------- run
def run(condition, out=None):
    cond, base, plant_c, c = resolve(condition)
    common = json.loads((CFG_DIR / 'COMMON_INITIAL.json').read_text())
    h = 0.001; P = int(cond['control_period_ticks']); dt = h * P; N = round(cond['duration_s'] / h)
    author = cond['method'].startswith('amanhoud'); mirror_on = cond['method'] == 'amanhoud_mirror50'
    events = cond['human_events']; Ft = float(cond['target_force_N'])
    m, d, arm, home = sw.fresh_robot(c, np.array(common['q'])); plant = sw.SpherePlant(m, plant_c); sensor = FTSensor(m)
    if cond['robot']:
        for key in ('armature', 'frictionloss', 'damping'):
            getattr(m, 'dof_' + key)[arm.dof_adr] = np.asarray(cond['robot'].get(key, [0.] * 7), float)
        mujoco.mj_forward(m, d)
    srf = cond['surface'] or {}
    s_off = float(srf.get('offset_m', 0.)); s_amp = float(srf.get('wave_amp_m', 0.)); s_len = float(srf.get('wave_len_m', 1.))
    centre = np.array(c['centre_xy_m']); Rc = float(c['radius_m'])

    def true_geometry(gg):
        # True surface = controller's sphere shifted along the normal by h(arc position); slope ignored (< 1 deg).
        if not srf:
            return gg, 0.
        xy = gg['point'][:2] - centre; phi = math.atan2(xy[1], xy[0]); arg = 2 * math.pi * Rc * phi / s_len
        r2 = float(xy @ xy); phidot = float(xy[0] * gg['slip'][1] - xy[1] * gg['slip'][0]) / r2
        hh = s_off + s_amp * math.sin(arg); hdot = s_amp * math.cos(arg) * 2 * math.pi * Rc / s_len * phidot
        gt = dict(gg); gt['delta'] = gg['delta'] + hh; gt['delta_dot'] = gg['delta_dot'] + hdot; gt['gap'] = -gt['delta']
        return gt, hh
    hbody = m.body(c['human_body']).id; hlocal = np.array(c['human_local_m'])
    ctl = sw.SphereAmanhoud(c) if author else OursDS(c, cond['ff_eval'], cond['ff_gamma'])
    if not author:
        ctl.freeze_beta = bool(cond['freeze_beta'])
    mirror = MirrorFF(c) if mirror_on else None
    noise = np.random.Generator(np.random.PCG64(c['noise_seed'])).normal(size=(N, 3)) * c['noise_sigma_N']
    names = ['Fn_true', 'Fn_meas', 'gap', 'delta_dot', 'speed', 'radial', 'px', 'py', 'inward', 'model_ff',
             'delta_c', 'beta', 'contact_ctl', 'slew', 'amp', 'Fh', 'hx', 'hy', 'hz', 'Fff', 'Fn_true_end',
             'gap_end', 'pex', 'pey', 'ori_err_deg', 'surface_h']
    L = {k: np.zeros(N) for k in names}
    previous = d.qfrc_bias.copy(); measured = np.zeros(3); last_fn = 0.; packet_g = None; held = None
    amp = slew = False; mirror_held = None; warnings = np.array(d.warning.number).copy()
    failure = None; start = time.monotonic(); k = -1; inward = 0.
    try:
        for k in range(N):
            mujoco.mj_forward(m, d); g = plant.geometry(d); gtrue, hsurf = true_geometry(g); Fn, F = plant.sample(gtrue)
            sw.rt.physical(m, d, g, Fn, c, arm, normal_force_record_only=True)
            o = sw.orientation_reference(g['rotation'], g['normal'], g['gap'], c)
            due = k % P == 0
            if due:
                if not author and packet_g is not None:
                    ctl.n = packet_g['normal'].copy()
                    completed = {**packet_g, 'tick': ctl.state['tick'], 'measured_force': measured.copy(), 'valid': True}
                    ctl.commit(completed, held, intervened=amp or slew)
                g.update(tick=k // P, measured_force=measured.copy(), valid=k > 0)
                held = ctl.decision(k, g, last_fn) if author else ctl.query(g)
                if mirror_on:
                    mirror_held = mirror.advance(g, packet_g, measured, (amp or slew) if k else False)
                qd = o['qd'].copy()
                if author:
                    Fc = c['d_normal_Ns_m'] * (held['vd'] - g['v']); parallel = g['P'] @ Fc; inward = -float(g['normal'] @ Fc)
                    if mirror_on:
                        ff = mirror_held['Fff']
                        if abs(float(ff @ g['normal'])) > 1e-10:
                            raise ValueError('FF is not surface tangent')
                        parallel = g['P'] @ Fc + ff
                else:
                    parallel = held['Fparallel']; inward = held['Fn_inward']
                raw, parts = sw.torque(m, d, g, parallel, inward, qd, c, home)
                command, amp, slew = limit_at_control(raw, previous, arm.torque_limit, c['slew_Nm_s'], dt)
                previous = command.copy()
            plant.apply(d, g, F)
            hp = d.xpos[hbody] + d.xmat[hbody].reshape(3, 3) @ hlocal
            fh, _ = force_schedule(k * h, events) if events else (np.zeros(3), 0)
            if events:
                d.xfrc_applied[hbody, :3] += fh
                d.xfrc_applied[hbody, 3:] += np.cross(hp - d.xipos[hbody], fh)
            d.ctrl[:] = command
            mujoco.mj_step(m, d)
            packet = sensor.sample(d, k * h); corrected = packet.corrected.copy(); measured = corrected + noise[k]
            last_fn = float(measured @ g['normal'])
            if np.max(abs(corrected - F)) > 1e-6:
                raise RuntimeError('FT provenance mismatch')
            packet_g = g
            if np.any(np.array(d.warning.number) != warnings):
                raise RuntimeError('MuJoCo solver warning')
            mujoco.mj_kinematics(m, d); mujoco.mj_comPos(m, d); mujoco.mj_collision(m, d)
            end = plant.geometry(d); end, _ = true_geometry(end); Fn_end, _ = plant.sample(end)
            sw.rt.physical(m, d, end, Fn_end, c, arm, normal_force_record_only=True)
            xy = g['point'][:2] - np.array(c['centre_xy_m']); r = float(np.linalg.norm(xy))
            az = np.array([-xy[1] / r, xy[0] / r, 0.])
            row = dict(Fn_true=Fn, Fn_meas=last_fn, gap=gtrue['gap'], delta_dot=gtrue['delta_dot'], surface_h=hsurf,
                       speed=float(g['contact_velocity'] @ az), radial=r - c['radius_m'], px=xy[0], py=xy[1],
                       inward=inward, model_ff=0. if author else held['model_ff'],
                       delta_c=0. if author else held['delta_c'], beta=0. if author else held['beta'],
                       contact_ctl=float(held['paper_mode'] == 2 if author else held['contact']), slew=float(slew), amp=float(amp),
                       Fh=float(np.linalg.norm(fh)), hx=hp[0], hy=hp[1], hz=hp[2],
                       Fff=float(np.linalg.norm(mirror_held['Fff'] if mirror_on else (0. if author else held['Fff']))),
                       Fn_true_end=Fn_end, gap_end=end['gap'], pex=end['point'][0] - c['centre_xy_m'][0],
                       pey=end['point'][1] - c['centre_xy_m'][1], ori_err_deg=o['axis_error_deg'])
            for key, val in row.items():
                L[key][k] = val
    except Exception as e:  # noqa: BLE001 -- recorded, never retried
        failure = dict(reason=str(e), type=type(e).__name__, tick=k, traceback=traceback.format_exc())
    n_ok = k + 1 if failure is None else k
    result = dict(condition=cond, status='COMPLETE' if failure is None else 'FAILED', ticks=n_ok, failure=failure,
                  wall_s=time.monotonic() - start)
    arrays = {key: v[:max(n_ok, 0)] for key, v in L.items()}
    result['metrics'] = metrics(arrays, cond, c) if failure is None else None
    if out is not None:
        out = Path(out); out.mkdir(parents=True, exist_ok=False)
        dec = int(cond['log_decimate'])
        np.savez_compressed(out / 'trace.npz', time=(np.arange(len(arrays['Fn_true'])) * h)[::dec].astype(np.float32),
                            **{key: v[::dec].astype(np.float32) for key, v in arrays.items()})
        (out / 'result.json').write_text(json.dumps(sw.rt.safe(result), indent=1) + '\n')
    result['arrays'] = arrays
    return result


# --------------------------------------------------------------------------- metrics
def _settle_time(t, F, target, t0, band=0.5, hold=0.5):
    """First time >= t0 after which |F-target|<band holds continuously for `hold` seconds."""
    ok = np.abs(F - target) < band; idx = np.where(t >= t0)[0]
    need = int(round(hold / (t[1] - t[0]))); run_ = 0
    for i in idx:
        run_ = run_ + 1 if ok[i] else 0
        if run_ >= need:
            return float(t[i - need + 1])
    return None


def metrics(a, cond, c):
    h = 0.001; n = len(a['Fn_true']); t = np.arange(n) * h; Ft = float(cond['target_force_N'])
    vref = float(cond['speed_m_s']) * 1000.
    t0, t1 = cond['steady_window_s']; w = (t >= t0) & (t < t1)
    loaded = (a['gap'] < 0) & (a['Fn_true'] > 0)
    both = loaded & (a['gap_end'] < 0) & (a['Fn_true_end'] > 0)
    e = a['Fn_true'][w] - Ft; sp = a['speed'][w] * 1000.
    xy = np.c_[a['px'], a['py']]; qe = np.c_[a['pex'], a['pey']]
    da = np.arctan2(xy[:, 0] * qe[:, 1] - xy[:, 1] * qe[:, 0], np.sum(xy * qe, axis=1))
    sweep = np.cumsum(np.where(both, da, 0.))
    lap = np.where(sweep >= 2 * math.pi)[0]
    first = np.where(loaded)[0]
    t_first = float(t[first[0]]) if len(first) else None
    out = dict(
        Fn_mean=float(a['Fn_true'][w].mean()), Fn_std=float(a['Fn_true'][w].std()),
        Fn_rmse=float(np.sqrt(np.mean(e ** 2))), Fn_mae=float(np.mean(np.abs(e))),
        Fn_p95_abs=float(np.percentile(np.abs(e), 95)), Fn_max_abs=float(np.max(np.abs(e))),
        Fn_min=float(a['Fn_true'][w].min()), Fn_max=float(a['Fn_true'][w].max()),
        Fn_meas_rmse=float(np.sqrt(np.mean((a['Fn_meas'][w] - Ft) ** 2))),
        speed_mean=float(sp.mean()), speed_std=float(sp.std()), speed_rmse=float(np.sqrt(np.mean((sp - vref) ** 2))),
        radius_rms_mm=float(np.sqrt(np.mean(a['radial'][w & loaded] ** 2)) * 1000.) if np.any(w & loaded) else None,
        sweep_deg_total=float(math.degrees(sweep[-1])), sweep_deg_window=float(math.degrees(sweep[w][-1] - sweep[w][0])),
        first_lap_s=float(t[lap[0]]) if len(lap) else None,
        contact_frac_window=float(loaded[w].mean()), contact_frac_total=float(loaded.mean()),
        first_contact_s=t_first,
        first_contact_peak_N=float(a['Fn_true'][first[0]:first[0] + 1000].max()) if len(first) else None,
        settle_s=_settle_time(t, a['Fn_true'], Ft, t_first or 0.),
        slew_frac=float(a['slew'][w].mean()), amp_frac=float(a['amp'][w].mean()),
        whole_run_peak_N=float(a['Fn_true'].max()),
    )
    ev = cond['human_events']
    if ev:
        out['events'] = []
        for e_ in ev:
            ts = e_['onset']; te = ts + e_['rise'] + e_['hold'] + e_['release']
            pre = (t >= ts - 0.5) & (t < ts); during = (t >= ts) & (t < te)
            fdir = np.asarray(e_['force'], float); fdir = fdir / np.linalg.norm(fdir)
            hp = np.c_[a['hx'], a['hy'], a['hz']]
            disp = (hp[during] - hp[pre].mean(0)) @ fdir
            post = t >= te
            rec = _settle_time(t, a['Fn_true'], Ft, te)
            out['events'].append(dict(
                onset=ts, end=te, peak_force_N=float(np.linalg.norm(e_['force'])),
                max_disp_along_force_mm=float(disp.max() * 1000.), final_disp_mm=float(disp[-1] * 1000.),
                lifted_off=bool(np.any(a['gap'][during] > 0)), max_gap_mm=float(max(a['gap'][during].max(), 0.) * 1000.),
                min_Fn_during_N=float(a['Fn_true'][during].min()),
                time_out_of_contact_s=float(np.sum(~loaded[(t >= ts)]) * h),
                post_peak_Fn_N=float(a['Fn_true'][post][:3000].max()) if np.any(post) else None,
                recovery_s=(rec - te) if rec is not None else None,
            ))
    return out


# --------------------------------------------------------------------------- CLI
def _worker(args):
    cond, out = args
    try:
        r = run(cond, out); r.pop('arrays', None)
        return dict(tag=cond.get('tag', ''), status=r['status'], metrics=r['metrics'], failure=r['failure'], wall_s=r['wall_s'])
    except Exception as e:  # noqa: BLE001
        return dict(tag=cond.get('tag', ''), status='CRASHED', failure=repr(e))


def main(argv=None):
    ap = argparse.ArgumentParser()
    ap.add_argument('--condition', type=Path); ap.add_argument('--grid', type=Path)
    ap.add_argument('--out', type=Path, required=True); ap.add_argument('--jobs', type=int, default=1)
    a = ap.parse_args(argv)
    if a.condition:
        r = run(json.loads(a.condition.read_text()), a.out); r.pop('arrays', None)
        print(json.dumps(sw.rt.safe(dict(status=r['status'], metrics=r['metrics'], failure=r['failure'])), indent=1))
        return 0 if r['status'] == 'COMPLETE' else 2
    grid = json.loads(a.grid.read_text()); a.out.mkdir(parents=True, exist_ok=True)
    todo = [(cnd, a.out / cnd['tag']) for cnd in grid['conditions'] if not (a.out / cnd['tag'] / 'result.json').exists()]
    print(f'{len(todo)} runs to do ({len(grid["conditions"]) - len(todo)} already present)', flush=True)
    import multiprocessing as mp
    with mp.get_context('spawn').Pool(a.jobs) as pool:
        for i, res in enumerate(pool.imap_unordered(_worker, todo), 1):
            mt = res.get('metrics') or {}
            print(f'[{i}/{len(todo)}] {res["tag"]} {res["status"]} Fn_rmse={mt.get("Fn_rmse")} speed_rmse={mt.get("speed_rmse")} '
                  f'{"" if res["status"] == "COMPLETE" else res.get("failure")}', flush=True)
    return 0


if __name__ == '__main__':
    sys.exit(main())
