"""One-DOF normal-axis model: does the restoring stiffness alone explain the force errors?

For each normal law the contact-normal dynamics near steady contact are
    m dd(delta) = C(s) e^{-s tau} delta - (k_s + c_s s) delta + D,
with C(s) the law's feedback on (delta, delta_dot):
    amanhoud / mirror50 : C = -d_n s
    ours, blend gamma   : C = -d_n s - d_n k_delta + gamma (k_m + c_m s)
(gamma = 1 is the archived law, gamma = 0 the proposed one). The force error is
(k_s + c_s s) delta, so T(s) = (k_s + c_s s) / (m s^2 + c_s s + k_s - C(s) e^{-s tau}).
mirror50 and every 'ours' variant share the same tangential law (same 50% drag FF), hence the
same disturbance D. We infer |D|^2 from mirror50's measured force-error spectrum and predict
every other variant's spectrum and RMSE with no fitted parameter except m (computed from MuJoCo).

    python -m kuka_table_sim.nf_linear --runs results/normal-force-tracking/ablation --out docs/...
"""
from __future__ import annotations
import argparse, json
from pathlib import Path
import numpy as np
from scipy import signal
import mujoco
from . import sphere_wiping as sw

ROOT = sw.ROOT
KS, CS, KM, CM, DN, KD = 38000., 40., 38000., 40., 150., 80.
TAU = 0.001  # mean ZOH delay of a 500 Hz command (held 2 ms)


def effective_mass(trace_q_list):
    c = json.loads((ROOT / 'configs/sphere_revised50_D150_v12p5_20261203.json').read_text())
    out = []
    for q in trace_q_list:
        m, d, arm, home = sw.fresh_robot(c, np.asarray(q)); plant = sw.SpherePlant(m, c); g = plant.geometry(d)
        M = sw.rt.full_mass_matrix(m, d)
        n = g['normal']; Jn = n @ g['Jc']
        out.append(1. / float(Jn @ np.linalg.solve(M, Jn)))
    return np.array(out)


def transfer(f, m, law, gamma=1., kdelta=KD, tau=TAU):
    s = 2j * np.pi * f
    if law == 'amanhoud':
        C = -DN * s
    else:
        C = -DN * s - DN * kdelta + gamma * (KM + CM * s)
    return (KS + CS * s) / (m * s ** 2 + CS * s + KS - C * np.exp(-s * tau))


def psd(x, fs=1000.):
    # single full-window periodogram: its integral equals the variance exactly, so slow
    # (lap-scale) force variations are kept; per-frequency noise does not matter for the integral
    return signal.periodogram(x - x.mean(), fs=fs, window='boxcar')


def main(argv=None):
    ap = argparse.ArgumentParser(); ap.add_argument('--runs', type=Path, required=True)
    ap.add_argument('--qsource', type=Path, required=True, help='archived native chunk dir with q for the effective mass')
    ap.add_argument('--out', type=Path, required=True); a = ap.parse_args(argv)
    qs = []
    for p in sorted(a.qsource.glob('chunk_*.npz'))[3:15:2]:
        z = np.load(p); qs.append(z['q'][0])
    mass = effective_mass(qs); m = float(np.median(mass))
    variants = {  # tag -> (law, gamma, kdelta)
        'nominal__mirror50': ('amanhoud', 0., KD),
        'nominal__ours_measured': ('ours', 1., KD), 'gamma0.75__ours': ('ours', .75, KD),
        'gamma0.5__ours': ('ours', .5, KD), 'gamma0.25__ours': ('ours', .25, KD),
        'nominal__ours_reference': ('ours', 0., KD), 'kdelta253__ours_measured': ('ours', 1., KS / DN),
    }
    spectra = {}
    for tag in variants:
        z = np.load(a.runs / tag / 'trace.npz'); t = z['time']; w = (t >= 10) & (t < 60)
        cond = json.loads((a.runs / tag / 'result.json').read_text())['condition']
        e = z['Fn_true'][w].astype(float) - float(cond['target_force_N'])
        f, P = psd(e); spectra[tag] = (f, P, float(np.sqrt(np.mean(e ** 2))))
    f, Pref, _ = spectra['nominal__mirror50']
    D2 = Pref / np.abs(transfer(f, m, 'amanhoud')) ** 2
    rows = []
    for tag, (law, gm, kd) in variants.items():
        T = transfer(f, m, law, gm, kd); Ppred = D2 * np.abs(T) ** 2
        f_, Pm, rmse = spectra[tag]
        mean_sq = float(np.mean(np.load(a.runs / tag / 'trace.npz')['Fn_true'][10000:60000].astype(float)) - 10.) ** 2
        pred = float(np.sqrt(np.trapezoid(Ppred, f) + mean_sq))
        k_rest = KS + DN * kd - gm * KM if law == 'ours' else KS
        rows.append(dict(tag=tag, law=law, gamma=gm, k_delta=kd, restoring_stiffness_N_m=k_rest,
                         measured_rmse_N=rmse, predicted_rmse_N=pred, ratio=pred / rmse,
                         static_gain=float(np.abs(T[0]))))
    a.out.mkdir(parents=True, exist_ok=True)
    res = dict(effective_mass_kg=dict(median=m, samples=mass.tolist()), tau_s=TAU, rows=rows)
    (a.out / 'LINEAR_MODEL.json').write_text(json.dumps(res, indent=1) + '\n')
    for r in rows:
        print(f"{r['tag']:28s} k_rest={r['restoring_stiffness_N_m']:8.0f}  measured {r['measured_rmse_N']:.4f}  "
              f"predicted {r['predicted_rmse_N']:.4f}  ratio {r['ratio']:.2f}  |T(0)|={r['static_gain']:.2f}")
    print('m_eff median %.2f kg (range %.2f-%.2f)' % (m, mass.min(), mass.max()))
    keep = f < 60.  # figure range; keeps the archived file small
    np.savez_compressed(a.out / 'linear_model_spectra.npz', f=f[keep].astype(np.float32), D2=D2[keep].astype(np.float32),
                        **{f'P_{k}': v[1][keep].astype(np.float32) for k, v in spectra.items()},
                        **{f'T_{k}': np.abs(transfer(f, m, *variants[k]))[keep].astype(np.float32) for k in variants},
                        T_amanhoud=np.abs(transfer(f, m, 'amanhoud'))[keep].astype(np.float32))
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
