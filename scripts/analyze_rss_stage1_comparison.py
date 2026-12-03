"""Closed arrays only. No MuJoCo/model/controller import or execution."""
from __future__ import annotations
import argparse
import csv
import gzip
import hashlib
import json
from pathlib import Path
import traceback
import numpy as np

ROOT = Path(__file__).resolve().parents[1]
DOC = ROOT/'docs/rss_stage1_ds_comparison_20261203'
H = .00025
FIELDS = ['tick', 'time', 'available_time', 'raw_end_time', 'q', 'v', 'q_end', 'v_end',
          'tcp', 'task_velocity', 'slip', 'gap', 'delta_dot', 'Fn_true', 'Fn_true_end', 'Fn_measured',
          'corrected_ft', 'measured_force', 'noise', 'plant_force', 'Fref', 'Fn_hat', 'L',
          'beta', 'beta_post', 'mu', 'mu_post', 'u_beta', 'u_mu', 'delta_c', 'v_delta',
          'a_n', 'rho', 'a_T', 'chi', 'gates', 'Fff', 'Fparallel', 'v_wipe', 'Fn_inward',
          'model_ff', 'preload_ff', 'raw_tau', 'limited_tau', 'command_tau', 'actual_tau',
          'tau_task', 'tau_ori', 'tau_post', 'tau_bias',
          'previous_tau', 'amplitude', 'slew', 'prediction_limited', 'normal_speed_limited',
          'force_margin', 'joint_margin', 'speed_margin', 'workspace_margin', 'transition',
          'confirmed_post']


def sha(p):
    return hashlib.sha256(Path(p).read_bytes()).hexdigest()


def write(p, x):
    Path(p).write_text(json.dumps(x, indent=2, allow_nan=False)+'\n')


def S(x):
    x = np.clip(x, 0., 1.)
    return x*x*x*(10.+x*(-15.+6.*x))


def stats(x):
    x = np.asarray(x)
    if not len(x): return None
    return dict(n=len(x), mean=float(np.mean(x)), RMSE=float(np.sqrt(np.mean(x*x))),
                std_native=float(np.std(x)), min=float(x.min()), max=float(x.max()))


def mask_ticks(tick, lo, hi):
    return (tick >= round(lo/H)) & (tick < round(hi/H))


def velocity_scores(velocity, wipe):
    desired = np.linalg.norm(wipe, axis=1)
    ell = np.divide(wipe, desired[:, None], out=np.zeros_like(wipe), where=desired[:, None] > 0)
    vt = np.asarray(velocity).copy(); vt[:, 2] = 0.
    signed = np.einsum('ij,ij->i', ell, vt)
    vector_error = np.linalg.norm(vt-wipe, axis=1)
    return signed, desired, signed-desired, vector_error, ell


def first_hold(mask, start_tick=0, count=2000):
    run = 0
    for k in range(start_tick, len(mask)):
        run = run+1 if mask[k] else 0
        if run == count:
            return dict(entry_s=(k-count+1)*H, confirmation_END_s=(k+1)*H)
    return None


def read_case(path):
    man = json.loads((path/'native/manifest.json').read_text())
    blocks = {k: [] for k in FIELDS}; extras = {}; count = 0
    for row in man['chunks']:
        p = path/row['path']
        assert p.stat().st_size == row['bytes'] and sha(p) == row['sha256'], str(p)
        with np.load(p, allow_pickle=False) as z:
            assert np.array_equal(z['tick'], np.arange(count, count+row['rows']))
            for k in FIELDS: blocks[k].append(z[k])
            for k in ['legacy_function_calls', 'legacy_normal_blend', 'ff_coefficient']:
                if k in z: extras.setdefault(k, []).append(z[k])
        count += row['rows']
    assert count == man['rows'] == 96000
    return {**{k: np.concatenate(v) for k, v in blocks.items()},
            **{k: np.concatenate(v) for k, v in extras.items()}}


def check_and_measure(cell, c, plan, init_expected, noise_expected):
    path = Path(cell['path']); z = read_case(path); n = len(z['tick'])
    init = json.loads((path/'INITIAL.json').read_text())
    assert {k: init[k] for k in init_expected} == init_expected
    assert init['noise_sha256'] == noise_expected
    assert hashlib.sha256(z['noise'].astype('<f8').tobytes()).hexdigest() == noise_expected
    assert np.array_equal(z['time'], z['tick']*H)
    assert np.array_equal(z['available_time'], (z['tick']+1)*H)
    assert np.max(abs(z['raw_end_time']-z['available_time'])) < 1e-8
    assert np.array_equal(z['q'][1:], z['q_end'][:-1])
    assert np.array_equal(z['v'][1:], z['v_end'][:-1])
    assert np.array_equal(z['previous_tau'][1:], z['actual_tau'][:-1])
    assert np.array_equal(z['command_tau'], z['actual_tau'])
    assert np.max(abs(z['raw_tau']-(z['tau_bias']+z['tau_task']+z['tau_ori']+z['tau_post']))) < 1e-12
    assert all(np.isfinite(z[k]).all() for k in FIELDS)
    for k in ['force_margin', 'joint_margin', 'speed_margin', 'workspace_margin']:
        assert np.min(z[k]) >= -1e-10, k
    rates = np.asarray(c['slew_Nm_s']); limits = np.array([320., 320., 176., 176., 110., 40., 40.])
    limited = np.clip(z['raw_tau'], -limits, limits)
    cmd = np.clip(limited, z['previous_tau']-rates*H, z['previous_tau']+rates*H)
    assert np.array_equal(limited, z['limited_tau']) and np.array_equal(cmd, z['command_tau'])
    assert np.max(abs(z['actual_tau']-z['previous_tau'])-rates*H) < 1e-8
    assert np.array_equal(z['amplitude'], np.any(abs(z['raw_tau']) >= limits, axis=1))
    assert np.array_equal(z['slew'], np.any(abs(cmd-limited) > 1e-10, axis=1))
    factor = {'minus30': .7, 'matched': 1., 'plus30': 1.3}[cell['plant']]
    delta = -z['gap']; dd = z['delta_dot']
    force = np.where(delta > 0., np.maximum(0., c['km_N_m']*factor*delta+c['cm_Ns_m']*dd), 0.)
    assert np.max(abs(force-z['Fn_true'])) < 1e-10
    assert np.max(abs(z['corrected_ft']-z['plant_force'])) < 1e-10
    assert np.array_equal(z['measured_force'], z['corrected_ft']+z['noise'])
    material_speed = np.linalg.norm(z['slip']*np.array([1., 1., 0.]), axis=1)
    raw_mu = z['confirmed_post'] & (delta > 0.) & (z['Fn_measured'] >= 5.) & (material_speed >= .003) & (material_speed <= .08)
    obs = np.divide(-np.einsum('ij,ij->i', z['measured_force']*np.array([1., 1., 0.]),
                              z['slip']*np.array([1., 1., 0.])), z['Fn_measured']*material_speed,
                    out=np.zeros(n), where=raw_mu)
    raw_mu &= obs >= 0.
    assert np.array_equal(raw_mu, z['u_mu'])
    mu_inc = np.clip(-np.expm1(-H/.12)*(np.clip(obs, .02, 1.2)-z['mu']), -4.*H, 4.*H)
    mu_post = np.where(raw_mu, np.clip(z['mu']+mu_inc, .02, 1.2), z['mu'])
    assert np.max(abs(mu_post-z['mu_post'])) < 1e-12
    assert np.array_equal(z['mu'][1:], z['mu_post'][:-1])
    radial = z['tcp'][:, :2]-c['centre_xy_m']; radius = np.linalg.norm(radial, axis=1)
    er = np.c_[radial/radius[:, None], np.zeros(n)]; et = np.cross([0., 0., 1.], er)
    wipe = c['speed_m_s']*et-c['radial_gain_s']*(radius-c['radius_m'])[:, None]*er
    assert np.max(abs(wipe-z['v_wipe'])) < 1e-14
    signed, desired, error, verror, ell = velocity_scores(z['task_velocity'], wipe)
    measured_prior = np.vstack([np.zeros(3), z['measured_force'][:-1]])
    resistance = np.maximum(-np.einsum('ij,ij->i', ell, measured_prior*np.array([1., 1., 0.])), 0.)
    vt = z['task_velocity']*np.array([1., 1., 0.]); speed = np.linalg.norm(vt, axis=1)
    residuals = {}
    legacy = cell['mode'] == 'legacy_open'
    if legacy:
        assert np.array_equal(z['legacy_function_calls'], np.arange(1, n+1))
        assert np.max(abs(z['Fff'])) == 0. and np.max(abs(z['model_ff'])) == 0.
        weight = S((measured_prior[:, 2]-.2)/1.8)
        acq = np.clip(400.*(.0015+.0025*np.tanh((np.maximum(z['gap'], 0.)/.002)**2)-dd), -10., 10.)
        # Historical code subtracts the TCP from z_surface, independently of bottom subtraction.
        delta_old = .159-z['tcp'][:, 2]
        contact = 10.+1000.*(10./38000.-delta_old)-400.*dd
        normal = (1.-weight)*acq+weight*contact
        residuals['historical_normal_N'] = float(np.max(abs(normal-z['Fn_inward'])))
        residuals['historical_parallel_N'] = float(np.max(abs(400.*(wipe-vt)-z['Fparallel'])))
        assert max(residuals.values()) < 1e-9
        assert np.all(z['Fref'] == 10.) and not z['u_beta'].any()
        full = weight >= 1.-1e-12
        assert np.max(abs(weight-z['legacy_normal_blend'])) < 1e-12
        ratio = None; ff_formula_error = 0.; model_active = False
    else:
        gain = {'new_0': 0., 'new_50': .5, 'new_100': 1.}[cell['mode']]
        chi = S(np.divide(np.einsum('ij,ij->i', ell, vt), speed, out=np.zeros(n), where=speed > 0.))
        gates = np.c_[S(np.maximum(delta, 0.)/c['blend_depth_m']), S((measured_prior[:, 2]-5.)/3.),
                      1.-S((measured_prior[:, 2]-13.)/2.), S(speed/.002), 1.-S((speed-.04)/.04),
                      1.-S((abs(radius-c['radius_m'])-.005)/.020)]
        aT = z['rho']*np.prod(gates, axis=1)
        ff = gain*(aT*chi*resistance)[:, None]*ell
        ff_formula_error = float(np.max(abs(ff-z['Fff'])))
        assert ff_formula_error < 1e-10
        assert np.max(abs(chi-z['chi'])) < 1e-12 and np.max(abs(gates-z['gates'])) < 1e-12
        L = c['km_N_m']*np.maximum(delta, 0.)+c['cm_Ns_m']*dd+z['beta']
        assert np.max(abs(L-z['L'])) < 1e-10
        assert np.max(abs(np.clip(L, 0., c['model_Fmax_N'])-z['Fn_hat'])) < 1e-10
        psi = np.sin(np.pi/2*(1.-np.tanh(np.maximum(z['gap'], 0.)/c['approach_La_m'])))
        normal = 400.*(z['v_delta']-dd)+(1.-z['a_n'])*psi*2.+z['a_n']*z['Fn_hat']
        assert np.max(abs(normal-z['Fn_inward'])) < 1e-10
        assert np.max(abs(400.*(psi[:, None]*wipe-vt)+ff-z['Fparallel'])) < 1e-10
        assert np.max(abs(z['model_ff'][z['gap'] >= 0.])) == 0.
        alpha = -np.expm1(-H/c['beta_tau_s'])
        proposed = np.clip(z['beta']+alpha*np.clip(z['Fn_measured']-L, -4., 4.), -6., 6.)
        beta_expected = np.where(z['u_beta'], proposed, z['beta'])
        assert np.array_equal(z['u_beta'], z['confirmed_post'] & (delta > 0.) & (z['Fn_measured'] >= 1.))
        assert np.max(abs(beta_expected-z['beta_post'])) < 1e-12
        assert np.array_equal(z['beta'][1:], z['beta_post'][:-1])
        full = z['Fref'] >= 10.-1e-10; model_active = True
        denom = aT*chi*resistance; usable = denom > 1e-10
        ratio = stats(np.linalg.norm(z['Fff'][usable], axis=1)/denom[usable])
    # Every fixed clock keeps loss / low speed / high errors. No contact or Fref censoring.
    windows = {}
    for name, bounds in [('steady', plan['steady_window_halfopen_s']),
                          ('common_tracking', plan['common_tracking_window_halfopen_s']),
                          ('whole', plan['whole_clock_halfopen_s'])]:
        m = mask_ticks(z['tick'], *bounds)
        windows[name] = dict(bounds_s=bounds, native_n=int(m.sum()), duration_s=float(m.sum()*H),
            force_N=stats(z['Fn_true'][m]), force_error_common10_N=stats(z['Fn_true'][m]-10.),
            force_error_self_Fref_N=stats(z['Fn_true'][m]-z['Fref'][m]),
            signed_speed_mm_s=stats(1000.*signed[m]), desired_speed_mm_s=stats(1000.*desired[m]),
            signed_speed_error_mm_s=stats(1000.*error[m]), velocity_vector_error_mm_s=stats(1000.*verror[m]),
            radial_error_mm=stats(1000.*(radius[m]-c['radius_m'])),
            physical_loaded_n=int(np.sum(m & (delta > 0.) & (z['Fn_true'] > 0.))),
            negative_signed_speed_n=int(np.sum(m & (signed < 0.))))
    positive = np.flatnonzero(z['Fn_true'] > 0.)
    full_ticks = np.flatnonzero(full)
    bands = abs(z['Fn_true']-10.) <= .5
    peak = int(np.argmax(z['Fn_true']))
    row = dict(id=cell['id'], plant=cell['plant'], mode=cell['mode'], path=str(path),
        reused=cell['reused'], independent_trajectory_replicates=1, native_n=n,
        plant_k_N_m=c['km_N_m']*factor, plant_c_Ns_m=c['cm_Ns_m'], windows=windows,
        first_physical_contact_s=None if not len(positive) else float(z['time'][positive[0]]),
        first_full_target_or_injection_s=None if not len(full_ticks) else float(z['time'][full_ticks[0]]),
        self_Fref_description='10 N configured target; actual acquisition/injection has w(Fn) blend' if legacy else '2 N preload then confirmed-contact 2s quintic to10N; model FF is current Fn_hat, not this Fref',
        first_common10_band_hold=first_hold(bands),
        first_band_hold_after_full=None if not len(full_ticks) else first_hold(bands, int(full_ticks[0])),
        force_peak_N=float(z['Fn_true'][peak]), force_peak_s=float(z['time'][peak]),
        Fn_inward_peak_N=float(z['Fn_inward'].max()), normal_native_jump_peak_N=float(np.max(abs(np.diff(z['Fn_inward'])))),
        model_active=model_active, beta_final_N=float(z['beta_post'][-1]),
        model_error_steady_N=None if legacy else stats((z['Fn_hat']-z['Fn_true'])[mask_ticks(z['tick'], 20, 24)]),
        valid_beta_n=int(z['u_beta'].sum()), valid_mu_n=int(z['u_mu'].sum()),
        FF_coefficient=0. if legacy else {'new_0': 0., 'new_50': .5, 'new_100': 1.}[cell['mode']],
        actual_FF_resistance_ratio=ratio, FF_formula_max_error_N=ff_formula_error,
        legacy_equation_residuals=residuals, amplitude_limited_n=int(z['amplitude'].sum()),
        slew_limited_n=int(z['slew'].sum()), model_clip_n=int(z['prediction_limited'].sum()),
        normal_speed_clip_n=int(z['normal_speed_limited'].sum()),
        max_abs_torque_Nm=float(abs(z['actual_tau']).max()),
        max_abs_joint_speed_rad_s=float(max(abs(z['v']).max(), abs(z['v_end']).max())),
        minimum_force_margin_N=float(z['force_margin'].min()),
        minimum_joint_margin_rad=float(z['joint_margin'].min()),
        minimum_workspace_margin_m=float(z['workspace_margin'].min()),
        all_native_integrity_checks=True, native_manifest_sha256=sha(path/'native/manifest.json'))
    # 100Hz only for curves, not statistics. Raw full-rate files remain lossless.
    sl = slice(None, None, 40)
    curve = dict(time=z['time'][sl], Fn=z['Fn_true'][sl], self_Fref=z['Fref'][sl],
                 speed=1000.*signed[sl], desired=1000.*desired[sl])
    return row, curve


def plot(rows, curves):
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    plt.rcParams.update({'font.size': 10, 'pdf.fonttype': 42, 'ps.fonttype': 42,
                         'axes.spines.top': False, 'axes.spines.right': False})
    fig, ax = plt.subplots(1, 2, figsize=(10.2, 3.8), layout='constrained')
    plants = ['minus30', 'matched', 'plus30']; factors = [.7, 1., 1.3]
    lookup = {(r['plant'], r['mode']): r for r in rows}
    for mode, label, color, marker in [('legacy_open', 'Original open-loop DS', '#52525b', 's'),
                                       ('new_50', 'New DS, 50% measured-drag FF', '#0072b2', 'o')]:
        values = [lookup[p, mode]['windows']['steady']['force_N']['mean'] for p in plants]
        ax[0].plot(factors, values, '-'+marker, label=label, color=color, lw=1.6, ms=6)
    ax[0].axhline(10., ls=':', color='black', label='10 N target', lw=1.)
    ax[0].set(xlabel='Plant stiffness / nominal stiffness', ylabel='Mean true normal force [N]',
              xticks=factors, title='(a) Normal-force accuracy')
    ax[0].legend(fontsize=8, loc='lower right'); ax[0].grid(alpha=.18)
    modes = ['legacy_open', 'new_0', 'new_50', 'new_100']
    for j, (p, label, color, marker) in enumerate(zip(plants,
            ['Stiffness -30%', 'Matched', 'Stiffness +30%'], ['#d55e00', '#0072b2', '#009e73'], ['v', 'o', '^'])):
        values = [lookup[p, m]['windows']['steady']['signed_speed_mm_s']['mean'] for m in modes]
        ax[1].plot(np.arange(4)+(j-1)*.045, values, '-'+marker, color=color, label=label, ms=6, lw=1.2)
    ax[1].axhline(10., ls=':', color='black', lw=1., label='Nominal desired speed')
    ax[1].set(xticks=np.arange(4), xticklabels=['Original\n(no FF)', 'New\n0% FF', 'New\n50% FF', 'New\n100% FF'],
              ylabel='Mean signed wiping speed [mm/s]', title='(b) Tangential tracking', ylim=(5.8, 10.5))
    ax[1].grid(alpha=.18); ax[1].legend(fontsize=8, loc='lower right')
    fig.suptitle('Same KUKA / KV plant / 80 mm circle / 10 N target / 10 mm/s field', fontsize=11)
    fig.get_layout_engine().set(rect=(0., .07, 1., .93))
    fig.text(.5, .015, 'Fixed 20-24 s window; n=1 cold trajectory per cell; 16,000 native samples each. No replicate error bars.', ha='center', fontsize=8)
    for ext in ['png', 'pdf']: fig.savefig(DOC/('RSS_STAGE1_TWO_PANEL.'+ext), dpi=240)
    plt.close(fig)
    fig, axs = plt.subplots(3, 2, figsize=(10.5, 8), sharex='col', layout='constrained')
    for i, p in enumerate(plants):
        for mode, label, color in [('legacy_open', 'Original open-loop', '#52525b'), ('new_50', 'New 50% FF', '#0072b2')]:
            z = curves[p, mode]; axs[i, 0].plot(z['time'], z['Fn'], color=color, label=label)
            axs[i, 0].plot(z['time'], z['self_Fref'], '--', color=color, alpha=.45, lw=.8)
        for mode, label, color in [('legacy_open', 'Original', '#52525b'), ('new_0', 'New 0%', '#d55e00'),
                                   ('new_50', 'New 50%', '#0072b2'), ('new_100', 'New 100%', '#009e73')]:
            z = curves[p, mode]; axs[i, 1].plot(z['time'], z['speed'], color=color, label=label)
        axs[i, 0].axhline(10., ls=':', color='black', lw=.7); axs[i, 1].axhline(10., ls=':', color='black', lw=.7)
        axs[i, 0].set(ylabel=p+'\nTrue force [N]', xlim=(0, 5))
        axs[i, 1].set(ylabel='Signed speed [mm/s]', xlim=(0, 5))
        for a in axs[i]: a.grid(alpha=.18)
    axs[0, 0].legend(fontsize=8); axs[0, 1].legend(fontsize=8)
    axs[2, 0].set_xlabel('Native simulation time [s]'); axs[2, 1].set_xlabel('Native simulation time [s]')
    fig.suptitle('Cold approach / loading: dashed force curves are method-specific target, not a common clock', fontsize=10)
    fig.savefig(DOC/'COLD_TRANSIENTS.png', dpi=170); plt.close(fig)


def main():
    ap = argparse.ArgumentParser(description=__doc__); ap.add_argument('--out', type=Path, required=True); args = ap.parse_args()
    out = args.out.resolve(); status = json.loads((out/'STATUS.json').read_text())
    assert status['state'] == 'COMPLETE'
    source = json.loads((out/'SOURCE.json').read_text())
    for p, h in source['source_files'].items(): assert sha(ROOT/p) == h, p
    c = json.loads((out/'CONFIG.json').read_text()); plan = json.loads((out/'PLAN.json').read_text())
    first = Path(status['results'][0]['path']); q = json.loads((first/'INITIAL.json').read_text())
    physical = {k: q[k] for k in ['q', 'qvel', 'target', 'home', 'quat', 'initial_gap']}
    rows, curves = [], {}
    for cell in status['results']:
        assert cell['status'] == 'COMPLETE'
        row, curve = check_and_measure(cell, c, plan, physical, q['noise_sha256'])
        rows.append(row); curves[row['plant'], row['mode']] = curve
        print('AUDITED', row['id'], 'force', row['windows']['steady']['force_N']['mean'],
              'speed', row['windows']['steady']['signed_speed_mm_s']['mean'], flush=True)
    write(DOC/'ALL_METRICS.json', dict(source_commit=source['source_commit'],
        config_sha256=sha(ROOT/plan['configuration_path']), plan_sha256=sha(out/'PLAN.json'),
        cases=rows, scoring_units='N, mm/s, mm; fixed native START clocks; durations N*.00025',
        repeat_count=1, new_cold_runs=9, reused_cold_runs=3, all_integrity_checks=True))
    table = []
    for r in rows:
        s = r['windows']['steady']; t = r['windows']['common_tracking']; w = r['windows']['whole']
        table.append(dict(plant=r['plant'], mode=r['mode'], independent_runs=1, native_steady_n=s['native_n'],
            Fn_mean_N=s['force_N']['mean'], Fn_bias_N=s['force_error_common10_N']['mean'],
            Fn_RMSE_N=s['force_error_common10_N']['RMSE'], speed_mean_mm_s=s['signed_speed_mm_s']['mean'],
            desired_mean_mm_s=s['desired_speed_mm_s']['mean'], speed_RMSE_mm_s=s['signed_speed_error_mm_s']['RMSE'],
            vector_RMSE_mm_s=s['velocity_vector_error_mm_s']['RMSE'],
            common_force_RMSE_N=t['force_error_common10_N']['RMSE'], common_speed_RMSE_mm_s=t['signed_speed_error_mm_s']['RMSE'],
            whole_force_RMSE_N=w['force_error_common10_N']['RMSE'], whole_speed_RMSE_mm_s=w['signed_speed_error_mm_s']['RMSE'],
            peak_true_N=r['force_peak_N'], peak_time_s=r['force_peak_s'],
            first_contact_s=r['first_physical_contact_s'], first_full_target_or_injection_s=r['first_full_target_or_injection_s']))
    write(DOC/'PLOT_DATA.json', dict(units=dict(force='N', speed='mm/s'), steady_window_s=[20,24],
        common_tracking_window_s=[3.5,24], whole_window_s=[0,24], native_dt_s=H,
        common_tracking_native_n=82000, whole_native_n=96000,
        plant_k_N_m=dict(minus30=26600., matched=38000., plus30=49400.),
        plant_c_Ns_m=40., km_controller_N_m=38000., radius_mm=80., target_force_N=10.,
        tangent_reference_mm_s=10., rows=table))
    with gzip.open(DOC/'CURVES_100HZ.csv.gz', 'wt', newline='') as f:
        writer = csv.writer(f); writer.writerow(['plant', 'mode', 'time_s', 'Fn_true_N', 'self_Fref_N', 'signed_speed_mm_s', 'desired_speed_mm_s'])
        for (plant, mode), z in curves.items():
            for vals in zip(z['time'], z['Fn'], z['self_Fref'], z['speed'], z['desired']): writer.writerow([plant, mode, *vals])
    plot(rows, curves)
    print('CLOSED_ARRAY_AUDIT_AND_FIGURES_COMPLETE', flush=True)


if __name__ == '__main__':
    try: main()
    except Exception as exc:
        p = DOC/'FIRST_ANALYSIS_FAILURE.json'
        if not p.exists(): write(p, dict(reason=str(exc), traceback=traceback.format_exc()))
        raise
