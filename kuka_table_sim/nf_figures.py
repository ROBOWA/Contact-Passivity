"""Figures for the normal-force study (static PNGs for the report).

    python -m kuka_table_sim.nf_figures --results results/normal-force-tracking --out docs/normal_force_tracking_20261204
"""
from __future__ import annotations
import argparse, json
from pathlib import Path
import numpy as np
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt  # noqa: E402
import matplotlib.ticker  # noqa: E402,F401
from matplotlib.lines import Line2D  # noqa: E402

# reference categorical palette, fixed order (validated: 3-slot all-pairs, 4-slot adjacent)
COL = {'amanhoud': '#257de0', 'ours_measured': '#f47230', 'ours_reference': '#00b894', 'mirror50': '#f2a600'}
NAME = {'amanhoud': 'Amanhoud baseline (constant modulation)', 'ours_measured': 'Ours, archived law (model at measured depth)',
        'ours_reference': 'Ours, proposed law (model at commanded depth)', 'mirror50': 'Amanhoud + our drag feedforward'}
SHORT = {'amanhoud': 'Amanhoud baseline', 'ours_measured': 'Ours (archived)', 'ours_reference': 'Ours (proposed)',
         'mirror50': 'Amanhoud + drag FF'}
TXT, TXT2, GRID = '#191919', '#666666', '#e6e6e6'
plt.rcParams.update({'font.size': 9, 'axes.edgecolor': '#bdbdbd', 'axes.labelcolor': TXT, 'xtick.color': TXT2,
                     'ytick.color': TXT2, 'axes.titlesize': 10, 'axes.titleweight': 'bold', 'axes.titlecolor': TXT,
                     'axes.spines.top': False, 'axes.spines.right': False, 'legend.frameon': False,
                     'axes.grid': True, 'grid.color': GRID, 'grid.linewidth': 0.6, 'grid.linestyle': '-'})


def load(run_dir):
    z = np.load(run_dir / 'trace.npz'); r = json.loads((run_dir / 'result.json').read_text())
    return {k: z[k].astype(float) for k in z.files}, r


def movavg(x, n):
    if n <= 1:
        return x
    k = np.ones(n) / n; y = np.convolve(x, k, 'same'); y[:n] = np.nan; y[-n:] = np.nan
    return y


def traces_figure(runs, labels, out, title, zoom=(30., 33.)):
    """Tangential speed and normal force in one figure (shared time axis)."""
    data = {lab: load(runs[lab]) for lab in labels}
    any_r = next(iter(data.values()))[1]
    vref = any_r['condition']['speed_m_s'] * 1000.; Fref = any_r['condition']['target_force_N']
    fig = plt.figure(figsize=(11, 7.2), constrained_layout=True)
    gs = fig.add_gridspec(3, 3, height_ratios=[1, 1, 0.05])
    ax_v = fig.add_subplot(gs[0, :2]); ax_vz = fig.add_subplot(gs[0, 2], sharey=ax_v)
    ax_f = fig.add_subplot(gs[1, :2], sharex=ax_v); ax_fz = fig.add_subplot(gs[1, 2], sharey=ax_f)
    for lab in labels:
        a, r = data[lab]; t = a['time']; dec = max(1, int(round(0.001 / (t[1] - t[0]))))
        n50 = max(1, int(round(0.05 / (t[1] - t[0]))))
        v = movavg(a['speed'] * 1000., n50); F = a['Fn_true']; mt = r['metrics']
        kw = dict(color=COL[lab], lw=1.3, solid_capstyle='round', solid_joinstyle='round')
        ax_v.plot(t, v, label=f"{SHORT[lab]}: RMSE {mt['speed_rmse']:.2f} mm/s", **kw)
        ax_f.plot(t, F, label=f"{SHORT[lab]}: RMSE {mt['Fn_rmse']:.3f} N", **kw)
        z = (t >= zoom[0]) & (t <= zoom[1])
        ax_vz.plot(t[z], v[z], **kw); ax_fz.plot(t[z], F[z], **kw)
    for ax, ref in [(ax_v, vref), (ax_vz, vref), (ax_f, Fref), (ax_fz, Fref)]:
        ax.axhline(ref, color=TXT2, lw=0.9, ls=(0, (4, 3)), zorder=0)
        ax.axvspan(10, 60, color='#f4f4f4', zorder=-1) if ax in (ax_v, ax_f) else None
    ax_v.set_ylabel('tangential speed (mm/s)\n50 ms moving average'); ax_f.set_ylabel('normal contact force (N)')
    ax_f.set_xlabel('time (s)'); ax_fz.set_xlabel('time (s)')
    ax_v.set_title(f'Tangential speed along the wiping circle  (dashed: {vref:g} mm/s target)', loc='left')
    ax_f.set_title(f'Normal contact force, true value at 1 kHz  (dashed: {Fref:g} N target)', loc='left')
    ax_vz.set_title(f'zoom {zoom[0]:g}-{zoom[1]:g} s', loc='left', fontweight='normal', color=TXT2)
    ax_fz.set_title(f'zoom {zoom[0]:g}-{zoom[1]:g} s', loc='left', fontweight='normal', color=TXT2)
    ax_v.set_xlim(0, 60); ax_v.set_ylim(0, max(vref * 1.35, 1))
    lo = min(np.nanmin(data[l][0]['Fn_true'][data[l][0]['time'] >= 10]) for l in labels)
    hi = max(np.nanmax(data[l][0]['Fn_true'][data[l][0]['time'] >= 10]) for l in labels)
    pad = 0.15 * (hi - lo); ax_f.set_ylim(lo - pad, hi + pad)
    ax_v.legend(loc='lower right', fontsize=8.5); ax_f.legend(loc='lower right', fontsize=8.5)
    for ax in (ax_vz, ax_fz):
        plt.setp(ax.get_yticklabels(), visible=False)
    ax_v.text(10.3, 0.4, 'metric window [10, 60) s', color=TXT2, fontsize=8)
    fig.suptitle(title, x=0.01, ha='left', fontsize=11, fontweight='bold', color=TXT)
    leg = fig.add_subplot(gs[2, :]); leg.axis('off')
    leg.legend([Line2D([0], [0], color=COL[l], lw=2) for l in labels], [NAME[l] for l in labels],
               ncol=len(labels), loc='center', fontsize=8.5)
    fig.savefig(out, dpi=200); plt.close(fig)


def _grid_pairs(R, grid):
    rows = {}
    for p in sorted((R / grid).glob('*/result.json')):
        r = json.loads(p.read_text()); key, lab = r['condition']['tag'].rsplit('__', 1)
        rows.setdefault(key, {})[lab] = r
    return rows


def grid_figure(R, out):
    """Per-condition scatter: ours (proposed) vs each baseline, normal-force and speed RMSE (log-log)."""
    setups = [(g, t) for g, t in [('evaluation', 'Archived arm, 500 Hz control'), ('grid_1khz', 'Archived arm, 1 kHz control')]
              if (R / g).exists()]
    fig, axes = plt.subplots(len(setups), 2, figsize=(10.5, 4.9 * len(setups)), constrained_layout=True, squeeze=False)
    for i, (grid, title) in enumerate(setups):
        rows = _grid_pairs(R, grid)
        for j, (metric, unit, lab) in enumerate([('Fn_rmse', 'N', 'normal-force RMSE'), ('speed_rmse', 'mm/s', 'tangential speed RMSE')]):
            ax = axes[i, j]; allv = []
            for base, mk in [('amanhoud', 'o'), ('mirror50', 's')]:
                xs, ys, stall = [], [], []
                for key, d in rows.items():
                    if base in d and 'ours_reference' in d and d[base]['metrics'] and d['ours_reference']['metrics']:
                        b = d[base]['metrics']; o = d['ours_reference']['metrics']; vref = d[base]['condition']['speed_m_s'] * 1e3
                        xs.append(b[metric]); ys.append(o[metric]); stall.append(b['speed_mean'] < 0.3 * vref)
                xs, ys, stall = map(np.array, (xs, ys, stall)); allv += list(xs) + list(ys)
                if not len(xs):
                    continue
                wins = int(np.sum(ys < xs))
                ax.scatter(xs[~stall], ys[~stall], s=34, marker=mk, color=COL[base], edgecolor='white', linewidth=1.0, zorder=3,
                           label=f'vs {SHORT[base]}: ours lower in {wins}/{len(xs)}')
                ax.scatter(xs[stall], ys[stall], s=34, marker=mk, facecolor='white', edgecolor=COL[base], linewidth=1.3, zorder=3)
            if allv:
                lo, hi = min(allv) / 1.5, max(allv) * 1.5
                ax.plot([lo, hi], [lo, hi], color=TXT2, lw=0.9, ls=(0, (4, 3)), zorder=1)
                ax.set_xlim(lo, hi); ax.set_ylim(lo, hi)
                ax.text(0.97, 0.04, 'below the diagonal:\nproposed law is better', transform=ax.transAxes, ha='right', va='bottom',
                        color=TXT2, fontsize=8)
            ax.set_xscale('log'); ax.set_yscale('log')
            for axis in (ax.xaxis, ax.yaxis):
                axis.set_major_locator(matplotlib.ticker.LogLocator(base=10, subs=(1.0, 2.0, 5.0)))
                axis.set_major_formatter(matplotlib.ticker.FuncFormatter(lambda v, _: f'{v:g}'))
                axis.set_minor_formatter(matplotlib.ticker.NullFormatter())
            ax.set_xlabel(f'baseline {lab} ({unit})'); ax.set_ylabel(f'ours (proposed) {lab} ({unit})')
            ax.set_title(f'{title}: {lab}', loc='left')
            ax.legend(loc='upper left', fontsize=8)
    fig.suptitle('Pre-registered 36-condition grid: surface stiffness -30/0/+30% vs the model, 5/10/15 N, 12.5/25 mm/s, mu 0.15/0.30.\n'
                 'Each point is one condition. Hollow: that baseline nearly stalled (mean speed < 30% of target), so its force barely varies.',
                 x=0.01, ha='left', fontsize=9.5, color=TXT)
    fig.savefig(out, dpi=200); plt.close(fig)


def mechanism_figure(docs, out):
    lm = json.loads((docs / 'LINEAR_MODEL.json').read_text()); z = np.load(docs / 'linear_model_spectra.npz')
    fig, (a1, a2) = plt.subplots(1, 2, figsize=(11, 4.3), constrained_layout=True)
    rows = lm['rows']
    ours = sorted([r for r in rows if r['law'] == 'ours' and r['k_delta'] == 80.], key=lambda r: r['restoring_stiffness_N_m'])
    k = [r['restoring_stiffness_N_m'] / 1000 for r in ours]
    a1.plot(k, [r['predicted_rmse_N'] for r in ours], color=TXT2, lw=1.2, zorder=1, label='1-DOF model prediction (no fitted parameter)')
    for r in rows:
        lab = {'nominal__ours_measured': 'ours_measured', 'nominal__ours_reference': 'ours_reference', 'nominal__mirror50': 'mirror50'}.get(r['tag'])
        col = COL[lab] if lab else '#9c9c9c'
        kk = (38000. if r['law'] == 'amanhoud' else r['restoring_stiffness_N_m']) / 1000
        a1.scatter([kk], [r['measured_rmse_N']], s=46, color=col, edgecolor='white', linewidth=1.2, zorder=3)
        name = {'nominal__ours_measured': 'archived law (gamma=1)', 'nominal__ours_reference': 'proposed law (gamma=0)',
                'nominal__mirror50': 'Amanhoud + drag FF', 'kdelta253__ours_measured': 'archived law, k_delta=253/s',
                'gamma0.75__ours': 'gamma=0.75', 'gamma0.5__ours': 'gamma=0.5', 'gamma0.25__ours': 'gamma=0.25'}[r['tag']]
        dx, dy, ha = {'kdelta253__ours_measured': (0.8, 1.10, 'left'), 'nominal__mirror50': (-0.8, 0.93, 'right'),
                      'nominal__ours_measured': (1.0, 0.985, 'left'), 'nominal__ours_reference': (-0.8, 0.97, 'right')}.get(r['tag'], (0.8, 1.05, 'left'))
        a1.annotate(name, (kk, r['measured_rmse_N']), xytext=(kk + dx, r['measured_rmse_N'] * dy), fontsize=8, color=TXT, ha=ha)
    a1.set_yscale('log'); a1.set_xlabel('restoring stiffness against depth errors (kN/m)')
    a1.set_yticks([0.08, 0.1, 0.15, 0.2, 0.3]); a1.yaxis.set_major_formatter(matplotlib.ticker.FormatStrFormatter('%.2f'))
    a1.yaxis.set_minor_formatter(matplotlib.ticker.NullFormatter()); a1.set_xlim(8, 55)
    a1.set_ylabel('normal-force RMSE, nominal task (N)')
    a1.set_title('Force error follows the restoring stiffness (nominal task)', loc='left'); a1.legend(loc='center right', fontsize=8)
    f = z['f']; sm = lambda x: np.convolve(x, np.ones(25) / 25, 'same')
    for tag, lab in [('nominal__mirror50', 'mirror50'), ('nominal__ours_measured', 'ours_measured'), ('nominal__ours_reference', 'ours_reference')]:
        P = sm(z[f'P_{tag}']); Pp = sm(z['D2'] * z[f'T_{tag}'] ** 2); m = (f > 0.3) & (f < 60)
        a2.plot(f[m], np.sqrt(P[m]), color=COL[lab], lw=1.3, label=f'{SHORT[lab]} measured')
        a2.plot(f[m], np.sqrt(Pp[m]), color=COL[lab], lw=1.0, ls=(0, (3, 2)))
    a2.set_xscale('log'); a2.set_yscale('log'); a2.set_xlabel('frequency (Hz)'); a2.set_ylabel('force-error amplitude density (N/sqrt(Hz))')
    a2.set_title('Spectra: measured (solid) vs predicted (dashed)', loc='left'); a2.legend(loc='lower left', fontsize=8)
    fig.savefig(out, dpi=200); plt.close(fig)


def compliance_figure(R, out):
    rows = _grid_pairs(R, 'compliance'); labs = ['amanhoud', 'mirror50', 'ours_measured', 'ours_reference']
    fig, (a1, a2) = plt.subplots(1, 2, figsize=(11, 4.3), constrained_layout=True)
    for lab in labs:
        pts = sorted((float(k[4:]), d[lab]['metrics']['events'][0]) for k, d in rows.items()
                     if k.startswith('lift') and k[4:].replace('.', '').isdigit() and lab in d and d[lab]['metrics'])
        if not pts:
            continue
        F = np.array([p for p, _ in pts]); disp = np.array([e['max_disp_along_force_mm'] for _, e in pts])
        off = np.array([e['lifted_off'] for _, e in pts])
        a1.plot(F, disp, color=COL[lab], lw=1.3, label=SHORT[lab])
        a1.scatter(F[off], disp[off], s=40, color=COL[lab], edgecolor='white', linewidth=1.0, zorder=3)
        a1.scatter(F[~off], disp[~off], s=40, facecolor='white', edgecolor=COL[lab], linewidth=1.3, zorder=3)
    a1.set_yscale('symlog', linthresh=0.1); a1.set_xlabel('peak upward human force on link 6 (N), held 1 s')
    a1.set_ylabel('max displacement of the human point along the force (mm)')
    a1.set_title('Lift test (filled: tool left the surface)', loc='left'); a1.legend(loc='upper left', fontsize=8)
    for lab in labs:
        key = 'lift9'
        if key in rows and lab in rows[key]:
            tr = np.load(R / 'compliance' / f'{key}__{lab}' / 'trace.npz'); t = tr['time']; m = (t > 19) & (t < 30)
            a2.plot(t[m], tr['Fn_true'][m], color=COL[lab], lw=1.3, label=SHORT[lab])
    a2.axvspan(20, 22, color='#f4f4f4', zorder=-1); a2.text(20.05, 15.2, '9 N upward human force\n(0.5 s ramp, 1 s hold, 0.5 s release)',
                                                          color=TXT2, fontsize=8, va='top')
    a2.set_xlabel('time (s)'); a2.set_ylabel('normal contact force (N)'); a2.set_ylim(-0.5, 15.5)
    a2.set_title('Contact force during a 9 N lift', loc='left'); a2.legend(loc='upper right', fontsize=8)
    fig.savefig(out, dpi=200); plt.close(fig)


def main(argv=None):
    ap = argparse.ArgumentParser(); ap.add_argument('--results', type=Path, required=True)
    ap.add_argument('--out', type=Path, required=True); ap.add_argument('--only', default='')
    a = ap.parse_args(argv); a.out.mkdir(parents=True, exist_ok=True)
    R = a.results
    labs = ['amanhoud', 'ours_measured', 'ours_reference']
    if not a.only or 'nominal' in a.only:
        traces_figure({l: R / 'ablation' / f'nominal__{l}' for l in labs}, labs, a.out / 'fig1_speed_force_nominal_500Hz.png',
                      'Nominal wiping task, archived setup (500 Hz control): same task, same D = 150 Ns/m for all methods')
    if not a.only or 'nominal1k' in a.only:
        traces_figure({l: R / 'ablation' / f'ctrl1khz__{l}' for l in labs}, labs, a.out / 'fig2_speed_force_nominal_1kHz.png',
                      'Nominal wiping task, archived arm at 1 kHz control (no joint-6 chatter): same task, same D = 150 Ns/m')
    if (not a.only or 'grid' in a.only) and (R / 'evaluation').exists():
        grid_figure(R, a.out / 'fig4_grid_scatter.png')
    if (not a.only or 'mechanism' in a.only) and (a.out / 'LINEAR_MODEL.json').exists():
        mechanism_figure(a.out, a.out / 'fig3_mechanism.png')
    if (not a.only or 'compliance' in a.only) and (R / 'compliance').exists():
        compliance_figure(R, a.out / 'fig5_compliance_lift.png')
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
