"""Figures for the QP study.

    python plot_qp.py --runs <matrix dir> --results <docs dir with QP_RESULTS.csv> --out <docs dir>
"""
import argparse, csv, gzip, json
from pathlib import Path
import numpy as np
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
import matplotlib.ticker as mt

COL = {'measured': '#f47230', 'reference': '#00b894'}           # same slots as the normal-force study
DCOL = {150.0: '#257de0', 400.0: '#6a4ce2'}
NAME = {'measured': 'Archived law (model at measured depth)', 'reference': 'Proposed law (model at commanded depth)'}
TXT, TXT2, GRID = '#191919', '#666666', '#e6e6e6'
plt.rcParams.update({'font.size': 9, 'axes.edgecolor': '#bdbdbd', 'axes.labelcolor': TXT, 'xtick.color': TXT2, 'ytick.color': TXT2,
                     'axes.titlesize': 10, 'axes.titleweight': 'bold', 'axes.titlecolor': TXT, 'axes.spines.top': False,
                     'axes.spines.right': False, 'legend.frameon': False, 'axes.grid': True, 'grid.color': GRID, 'grid.linewidth': 0.6})


def series(d):
    out = {k: [] for k in ('t', 'v', 'Fn', 'H', 'track', 'Fh')}
    with gzip.open(d / 'NATIVE.jsonl.gz', 'rt') as f:
        for line in f:
            r = json.loads(line)
            out['t'].append(r['elapsed_s']); out['v'].append(r['sphere_signed_contact_speed_end'] * 1e3); out['Fn'].append(r['Fn_N'])
            out['H'].append(r['H_J'] * 1e3); out['track'].append(r['mode'] == 'Track'); out['Fh'].append(float(np.linalg.norm(r['force'])))
    return {k: np.asarray(v) for k, v in out.items()}


def movavg(x, n=50):
    y = np.convolve(x, np.ones(n) / n, 'same'); y[:n] = np.nan; y[-n:] = np.nan; return y


def traces(runs, d, k, v, out):
    fig, axes = plt.subplots(4, 1, figsize=(10.5, 9.0), sharex=True, constrained_layout=True,
                             gridspec_kw=dict(height_ratios=[0.6, 1, 1, 1]))
    data = {}
    for law in ('measured', 'reference'):
        for q in ('on', 'off'):
            p = runs / f'{law}_D{int(d)}_k{int(k)}_v{int(v)}_qp{q}'
            if (p / 'NATIVE.jsonl.gz').exists():
                data[(law, q)] = (series(p), json.loads((p / 'EVENTS.json').read_text()))
    s0 = max((v[0] for v in data.values()), key=lambda x: x['t'][-1])  # longest run shows the whole push schedule
    axes[0].plot(s0['t'], s0['Fh'], color=TXT2, lw=1.2); axes[0].set_ylabel('human push (N)\nat link 4')
    axes[0].set_title(f'D = {d:g} Ns/m, true surface {k/1000:g} kN/m (model 38), target {v:g} mm/s, 10 N', loc='left')
    for law in ('measured', 'reference'):
        for q, ls, lw in (('on', '-', 1.3), ('off', (0, (3, 2)), 1.0)):
            if (law, q) not in data:
                continue
            s, ev = data[(law, q)]; lab = f"{'QP on' if q == 'on' else 'QP off'}: {NAME[law]}"
            tr = np.where(s['track'], 1., np.nan) if q == 'on' else 1.
            axes[1].plot(s['t'], movavg(s['v']) * tr, color=COL[law], lw=lw, ls=ls, label=lab)
            axes[2].plot(s['t'], s['Fn'] * tr, color=COL[law], lw=lw, ls=ls)
            axes[3].plot(s['t'], s['H'], color=COL[law], lw=lw, ls=ls)
            for e in ev:
                if e['type'] == 'Track_to_Brake':
                    for ax in axes[1:]:
                        ax.axvline(e['elapsed_s'], color=COL[law], lw=0.8, ls=(0, (1, 2)))
            if q == 'on' and s['t'][-1] < 10.99:
                dy = 6 if law == 'measured' else -12
                axes[3].annotate(f"QP on, {'archived' if law == 'measured' else 'proposed'}: run stopped at {s['t'][-1]:.2f} s",
                                 (s['t'][-1], s['H'][-1]), xytext=(6, dy), textcoords='offset points', fontsize=8, color=TXT)
    axes[1].axhline(v, color=TXT2, lw=0.9, ls=(0, (4, 3))); axes[2].axhline(10, color=TXT2, lw=0.9, ls=(0, (4, 3)))
    axes[3].axhline(0, color=TXT2, lw=0.9)
    axes[1].set_ylabel('tangential speed (mm/s)\n50 ms average'); axes[2].set_ylabel('normal force (N)')
    axes[3].set_ylabel('true human-account\nbalance H (mJ)'); axes[3].set_xlabel('time since the in-contact start state (s)')
    axes[1].set_title('Speed and force are drawn during Track only for QP-on runs (dotted vertical: Track to Brake)', loc='left',
                      fontweight='normal', color=TXT2)
    axes[2].set_ylim(6, 14); axes[1].legend(loc='upper right', fontsize=8, ncol=1)
    fig.savefig(out, dpi=200); plt.close(fig)


def summary(results, out):
    rows = list(csv.DictReader(open(results / 'QP_RESULTS.csv')))
    f = lambda r, k: float(r[k]) if r[k] not in ('', 'None') else np.nan
    idx = {(r['law'], float(r['d']), float(r['k']), float(r['v']), r['qp']): r for r in rows}
    fig, axes = plt.subplots(1, 3, figsize=(12, 4.2), constrained_layout=True)
    for d in (150., 400.):
        X, Y, A, B, H0, H1, stop = [], [], [], [], [], [], []
        for (law, dd, k, v, q), r in idx.items():
            if law != 'reference' or q != 'on' or dd != d:
                continue
            m = idx.get(('measured', dd, k, v, 'on'))
            if m is None:
                continue
            X.append(f(m, 'Fn_rmse_track')); Y.append(f(r, 'Fn_rmse_track')); A.append(f(m, 'arc_inband_mm')); B.append(f(r, 'arc_inband_mm'))
            H0.append(f(m, 'min_true_H_mJ')); H1.append(f(r, 'min_true_H_mJ'))
        kw = dict(s=40, color=DCOL[d], edgecolor='white', linewidth=1.0, zorder=3, label=f'D = {d:g} Ns/m ({len(X)} conditions)')
        axes[0].scatter(X, Y, **kw); axes[1].scatter(A, B, **kw); axes[2].scatter(H0, H1, **kw)
    for ax, (lo, hi), log in ((axes[0], (0.01, 30), True), (axes[1], (None, None), False), (axes[2], (None, None), False)):
        if log:
            ax.set_xscale('log'); ax.set_yscale('log')
            for axis in (ax.xaxis, ax.yaxis):
                axis.set_major_formatter(mt.FuncFormatter(lambda v_, _: f'{v_:g}'))
        lims = (lo, hi) if lo else (min(ax.get_xlim()[0], ax.get_ylim()[0]), max(ax.get_xlim()[1], ax.get_ylim()[1]))
        ax.plot(lims, lims, color=TXT2, lw=0.9, ls=(0, (4, 3)), zorder=1); ax.set_xlim(lims); ax.set_ylim(lims)
    axes[0].set_title('Normal-force RMSE in Track (N)', loc='left'); axes[0].set_xlabel('archived law'); axes[0].set_ylabel('proposed law')
    axes[0].text(0.97, 0.04, 'below the diagonal:\nproposed law better', transform=axes[0].transAxes, ha='right', fontsize=8, color=TXT2)
    axes[1].set_title('Arc wiped with |Fn - 10| <= 1 N (mm)', loc='left'); axes[1].set_xlabel('archived law'); axes[1].set_ylabel('proposed law')
    axes[1].text(0.03, 0.96, 'above the diagonal:\nproposed law wipes more', transform=axes[1].transAxes, va='top', fontsize=8, color=TXT2)
    axes[2].set_title('Minimum true human balance H (mJ)', loc='left'); axes[2].set_xlabel('archived law'); axes[2].set_ylabel('proposed law')
    axes[2].axhline(0, color='#bdbdbd', lw=0.8); axes[2].axvline(0, color='#bdbdbd', lw=0.8)
    axes[0].legend(loc='upper left', fontsize=8)
    axes[0].text(0.03, 0.80, 'Not shown: 1 pair without a Track phase\n(proposed, D=400, 26.6 kN/m, 20 mm/s:\nQP infeasible at 2 ms -> Brake)',
                 transform=axes[0].transAxes, va='top', fontsize=7.5, color=TXT2)
    axes[1].annotate('same run: no Track phase', (49, 0), xytext=(-110, 14), textcoords='offset points', fontsize=7.5, color=TXT2,
                     arrowprops=dict(arrowstyle='-', color='#bdbdbd', lw=0.8))
    fig.suptitle('QP on, matched conditions (speed 10/15/20 mm/s x true stiffness 26.6/38/49.4 kN/m)', x=0.01, ha='left', fontsize=10, color=TXT)
    fig.savefig(out, dpi=200); plt.close(fig)


def main():
    ap = argparse.ArgumentParser(); ap.add_argument('--runs', type=Path, required=True); ap.add_argument('--results', type=Path, required=True)
    ap.add_argument('--out', type=Path, required=True); a = ap.parse_args(); a.out.mkdir(parents=True, exist_ok=True)
    traces(a.runs, 150., 38000., 10., a.out / 'figQ1_traces_D150_k38_v10.png')
    traces(a.runs, 400., 38000., 10., a.out / 'figQ2_traces_D400_k38_v10.png')
    summary(a.results, a.out / 'figQ3_pairs_qp_on.png')


if __name__ == '__main__':
    main()
