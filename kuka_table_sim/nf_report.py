"""Aggregate the normal-force study runs: full CSV, pre-registered verdicts, summary JSON.

    python -m kuka_table_sim.nf_report --results results/normal-force-tracking --out docs/normal_force_tracking_20261204
"""
from __future__ import annotations
import argparse, csv, json, math
from pathlib import Path
import numpy as np

GRIDS = ['ablation', 'evaluation', 'grid_1khz', 'extras', 'compliance', 'realistic_extra', 'posthoc', 'teammate']
COLS = ['Fn_rmse', 'Fn_mean', 'Fn_std', 'Fn_p95_abs', 'Fn_max_abs', 'Fn_meas_rmse', 'speed_mean', 'speed_rmse',
        'radius_rms_mm', 'sweep_deg_window', 'contact_frac_window', 'first_contact_peak_N', 'settle_s', 'slew_frac']


def collect(root):
    rows = []
    for grid in GRIDS:
        for p in sorted((root / grid).glob('*/result.json')):
            r = json.loads(p.read_text()); c = r['condition']; m = r['metrics'] or {}
            key, lab = c['tag'].rsplit('__', 1)
            row = dict(grid=grid, key=key, label=lab, status=r['status'], method=c['method'], ff_eval=c['ff_eval'],
                       plant_k_N_m=c['plant_k_N_m'], target_force_N=c['target_force_N'], speed_mm_s=c['speed_m_s'] * 1e3,
                       mu=c['mu_plant'], control_hz=1000 // int(c['control_period_ticks']),
                       robot='realistic' if c.get('robot') else 'archived', surface=json.dumps(c.get('surface')) if c.get('surface') else '',
                       failure=(r['failure'] or {}).get('reason', ''))
            for k in COLS:
                row[k] = m.get(k)
            for i, ev in enumerate(m.get('events', []) or []):
                for k, v in ev.items():
                    row[f'ev{i}_{k}'] = v
            rows.append(row)
    return rows


def by(rows, grid):
    out = {}
    for r in rows:
        if r['grid'] == grid:
            out.setdefault(r['key'], {})[r['label']] = r
    return out


def verdict(rows, grid, ours='ours_reference', base='amanhoud'):
    table = by(rows, grid); res = []
    for key, d in sorted(table.items()):
        o, b = d.get(ours), d.get(base)
        ok_runs = bool(o and b and o['status'] == 'COMPLETE' and b['status'] == 'COMPLETE')
        if ok_runs:
            fn = o['Fn_rmse'] < b['Fn_rmse']; sp = o['speed_rmse'] < b['speed_rmse']
            rad = (o['radius_rms_mm'] or math.inf) < (b['radius_rms_mm'] or math.inf)
            con = o['contact_frac_window'] >= b['contact_frac_window'] - 0.01
        else:
            fn = sp = rad = con = False
        res.append(dict(key=key, runs_ok=ok_runs, fn=fn, speed=sp, radius=rad, contact=con, all=fn and sp and rad and con,
                        fn_ratio=o['Fn_rmse'] / b['Fn_rmse'] if ok_runs else None,
                        speed_ratio=o['speed_rmse'] / b['speed_rmse'] if ok_runs else None,
                        radius_ratio=(o['radius_rms_mm'] / b['radius_rms_mm']) if ok_runs and b['radius_rms_mm'] else None,
                        ours_Fn=o['Fn_rmse'] if o else None, base_Fn=b['Fn_rmse'] if b else None,
                        ours_speed=o['speed_rmse'] if o else None, base_speed=b['speed_rmse'] if b else None))
    n = len(res)
    def med(k):
        v = [x[k] for x in res if x[k] is not None]
        return float(np.median(v)) if v else None
    def rng(k):
        v = [x[k] for x in res if x[k] is not None]
        return [float(min(v)), float(max(v))] if v else None
    return dict(grid=grid, ours=ours, base=base, n=n, wins_all=sum(x['all'] for x in res), wins_fn=sum(x['fn'] for x in res),
                wins_speed=sum(x['speed'] for x in res), wins_radius=sum(x['radius'] for x in res),
                contact_ok=sum(x['contact'] for x in res), runs_ok=sum(x['runs_ok'] for x in res),
                median_fn_ratio=med('fn_ratio'), range_fn_ratio=rng('fn_ratio'), median_speed_ratio=med('speed_ratio'),
                range_speed_ratio=rng('speed_ratio'), median_radius_ratio=med('radius_ratio'),
                losses=[x for x in res if not x['all']], per_condition=res)


def compliance_summary(rows):
    table = by(rows, 'compliance'); out = {}
    for key, d in table.items():
        for lab, r in d.items():
            out.setdefault(lab, {})[key] = {k: r.get(k) for k in r if k.startswith('ev0_')} | dict(status=r['status'])
    thresholds = {}
    for lab, d in out.items():
        lifts = sorted((float(k[4:]), v) for k, v in d.items() if k.startswith('lift') and k[4:].replace('.', '').isdigit())
        lifted = [p for p, v in lifts if v.get('ev0_lifted_off')]
        held = [p for p, v in lifts if not v.get('ev0_lifted_off')]
        thresholds[lab] = dict(max_force_without_liftoff_N=max(held) if held else None,
                               min_force_with_liftoff_N=min(lifted) if lifted else None)
    return dict(per_method=out, liftoff_bracket=thresholds)


LAB = {'amanhoud': 'Amanhoud (baseline)', 'mirror50': 'Amanhoud + our drag FF', 'ours_measured': 'Ours, archived law',
       'ours_reference': 'Ours, proposed law'}
ORDER = ['amanhoud', 'mirror50', 'ours_measured', 'ours_reference']


def f(v, nd=3):
    return '-' if v is None else (f'{v:.{nd}f}' if isinstance(v, float) else str(v))


def tables(rows, root, docs):
    T = []; idx = {(r['grid'], r['key'], r['label']): r for r in rows}
    def method_table(title, grid, key, extra=''):
        T.append(f'### {title}\n\n| Method | Fn RMSE (N) | Fn mean (N) | Fn p95 abs err (N) | speed mean (mm/s) | speed RMSE (mm/s) | radius RMS (mm) | slew-limited ticks |{extra}\n|---|---:|---:|---:|---:|---:|---:|---:|\n')
        for lab in ORDER:
            r = idx.get((grid, key, lab))
            if r:
                T.append(f"| {LAB[lab]} | {f(r['Fn_rmse'])} | {f(r['Fn_mean'])} | {f(r['Fn_p95_abs'])} | {f(r['speed_mean'], 2)} | "
                         f"{f(r['speed_rmse'], 2)} | {f(r['radius_rms_mm'], 3)} | {f(r['slew_frac'], 2)} |\n")
        T.append('\n')
    method_table('Nominal task, archived arm, 500 Hz control', 'ablation', 'nominal')
    method_table('Nominal task, archived arm, 1 kHz control', 'ablation', 'ctrl1khz')
    method_table('Addendum-1 arm (friction stalls every method), nominal task, 500 Hz', 'realistic_extra', 'R500_nominal')
    method_table('Addendum-1 arm (friction stalls every method), nominal task, 1 kHz', 'realistic_extra', 'R1k_nominal')
    for name in ['offset+0.1mm', 'offset-0.1mm', 'wave50um_20mm', 'wave50um_80mm']:
        method_table(f'Geometry stress test ({name}) on the stalled Addendum-1 arm, 1 kHz', 'realistic_extra', f'R1k_surface_{name}')
    T.append('### Noise seeds (archived arm, 500 Hz, nominal task)\n\n| Method | FT noise 0.01 N: Fn RMSE mean (min-max) | FT noise 0.05 N: Fn RMSE mean (min-max) |\n|---|---|---|\n')
    for lab in ORDER:
        cells = []
        for sig in ('0.01', '0.05'):
            v = [r['Fn_rmse'] for r in rows if r['grid'] == 'extras' and r['label'] == lab and r['key'].startswith(f'noise{sig}_')]
            cells.append(f'{np.mean(v):.3f} ({min(v):.3f}-{max(v):.3f}), n={len(v)}' if v else '-')
        T.append(f'| {LAB[lab]} | {cells[0]} | {cells[1]} |\n')
    T.append('\n### Post-hoc (not pre-registered): estimator bias bound scaled with target force (9 N / 6 N at 15 N)\n\n'
             '| Cell (k_s = 26,600 N/m, 15 N) | arm | Amanhoud + drag FF | proposed, bound 6 N (pre-registered) | proposed, bound 9 N |\n|---|---|---:|---:|---:|\n')
    for r in sorted([r for r in rows if r['grid'] == 'posthoc'], key=lambda r: r['key']):
        arm = 'realistic 1 kHz' if r['key'].startswith('R1k_') else 'archived 500 Hz'
        base_key = r['key'].replace('_betascaled', ''); grid = 'realistic_grid' if arm.startswith('realistic') else 'evaluation'
        m = idx.get((grid, base_key, 'mirror50')); o = idx.get((grid, base_key, 'ours_reference'))
        T.append(f"| {base_key.replace('R1k_', '')} | {arm} | {f(m['Fn_rmse']) if m else '-'} | {f(o['Fn_rmse']) if o else '-'} | {f(r['Fn_rmse'])} |\n")
    for grid, title in [('evaluation', 'archived arm, 500 Hz'), ('grid_1khz', 'archived arm, 1 kHz')]:
        v = verdict(rows, grid)
        if not v['n']:
            continue
        T.append(f'### Per-condition Fn and speed RMSE, {title} (proposed law vs Amanhoud baseline; mirror50 for reference)\n\n'
                 '| k_s (kN/m) | F (N) | v (mm/s) | mu | Fn: Amanhoud | Fn: +drag FF | Fn: archived law | Fn: proposed | speed RMSE: Amanhoud | speed RMSE: proposed | baseline mean speed (mm/s) | all 3 better |\n'
                 '|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|:---:|\n')
        table = by(rows, grid)
        for key in sorted(table, key=lambda k: [float(x[1:]) if x[1:].replace('.', '').isdigit() else x for x in k.replace('C1k_', '').split('_')]):
            d = table[key]; pc = next(x for x in v['per_condition'] if x['key'] == key)
            a, m, om, o = (d.get(l) for l in ORDER)
            if not all(x and x['status'] == 'COMPLETE' for x in (a, m, om, o)):
                T.append(f'| {key} | (incomplete) |\n'); continue
            parts = key.replace('C1k_', '').split('_')
            T.append(f"| {parts[0][1:]} | {parts[1][1:]} | {parts[2][1:]} | {parts[3][2:]} | {f(a['Fn_rmse'], 4)} | {f(m['Fn_rmse'], 4)} | {f(om['Fn_rmse'], 4)} | "
                     f"**{f(o['Fn_rmse'], 4)}** | {f(a['speed_rmse'], 2)} | {f(o['speed_rmse'], 2)} | {f(a['speed_mean'], 1)} | {'yes' if pc['all'] else 'NO'} |\n")
        T.append('\n')
    (docs / 'TABLES.md').write_text('# Generated tables (nf_report)\n\n' + ''.join(T))


def main(argv=None):
    ap = argparse.ArgumentParser(); ap.add_argument('--results', type=Path, required=True)
    ap.add_argument('--out', type=Path, required=True); a = ap.parse_args(argv)
    rows = collect(a.results)
    keys = sorted({k for r in rows for k in r}, key=lambda k: (k.startswith('ev'), k))
    lead = ['grid', 'key', 'label', 'status', 'method', 'ff_eval', 'plant_k_N_m', 'target_force_N', 'speed_mm_s', 'mu',
            'control_hz', 'robot', 'surface'] + COLS
    keys = lead + [k for k in keys if k not in lead]
    with open(a.out / 'GRID_RESULTS.csv', 'w', newline='') as f:
        w = csv.DictWriter(f, fieldnames=keys); w.writeheader()
        for r in rows:
            w.writerow({k: (f'{v:.6g}' if isinstance(v, float) else v) for k, v in r.items()})
    summary = dict(n_runs=len(rows), failed=[(r['grid'], r['key'], r['label'], r['failure']) for r in rows if r['status'] != 'COMPLETE'])
    for grid in ('evaluation', 'grid_1khz'):
        if any(r['grid'] == grid for r in rows):
            summary[grid] = {f'{o}_vs_{b}': verdict(rows, grid, o, b) for o, b in
                             [('ours_reference', 'amanhoud'), ('ours_reference', 'mirror50'), ('ours_measured', 'amanhoud'),
                              ('ours_reference', 'ours_measured')]}
    if any(r['grid'] == 'compliance' for r in rows):
        summary['compliance'] = compliance_summary(rows)
    for grid in ('ablation', 'extras', 'realistic_extra'):
        summary[grid] = {f"{r['key']}__{r['label']}": {k: r.get(k) for k in ('status', 'Fn_rmse', 'Fn_mean', 'speed_rmse', 'radius_rms_mm',
                                                                                'contact_frac_window', 'slew_frac', 'first_contact_peak_N')}
                         for r in rows if r['grid'] == grid}
    (a.out / 'SUMMARY.json').write_text(json.dumps(summary, indent=1, default=float) + '\n')
    tables(rows, a.results, a.out)
    print('runs', len(rows), 'failed', len(summary['failed']))
    for grid in ('evaluation', 'grid_1khz'):
        if grid in summary:
            for name, v in summary[grid].items():
                print(f"{grid:15s} {name:32s} n={v['n']:2d} runs_ok={v['runs_ok']:2d} all={v['wins_all']:2d} fn={v['wins_fn']:2d} "
                      f"speed={v['wins_speed']:2d} radius={v['wins_radius']:2d} contact_ok={v['contact_ok']:2d} "
                      f"med_fn_ratio={v['median_fn_ratio']} range={v['range_fn_ratio']} med_speed_ratio={v['median_speed_ratio']}")
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
