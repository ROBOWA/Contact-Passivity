"""Pre-registered metrics for the QP study (see PRE_REGISTRATION.md).

    python analyze_qp.py --runs <matrix dir> --out <docs dir>
"""
import argparse, csv, gzip, json, math
from pathlib import Path
import numpy as np

CENTRE = np.array([0.55, 0.0]); FREF = 10.; BAND = 1.; T0 = 0.2
GUARD_CAUSES = {'H_CURRENT_GUARD', 'C_CURRENT_GUARD', 'C_NOMINAL_PREDICTED_GUARD'}


def stream(path):
    with gzip.open(path, 'rt') as f:
        for line in f:
            yield json.loads(line)


def run_metrics(d):
    res = json.loads((d / 'RESULT.json').read_text()); ev = json.loads((d / 'EVENTS.json').read_text())
    fin = json.loads((d / 'C_FINAL.json').read_text())
    t, Fn, mode, H, C, arc, loaded = [], [], [], [], [], [], []
    for r in stream(d / 'NATIVE.jsonl.gz'):
        t.append(r['elapsed_s']); Fn.append(r['Fn_N']); mode.append(r['mode'] == 'Track'); H.append(r['H_J']); C.append(r['C_J'])
        a = np.asarray(r['sphere_contact_point'][:2]) - CENTRE; b = np.asarray(r['sphere_contact_point_end'][:2]) - CENTRE
        dphi = math.atan2(a[0] * b[1] - a[1] * b[0], float(a @ b))
        arc.append(dphi * 0.5 * (np.linalg.norm(a) + np.linalg.norm(b)))
        loaded.append(r['Fn_N'] > 0 and r['sphere_gap_end'] < 0)
    t, Fn, track, H, C, arc, loaded = map(np.asarray, (t, Fn, mode, H, C, arc, loaded))
    w = track & (t >= T0) & loaded; inband = w & (np.abs(Fn - FREF) <= BAND)
    dq, changed, failures, causes = [], 0, 0, {}
    n_track = 0
    for c in stream(d / 'CONTROLS.jsonl.gz'):
        q = c['qp']
        # A QP rejection is logged in the control that enters Brake, so count it in any mode;
        # ordinary Brake steps carry the placeholder cause CONTINUING_BRAKE.
        if not q.get('accepted', True) and q.get('cause') != 'CONTINUING_BRAKE':
            causes[q.get('cause')] = causes.get(q.get('cause'), 0) + 1
            if q.get('cause') not in GUARD_CAUSES:
                failures += 1
        if c['mode'] != 'Track':
            continue
        n_track += 1; diff = np.asarray(c['torque']) - np.asarray(c['nominal']); dq.append(float(np.linalg.norm(diff)))
        changed += int(np.max(np.abs(diff)) > 1e-6)
    brake = [e for e in ev if e['type'] == 'Track_to_Brake']
    stop = [e for e in ev if e['type'] != 'Track_to_Brake']
    viol = None
    if stop:
        det = stop[-1].get('detail') or stop[-1].get('details') or {}
        viol = det.get('violations') if isinstance(det, dict) else None
    elif res.get('failure') and '[' in str(res['failure'].get('message', '')):
        viol = [x.strip(" '") for x in str(res['failure']['message']).split('[', 1)[1].split(']')[0].split(',')]
    budget_fail = any(e['type'] == 'EXECUTED_BRAKE_BUDGET_FAILURE' for e in ev)
    return dict(
        law=fin['law'], d=fin['d_N_s_m'], k=fin['plant_k_N_m'], v=fin['speed_mm_s'], qp='on' if fin['qp_enabled'] else 'off',
        status=res['status'], end_s=res['actual_sim_s'], completed=res['actual_sim_s'] >= 11 - 1e-9,
        stop_cause=(stop[-1]['type'] if stop else str((res.get('failure') or {}).get('message', '')).split('[')[0].strip(':')
                    if not res['actual_sim_s'] >= 11 - 1e-9 else ''),
        stop_violations=','.join(viol) if viol else '',
        brake_s=brake[0]['elapsed_s'] if brake else None, brake_cause=brake[0]['cause'] if brake else '',
        track_s=float(track.sum()) * 1e-3,
        Fn_rmse_track=float(np.sqrt(np.mean((Fn[w] - FREF) ** 2))) if w.any() else None,
        Fn_inband_frac=float(inband.sum() / max(w.sum(), 1)),
        Fn_peak=float(Fn.max()), Fn_min_track=float(Fn[w].min()) if w.any() else None,
        arc_inband_mm=float(arc[inband].sum() * 1e3), arc_track_mm=float(arc[track].sum() * 1e3),
        min_true_H_mJ=float(min(H.min(), res['min_H_J'])) * 1e3, human_out_J=res['actual_human_output_J'],
        H_spill_J=res['H_spill_J'], min_C_J=res['min_C_J'], C_closure_J=res['C_closure_J'], H_closure_J=res['H_closure_J'],
        brake_budget_failure=budget_fail, qp_failures=failures, qp_reject_causes=json.dumps(causes),
        qp_dtau_rms_Nm=float(np.sqrt(np.mean(np.square(dq)))) if dq else None, qp_changed_frac=changed / max(n_track, 1),
    )


def main():
    ap = argparse.ArgumentParser(); ap.add_argument('--runs', type=Path, required=True); ap.add_argument('--out', type=Path, required=True)
    a = ap.parse_args(); a.out.mkdir(parents=True, exist_ok=True)
    rows = []
    for d in sorted(p for p in a.runs.iterdir() if p.is_dir() and (p / 'RESULT.json').exists() and (p / 'C_FINAL.json').exists()):
        m = run_metrics(d); m['tag'] = d.name; rows.append(m)
    keys = ['tag'] + [k for k in rows[0] if k != 'tag']
    with open(a.out / 'QP_RESULTS.csv', 'w', newline='') as f:
        wr = csv.DictWriter(f, fieldnames=keys); wr.writeheader()
        for r in rows:
            wr.writerow({k: (f'{v:.6g}' if isinstance(v, float) else v) for k, v in r.items()})
    idx = {(r['law'], r['d'], r['k'], r['v'], r['qp']): r for r in rows}
    pairs = []
    for (law, d, k, v, q), r in idx.items():
        if law != 'reference':
            continue
        b = idx.get(('measured', d, k, v, q))
        if b:
            pairs.append(dict(d=d, k=k, v=v, qp=q, ref=r, arc=b))
    def verdict(qp):
        P = [p for p in pairs if p['qp'] == qp]
        fn = [p for p in P if p['ref']['Fn_rmse_track'] is not None and p['arc']['Fn_rmse_track'] is not None]
        return dict(n=len(P), fn_better=sum(p['ref']['Fn_rmse_track'] < p['arc']['Fn_rmse_track'] for p in fn),
                    inband_not_lower=sum(p['ref']['arc_inband_mm'] >= p['arc']['arc_inband_mm'] for p in P),
                    fn_ratio_median=float(np.median([p['ref']['Fn_rmse_track'] / p['arc']['Fn_rmse_track'] for p in fn])) if fn else None)
    ref_on = [r for r in rows if r['law'] == 'reference' and r['qp'] == 'on']
    h1 = dict(n=len(ref_on), min_true_H_positive=sum(r['min_true_H_mJ'] > 0 for r in ref_on),
              no_budget_failure=sum(not r['brake_budget_failure'] for r in ref_on), no_qp_failure=sum(r['qp_failures'] == 0 for r in ref_on))
    summary = dict(n_runs=len(rows), H1_protection_proposed_qp_on=h1, H2_H3_qp_on=verdict('on'), qp_off_pairs=verdict('off'),
                   stops={r['tag']: (r['end_s'], r['stop_cause'], r['stop_violations']) for r in rows if not r['completed']})
    (a.out / 'QP_SUMMARY.json').write_text(json.dumps(summary, indent=1) + '\n')
    T = ['# QP study: every run\n\nTrack force RMSE uses Track samples with t >= 0.2 s; arc in band: contact-point arc while |Fn - 10| <= 1 N.\n']
    for q in ('on', 'off'):
        T.append(f'\n## QP {q}\n\n| D | k_s (kN/m) | v (mm/s) | law | Track Fn RMSE (N) | in band | arc in band (mm) | Brake at (s) | end (s) | stop | min true H (mJ) | robot-to-human work (J) |\n'
                 '|---:|---:|---:|---|---:|---:|---:|---:|---:|---|---:|---:|\n')
        for r in sorted((r for r in rows if r['qp'] == q), key=lambda r: (r['d'], r['k'], r['v'], r['law'])):
            fmt = lambda v, n=3: '-' if v is None else f'{v:.{n}f}'
            stop = '' if r['completed'] else f"{r['stop_cause'].replace('NO_ADMISSIBLE_CONTINUING_BRAKE', 'Brake rejected')} {r['stop_violations']}".strip()
            T.append(f"| {r['d']:g} | {r['k']/1000:g} | {r['v']:g} | {r['law']} | {fmt(r['Fn_rmse_track'])} | {r['Fn_inband_frac']:.2f} | "
                     f"{r['arc_inband_mm']:.1f} | {fmt(r['brake_s'], 2)} | {r['end_s']:.2f} | {stop} | {r['min_true_H_mJ']:.2f} | {r['human_out_J']:.4f} |\n")
    (a.out / 'TABLES_QP.md').write_text(''.join(T))
    print(json.dumps({k: v for k, v in summary.items() if k != 'stops'}, indent=1))
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
