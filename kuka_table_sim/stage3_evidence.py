"""Read-only evidence checks plus a compact review JSON for Stage 3 fixtures.

python -m kuka_table_sim.stage3_evidence --results results/stage3-NEW --out docs/NEW.json
This command runs no simulations and does not turn finite tests into a proof.
"""
import argparse
import hashlib
import json
from pathlib import Path

import numpy as np

from .dual_candidate_study import write


def collect(root):
    root=Path(root)
    names=['weak','medium','strong','terminal','hard','timeout','reject','zero']
    cases={n:json.loads((root/n/'summary.json').read_text()) for n in names}
    ticks={n:json.loads((root/n/'ticks.json').read_text()) for n in names if n!='zero'}
    checks={}
    checks['all_seven_in_domain_cases_complete']=all(cases[n]['completed'] for n in names if n!='zero')
    checks['weak_zero_correction_track']=cases['weak']['final_mode']=='Track' and cases['weak']['qp_delta_peak_Nm']<1e-4
    checks['medium_applied_intervention_without_brake']=cases['medium']['final_mode']=='Track' and cases['medium']['intervention_fraction']>0
    checks['stronger_physical_hand']=cases['strong']['hand']['K_N_m']>cases['medium']['hand']['K_N_m']>cases['weak']['hand']['K_N_m']
    checks['strong_intervention_then_human_guard']=cases['strong']['track_steps']>0 and cases['strong']['intervention_fraction']>0 and any(r.get('guard')=='human' and r.get('dispatched_phase')=='Delay' for r in ticks['strong'])
    checks['terminal_controller_guard_permanent_latch']=cases['terminal']['terminal_latched'] and cases['terminal']['final_mode']=='TerminalYield' and all(cases['terminal']['terminal_rejoin_refill_denied'])
    checks['both_variants_strict_yield_power']=all(cases[n]['yield']['max_positive_p_H_W']<=1e-7 and cases[n]['yield']['positive_human_work_J']<=1e-10 for n in ['strong','terminal'])
    checks['both_variants_coast_subtracted_deflection']=all(cases[n]['yield']['coast_subtracted_deflection_m']>.001 for n in ['strong','terminal'])
    checks['same_entry_nohand_counterparts_keep_floors']=all(cases[n]['yield']['nohand']['no_floor_crossing'] for n in ['strong','terminal'])
    checks['release_and_quiet_settling']=all(np.linalg.norm(cases[n]['yield']['final_hand_force_N'])==0 and cases[n]['yield']['quiet_tail_duration_s']>.7 for n in ['strong','terminal'])
    checks['actual_checks_all_pass']=all(all(cases[n]['checks'].values()) for n in names if n!='zero')
    for name,reason in [('hard','qp_hard_infeasible'),('timeout','qp_timeout'),('reject','qp_solved_rejected')]:
        phases=[r.get('dispatched_phase') for r in ticks[name]]
        faultrows=[r for r in ticks[name] if r.get('fault')==reason]
        checks[name+'_distinct_verified_backup']=bool(faultrows) and all(p in phases for p in ['Delay','Brake','Yield']) and cases[name]['track_steps']==1
        checks[name+'_discarded_candidate_not_applied']=bool(faultrows) and all(r.get('dispatched_phase')=='Delay' for r in faultrows)
    checks['zero_BH_explicit_failure_without_apply']=not cases['zero']['completed'] and cases['zero']['applied_steps']==0 and cases['zero']['first_failure']['kind']=='human_floor'
    checks['nonzero_scheduled_latency']=all(any(e['kind']=='reserve_scheduled' and e['available_at']-e['sampled_at']>=.002-1e-9 for e in json.loads((root/n/'events.json').read_text())) for n in ['strong','terminal'])
    compact={}
    keys=['completed','initial_ledger','initial_reserves_J','first_failure','track_steps',
        'physical_duration_s','final_mode','latch_time_s','yield_entry_time_s','minimum_balances_J',
        'E_c_final_J','B_H_final_J','qp_statuses','intervention_fraction','qp_delta_peak_Nm',
        'track_path_RMS_m','track_force_RMS_N','actual_vs_verified_prefix_error_max_J',
        'model_prefix_debit_error_max_J','ledger_closure_max_J','slew_peak_Nm_s','wall_seconds','yield']
    for n,d in cases.items():compact[n]={k:d[k] for k in keys if k in d}
    artifacts=[]
    for n in names:
        for filename in ['initial.npz','summary.json','physical_log.npz','ticks.json','events.json','yield_entry.npz','yield_nohand_counterpart.npz']:
            path=root/n/filename
            if path.exists():artifacts.append(dict(path=str(path),bytes=path.stat().st_size,
                sha256=hashlib.sha256(path.read_bytes()).hexdigest()))
    return dict(passed=all(checks.values()),checks=checks,cases=compact,artifacts=artifacts,
        evidence_scope='Finite resolved 0.25ms original-model deterministic simulation checks, not continuous/robust/indefinite certification',
        source_base_commit='10ad57b2334b0bcfa1e5066a0814c69f3cb92321',
        thresholds='raw paired guards before QP; eta_E/H empirical; no uniform mismatch/latency bound proof',
        preserved_counterexample='Pilot terminal surplus0.5mJ: nohand piY comparison Ec_min0.998887297J<Emin1J; final independent initialization surplus2mJ, etaE3mJ. No in-run reset.',
        remaining_scope='Recover/refill/rejoin and integrated multi-push are subsequent stage')


def main(argv=None):
    p=argparse.ArgumentParser(description=__doc__);p.add_argument('--results',type=Path,required=True)
    p.add_argument('--out',type=Path,required=True);a=p.parse_args(argv)
    report=collect(a.results);write(a.out,report)
    print(json.dumps(dict(passed=report['passed'],checks=report['checks']),indent=2))
    return 0 if report['passed'] else 2


if __name__=='__main__':raise SystemExit(main())
