"""Compact Stage12 native/fast-time aligned case table. Saved-data only."""
import argparse,json
from pathlib import Path
import numpy as np
from kuka_table_sim.stage12_evidence import rejection_records,sha

CASES=('prior120_floor6','prior120_no_floor','inward_oblique120_no_floor',
       'opposition180_no_floor','phase50_inward120_no_floor','opposition120_gentle_no_floor')


def closest(ticks,eligible=None):
    bank=np.asarray([r['actual_balances_J'][1] for r in ticks]);raw=np.asarray([r['raw_theta_J'][1] for r in ticks])
    mask=np.ones(len(ticks),bool) if eligible is None else np.asarray(eligible,bool)
    ids=np.flatnonzero(mask)
    if not len(ids):return None
    j=int(ids[np.argmin((bank-raw)[ids])]);r=ticks[j]
    return dict(time_s=float(r['t_s']),mode=r['mode'],BH_J=float(bank[j]),raw_H_switch_J=float(raw[j]),
        raw_R_H_J=float(r['reserves_J'][1]),implemented_eta_H_J=float(raw[j]-r['reserves_J'][1]),
        shaped_QP_H_J=float(r['theta_qp_J'][1]),margin_J=float(bank[j]-raw[j]),
        reserve_order=r.get('reserve_order'),reserve_age_s=r.get('reserve_age_s'),
        QP_allowed=r.get('qp_allowed'),scope='same actual settled fast-tick balance minus same-time RAW switch; no independently selected extrema')


def main():
    p=argparse.ArgumentParser(description=__doc__);p.add_argument('--root',type=Path,required=True);p.add_argument('--out',type=Path,required=True);a=p.parse_args();rows=[]
    for name in CASES:
        root=a.root/name
        summary=json.loads((root/'summary.json').read_text());cfg=json.loads((root/'config.json').read_text());config=cfg['config']
        audit=json.loads((root/'independent_stage12_audit.json').read_text());native=json.loads((root/'independent_stage12_audit_native_gravity.json').read_text())
        ticks=json.loads((root/'ticks.json').read_text());events=json.loads((root/'events.json').read_text());inputs=json.loads((root/'inputs.json').read_text());payments=json.loads((root/'transfers.json').read_text())
        rejections=rejection_records(json.loads((root/'attempts.json').read_text()))
        modes=np.asarray([r['mode'] for r in ticks]);track=modes=='Track'
        with np.load(root/'physical_log.npz') as z:
            t=z['t'].copy();te=z['t_end'].copy();bh=z['B_H'].copy();ph=z['p_H'].copy();se=z['spill_E_J'].copy();sh=z['spill_H_J'].copy();ledger=z['ledger_error'].copy()
            be=z['b_E'].copy();human=z['human_force'].copy()
        mode_native=np.repeat(modes,4);yielding=np.isin(mode_native,['Yield','TerminalYield'])
        ends=[]
        for ep in inputs:
            clear=float(ep['end_s'])+float(config['no_contact_dwell_s'])
            eligible=[r for r in ticks if r['t_s']>=clear-1e-9 and r['mode']=='Track' and abs(float(r['actual_balances_J'][1])-float(config['H_cap_J']))<=1e-12]
            ends.append(dict(name=ep['name'],input_end_s=ep['end_s'],earliest_off_plus_dwell_s=clear,
                first_actual_full_Track_after_dwell_s=eligible[0]['t_s'] if eligible else None,
                completed_rejoin_observed=any(e.get('kind')=='verified_recover_handoff_track' and float(e['time'])>=float(ep['end_s']) for e in events)))
        boundary=None
        if summary.get('first_failure')=='forecast route state/time mismatch':
            dispatches=[e for e in events if e.get('kind')=='verified_suffix_dispatch'];halt=next(e for e in reversed(events) if e.get('kind')=='halted_failed_fixture')
            strict=next(e for e in events if e.get('kind')=='strict_fixed_yield_entry');last_tick=ticks[-1]
            boundary=dict(halt_event=halt,last_verified_dispatch=dispatches[-1],strict_Yield_entry=strict,
                actual_final_native_end_s=float(te[-1]),last_recorded_fast_tick=last_tick,
                human_input_still_active=any(float(e['time_s'])-1e-9<=float(halt['time'])<float(e['end_s'])-1e-9 for e in inputs),
                input_remaining_s=max(0.,max(e['end_s'] for e in inputs)-float(halt['time'])),
                explicit_grace_flag_logged=any('grace' in k for k in last_tick),
                scope='finite logged same-input certificate ends at halt; no next command dispatched. This is not physical impossibility, a floor crossing or H guard.')
        rows.append(dict(case_id=name,run_path=str(root.resolve()),accepted_source_commit='b0aeed63a90d861d4d25dd37088f5b04c7d6e539',
            source_anchor=config.get('component_anchor_path'),source_start_s=summary['initial_time_s'],source_available_E_J=config['b_E0_J'],source_BH_J=config['B_H0_J'],
            source_reference_phase_rad=ticks[0].get('phase'),Track_force_low_N=config.get('Track_force_low_N'),
            configured_planar_K_N_m=config['planar_K_N_m'],configured_planar_D_Ns_m=config['planar_D_Ns_m'],
            direction_policy=config['planar_direction_policy'],actual_initial_direction_world=inputs[0]['initial_offset_direction_world'],
            requested_duration_s=config['maximum_s'],actual_interval_s=[float(t[0]),float(te[-1])],actual_duration_s=float(te[-1]-t[0]),
            case_outcome_passed=bool(summary.get('passed')),executed_prefix_native_audit_passed=bool(native['passed'] and audit['passed']),
            actual_final_mode=summary['final_mode'],input_window_completed=summary.get('input_window_completed'),
            H_guard_observed=audit['H_guard_observed'],actual_H_guard=audit['actual_H_guard'],
            closest_H_margin_all_actual_fast_ticks=closest(ticks),closest_H_margin_Track=closest(ticks,track),
            closest_H_margin_Track_or_Recover=closest(ticks,np.isin(modes,['Track','Recover'])),
            native_minimum_BH_J=float(bh.min()),native_minimum_BE_J=float(be.min()),native_BH_min_time_end_s=float(te[int(np.argmin(bh))]),
            native_final_balances_J=[float(be[-1]),float(bh[-1])],
            native_signed_human_work_J=float(ph.sum()*.00025),native_positive_outgoing_work_J=float(np.maximum(ph,0).sum()*.00025),
            native_incoming_positive_work_J=float(-np.minimum(ph,0).sum()*.00025),
            E_to_H_paid_J=sum(float(x['delta_J']) for x in payments),E_to_H_payment_count=len(payments),
            H_upper_spill_J=float(sh.sum()),E_upper_spill_J=float(se.sum()),
            native_max_ledger_closure_J=float(abs(ledger).max()),independent_native_max_closure_J=native['max_chronological_closure_J'],
            Yield_max_positive_pH_W=float(np.max(ph[yielding],initial=0.)),Yield_positive_outgoing_work_J=float(np.maximum(ph[yielding],0).sum()*.00025),
            post_input_dwell_fullness=ends,actual_human_inputs=audit['pulses'],
            contact_before_stop_in_Track=audit['contact_before_stop_in_Track'],contact_in_active_Track=audit['contact_in_active_Track'],
            actual_Track_below_legacy6N=audit['actual_Track_below_legacy6N'],
            actual_QP_progress_duration_s=audit['actual_QP_and_progress_duration_s'],actual_QP_peak_Nm=audit['actual_QP_peak_Nm'],
            continuous_TCP_progress_before_stop=audit['continuous_TCP_progress_before_stop'],
            actual_force_out_of_table_plane_max_N=audit['actual_max_abs_force_dot_table_normal_N'],
            actual_surface_inward_fraction=audit['planar_surface_inward_nonzero_fraction'],
            rejection_categories=rejections,actual_first_failure=summary['first_failure'],
            finite_coverage_boundary=boundary,
            physical=native['physical']['metrics'],all_native_audit_checks_passed=native['passed'],all_planar_audit_checks_passed=audit['passed'],
            source_sha256={f:sha(root/f) for f in ('physical_log.npz','ticks.json','events.json','inputs.json','config.json','summary.json','independent_stage12_audit.json')}))
    result=dict(schema='stage12-six-actual-cases-v1',cases=rows,reader=dict(path=str(Path(__file__).resolve()),sha256=sha(__file__)),
        closest_approach_definition='BH and RAW R_H+eta_H from the SAME settled actual fast tick; native minima are separately labeled. No guard inferred from independently chosen extrema.',
        comparison_scope='first four same actual source/phase, changed floor/input as declared; phase50 case changes actual geometry/phase/E source, gentle case changes ramp/hold only. All are independent freshly certified components, not a concatenated continuous mission.')
    a.out.parent.mkdir(parents=True,exist_ok=True);a.out.write_text(json.dumps(result,indent=2,allow_nan=False)+'\n')
    print(json.dumps(dict(path=str(a.out.resolve()),bytes=a.out.stat().st_size,sha256=sha(a.out),cases=[dict(case_id=r['case_id'],H_guard=r['H_guard_observed'],closest_Track_margin_mJ=None if r['closest_H_margin_Track'] is None else r['closest_H_margin_Track']['margin_J']*1e3) for r in rows])))


if __name__=='__main__':main()
