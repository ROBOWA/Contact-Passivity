"""Scenario-only postrun reporting for the explicitly authorized 200mm lap.

The generic continuous runner deliberately retains its historical two-turn
criterion. This wrapper changes only that reporting criterion to one measured
turn for the named Stage8 scenario. Every other physical/demo check, genuine
H/E guard transition and absence of fallback remains mandatory. No simulation,
controller, account, native array, event or executed source is modified.
"""
import copy
import hashlib
import json
import math
from pathlib import Path


PHYSICAL=('actual_tick_native_alignment','physical_channels_finite','no_actual_floor_crossing',
    'ledger_work_and_jump_closure','Track_force_hard_band','no_unverified_dissipation_credits',
    'no_paid_transfer_in_contact','paid_jump_conservation','strict_Yield_power')
DEMO=('weak_no_meaningful_correction','medium_visible_QP_and_Track','strong_QP_then_raw_H_guard',
    'actual_paid_recovery','raw_controller_reserve_termination','terminal_fixed_Yield',
    'no_post_latch_transfer','no_post_latch_restart','ordinary_Yield_movable','terminal_Yield_movable')
PROTECTED=('physical_log.npz','initial.npz','ticks.json','events.json','inputs.json',
    'transfers.json','brake_search.json','runner_source.py','config.json')


def sha_bytes(data):return hashlib.sha256(data).hexdigest()


def _guard(kind,ticks,events):
    event=next((e for e in events if e.get('kind')==kind),None)
    if event is None or not ticks:return False,None
    i=min(range(len(ticks)),key=lambda j:abs(ticks[j]['t_s']-event['time']))
    row=ticks[i];previous=ticks[i-1] if i else None
    if abs(row['t_s']-event['time'])>1e-9:return False,event
    raw=row.get('raw_theta_J');banks=row.get('actual_balances_J')
    if raw is None or banks is None:return False,event
    channel='human' if kind=='human_guard_brake' else 'controller'
    crossed=(banks[1]<=raw[1] and banks[0]>raw[0]) if channel=='human' else banks[0]<=raw[0]
    passed=(previous is not None and previous.get('mode')=='Track' and row.get('mode')=='Brake'
        and row.get('guard')==channel and crossed and not row.get('qp_allowed',True)
        and not row.get('qp_activation',False))
    return bool(passed),event


def evaluate_stage8_one_lap(summary,ticks,events,config,alignment):
    """Pure predicate. It cannot waive any non-nominal coverage/physics failure."""
    physical=summary.get('checks',{});demo=summary.get('demo_checks',{})
    hp,h=_guard('human_guard_brake',ticks,events)
    ep,e=_guard('controller_guard_terminal_latch',ticks,events)
    strong=summary.get('episodes',{}).get('strong',{})
    strong_guard=bool(h is not None and strong and strong['start_s']<=h['time']<=strong['end_s']+.2)
    minima=summary.get('minimum_balances_J',[])
    closure=summary.get('ledger_closure_max_J',float('inf'))
    checks=dict(explicit_200mm_one_lap_scope=alignment.get('nominal_turns_before_weak_planned')==1 and
            config.get('circle',{}).get('radius_m')==.1 and config.get('circle',{}).get('period_s')==30.,
        one_measured_nominal_turn=summary.get('pre_contact_measured_turns',0.)>=.98,
        all_original_physical_checks=all(k in physical for k in PHYSICAL) and bool(physical) and
            all(v is True for v in physical.values()),
        every_other_original_demo_check=all(k in demo for k in DEMO) and
            all(v is True for k,v in demo.items() if k!='two_actual_nominal_turns'),
        original_two_turn_criterion_present='two_actual_nominal_turns' in demo,
        no_runner_failure='first_failure' in summary and summary['first_failure'] is None,
        prefix_verified=summary.get('prefix_verified') is True,
        actual_zero_floors=len(minima)==2 and all(math.isfinite(v) and v>=0 for v in minima),
        actual_signed_work_closure=math.isfinite(closure) and closure<=1e-10,
        actual_terminal_latch=summary.get('terminal_latched') is True and summary.get('final_mode')=='TerminalYield',
        genuine_strong_H_guard_from_Track=hp and strong_guard,
        first_E_guard_directly_from_Track=ep,
        no_candidate_failure_fallback=not any(e.get('kind')=='candidate_failure' for e in events),
        no_in_run_account_assignments=summary.get('no_in_run_assignments') is True)
    return dict(passed=all(checks.values()),checks=checks,
        failed_checks=[k for k,v in checks.items() if not v],
        measured_nominal_turns=summary.get('pre_contact_measured_turns'),
        H_guard_time_s=None if h is None else h['time'],E_guard_time_s=None if e is None else e['time'])


def _hashes(run):
    return {name:sha_bytes((run/name).read_bytes()) for name in PROTECTED}


def _backup_exact(path,data):
    if path.exists():
        if path.read_bytes()!=data:raise ValueError('refuse to overwrite different legacy report: '+str(path))
    else:path.write_bytes(data)


def finalize_stage8_one_lap_summary(run,*,independent_evidence=None):
    """Finalize reporting only after all authorized scenario checks pass.

Ineligible runs remain byte-for-byte unchanged. An optional independent reader
receipt must also accept the desired full sequence. Historical backups and
protected raw-data hashes make this operation reviewable and idempotent.
"""
    run=Path(run);raw=(run/'summary.json').read_bytes();summary=json.loads(raw)
    annotation=summary.get('authorized_one_lap_reporting')
    if annotation is not None:
        if sha_bytes((run/'legacy_runner_summary.json').read_bytes())!=annotation['legacy_summary_sha256']:
            raise ValueError('legacy summary backup differs from reporting receipt')
        if _hashes(run)!=annotation['protected_actual_data_sha256']:
            raise ValueError('actual data changed after reporting finalization')
        return summary
    ticks=json.loads((run/'ticks.json').read_text());events=json.loads((run/'events.json').read_text())
    config=json.loads((run/'config.json').read_text())
    invocation=json.loads(run.with_name(run.name+'_invocation.json').read_text())
    decision=evaluate_stage8_one_lap(summary,ticks,events,config,invocation.get('alignment',{}))
    if not decision['passed']:return summary
    independent=None
    if independent_evidence is not None:
        evidence_path=Path(independent_evidence);data=evidence_path.read_bytes();evidence=json.loads(data)
        matches_run=Path(evidence.get('native',{}).get('run_path','')).resolve()==run.resolve()
        if evidence.get('statuses',{}).get('desired_full_sequence_pass',{}).get('passed') is not True or not matches_run:
            return summary
        independent=dict(path=str(evidence_path),sha256=sha_bytes(data),desired_full_sequence_pass=True)
    before=_hashes(run)
    _backup_exact(run/'legacy_runner_summary.json',raw)
    checkpoint_path=run/'checkpoint.json';checkpoint_raw=checkpoint_path.read_bytes() if checkpoint_path.exists() else None
    if checkpoint_raw is not None:_backup_exact(run/'legacy_runner_checkpoint.json',checkpoint_raw)
    corrected=copy.deepcopy(summary);legacy_demo=dict(corrected['demo_checks'])
    corrected['demo_checks'].pop('two_actual_nominal_turns')
    corrected['demo_checks']['one_actual_nominal_turn']=decision['checks']['one_measured_nominal_turn']
    frozen_wrapper=run.with_name(run.name+'_sources')/'stage8_200mm_study.py'
    note=dict(schema='stage8-authorized-one-lap-reporting-v1',
        criterion='explicit user-authorized one measured nominal lap >=.98 turns; historical generic two-turn criterion remains preserved in legacy report',
        legacy_summary_sha256=sha_bytes(raw),legacy_demo_checks=legacy_demo,
        reporting_predicate=decision,protected_actual_data_sha256=before,
        frozen_executed_wrapper_sha256=sha_bytes(frozen_wrapper.read_bytes()) if frozen_wrapper.exists() else None,
        live_postrun_wrapper_sha256=sha_bytes(Path(__file__).with_name('stage8_200mm_study.py').read_bytes()),
        reporting_helper_sha256=sha_bytes(Path(__file__).read_bytes()),
        independent_reader=independent,no_dynamics_or_controller_change=True)
    corrected.update(passed=True,complete_continuous_pass=True,authorized_one_lap_reporting=note)
    temp=run/'summary.stage8-report.tmp';temp.write_text(json.dumps(corrected,indent=2)+'\n');temp.replace(run/'summary.json')
    if checkpoint_raw is not None:
        checkpoint=json.loads(checkpoint_raw);checkpoint.update(status='complete_finite_Stage8_one_lap_demo',
            complete_continuous_pass=True,report_only_adjustment='authorized one-lap criterion; legacy checkpoint bytes preserved')
        temp=run/'checkpoint.stage8-report.tmp';temp.write_text(json.dumps(checkpoint,indent=2)+'\n');temp.replace(checkpoint_path)
    after=_hashes(run)
    if after!=before:raise RuntimeError('actual data changed during report-only finalization')
    receipt=dict(schema='stage8-one-lap-report-only-receipt-v1',legacy_summary_sha256=sha_bytes(raw),
        finalized_summary_sha256=sha_bytes((run/'summary.json').read_bytes()),
        protected_actual_data_unchanged=True,protected_actual_data_sha256=after,
        reporting_predicate=decision,independent_reader=independent)
    (run/'one_lap_reporting_receipt.json').write_text(json.dumps(receipt,indent=2)+'\n')
    return corrected
