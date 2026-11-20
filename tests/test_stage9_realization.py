"""Opt-in actuator realization preserves the solver face and native route.

Synthetic solver-point injections exercise numerical rejection boundaries.
The optional archived late-source case reproduces the actual Stage9 failure;
it skips only when those local audited artifacts are absent in a fresh clone.
"""
from dataclasses import replace
import json
from pathlib import Path

import numpy as np
import pytest

from kuka_table_sim import stage9_candidate as module
from kuka_table_sim.common_brake import CommonBrakeRollout,BrakeConfig
from kuka_table_sim.continuous_demo import private_clone,state,plan_prefix,ContinuationCache
from kuka_table_sim.demo_hands import CompositeHand
from kuka_table_sim.demo_runtime import RuntimeContactLedger,batch_commit
from kuka_table_sim.dual_candidate_qp import advance_shaping
from kuka_table_sim.dual_fast_step import FastReplay,FastLimits,snapshot_signature
from kuka_table_sim.dual_ledger import LedgerConfig
from kuka_table_sim.dual_supervisor import Mode
from kuka_table_sim.paid_recovery import PaidRecovery
from kuka_table_sim.stage3_supervised_study import prepare_entry


@pytest.fixture(scope='module')
def seed():
    source,entry,_=prepare_entry();sim=entry.fork(source)
    sim.data.qfrc_actuator[:]=entry.previous;program=CompositeHand(())
    sim.power_observer=RuntimeContactLedger(sim,LedgerConfig(4.,1.,.008,9.,.008),PaidRecovery(),program)
    sim.disturbance=sim.power_observer.human.apply
    return sim


@pytest.fixture
def case(seed):
    hand=seed.power_observer.known_hand;sim=private_clone(seed,hand);s=state(sim)
    limits=FastLimits(force_low_N=6.)
    predictor=FastReplay(sim,hand=hand,normal_time_scale=1.05,limits=limits)
    truth=FastReplay(sim,hand=hand,sim_truth=True,limits=limits)
    nominal=s.previous.copy();nominal[0]+=limits.slew_Nm_s[0]*sim.timing.control_period
    return sim,s,nominal,hand,np.array([.1,.00115]),predictor,truth


def solver_point(args,projection=5e-9):
    sim,s,nominal,hand,theta,predictor,truth=args
    raw=nominal.copy();raw[0]+=projection
    soft_A,soft_upper,info=predictor.local_power_rows(s,nominal,theta)
    linear=predictor.linearize(s,nominal)
    H=module.tracking_hessian(np.diag(1./sim.arm.torque_limit**2),linear['Jlin'],
        linear['Jang'],linear['L'],10.*np.eye(3),.1)
    delta=raw-nominal
    diagnostic=dict(solver_tolerance=1e-9,torque_tolerance=1e-7,
        slack_cost_budget=1e-8,level1_optimum=0.,normalizers=[1.,1.],weights=[1.,1.],
        soft_tolerances=[1e-8,1e-8],tracking_cost=float(.5*delta@H@delta))
    row=dict(status='solved',cheap_nominal=False,torque_Nm=raw,delta_Nm=delta,
        nominal_Nm=nominal,delta_peak_Nm=float(abs(delta).max()),slack=np.zeros(2),
        affine_soft_A=soft_A,soft_intercepts=soft_upper,soft_model=info,
        diagnostics=diagnostic,elapsed_s=0.)
    return truth.replay(s,raw),row,None


def test_within_old_solver_box_tolerance_is_realized_then_native_reverified(case,monkeypatch):
    old=solver_point(case);assert old[0].accepted
    monkeypatch.setattr(module,'_legacy_candidate',lambda *a,**k:old)
    before=snapshot_signature(state(case[0]));verified,row,reason=module.realized_candidate(*case)
    assert reason is None and verified.accepted
    assert row['status']=='solved' and not row['cheap_nominal']
    evidence=row['actuator_realization'];assert evidence['changed'] and evidence['accepted']
    assert evidence['maximum_projection_Nm']==pytest.approx(5e-9)
    assert all(evidence['checks'].values())
    assert evidence['tracking_cost_change_bound']==1e-9
    assert evidence['original_plant_accepted'] and evidence['predictor_accepted']
    np.testing.assert_array_equal(row['torque_Nm'],case[2])
    np.testing.assert_array_equal(verified.trace['tau_a'],np.repeat(case[2][None],4,axis=0))
    assert snapshot_signature(state(case[0]))==before
    assert row['raw_solver_point']['torque_Nm'][0]>row['torque_Nm'][0]
    assert row['delta_peak_Nm']==0.  # still a solved candidate, never relabeled cheap


def test_unchanged_solver_point_preserves_objects_without_new_linearization(case,monkeypatch):
    old=solver_point(case,projection=0.)
    monkeypatch.setattr(module,'_legacy_candidate',lambda *a,**k:old)
    monkeypatch.setattr(case[5],'linearize',lambda *a:pytest.fail('unchanged point relinearized'))
    verified,row,reason=module.realized_candidate(*case)
    assert verified is old[0] and row is old[1] and reason is None


@pytest.mark.parametrize('reason',['qp_hard_infeasible','qp_solver_failure','qp_solved_rejected'])
def test_existing_failures_and_explicit_faults_are_preserved(case,monkeypatch,reason):
    old=(None,dict(status='explicit_fault'),reason);seen=[]
    def legacy(*a,**kw):seen.append(kw);return old
    monkeypatch.setattr(module,'_legacy_candidate',legacy)
    result=module.realized_candidate(*case,fault='timeout',retry_max_iter=None)
    assert result is not None and result[0] is old[0] and result[1] is old[1] and result[2]==reason
    assert seen==[dict(fault='timeout',retry_max_iter=None)]


def test_exact_cheap_nominal_path_is_preserved(case,monkeypatch):
    verified,row,_=solver_point(case,0.);row.update(status='solved_nominal',cheap_nominal=True)
    monkeypatch.setattr(module,'_legacy_candidate',lambda *a,**k:(verified,row,None))
    monkeypatch.setattr(case[5],'linearize',lambda *a:pytest.fail('cheap path changed'))
    actual=module.realized_candidate(*case)
    assert actual[0] is verified and actual[1] is row and actual[2] is None


@pytest.mark.parametrize('kind',['projection','lex','soft','hard','objective','inactive_slack','native_truth'])
def test_realization_rejects_without_changing_any_original_tolerance_or_actual_state(case,monkeypatch,kind):
    old=solver_point(case,projection=2e-7 if kind=='projection' else 5e-9)
    monkeypatch.setattr(module,'_legacy_candidate',lambda *a,**k:old)
    if kind=='lex':old[1]['slack'][1]=1.
    elif kind=='soft':old[1]['soft_intercepts'][1]=-1.
    elif kind=='hard':
        linear=case[5].linearize(case[1],case[2]);linear['hard_upper'][0]=-1.
        monkeypatch.setattr(case[5],'linearize',lambda *a:linear)
    elif kind=='objective':
        monkeypatch.setattr(module,'tracking_objective',lambda *a:(1e12*np.eye(7),np.zeros(7),0.,1e12*np.eye(7)))
    elif kind=='inactive_slack':old[1]['slack'][0]=1e-12
    elif kind=='native_truth':
        original=case[6].replay
        def reject(s,tau):
            r=original(s,tau)
            if np.array_equal(tau,case[2]):r.accepted=False;r.reasons=['explicit native truth rejection injection']
            return r
        monkeypatch.setattr(case[6],'replay',reject)
    before=snapshot_signature(state(case[0]));verified,row,reason=module.realized_candidate(*case)
    assert verified is None and reason=='qp_solved_rejected'
    assert row['status']=='solved' and not row['actuator_realization']['accepted']
    assert snapshot_signature(state(case[0]))==before
    assert row['diagnostics']['solver_tolerance']==1e-9
    assert row['diagnostics']['torque_tolerance']==1e-7


def test_complete_approximate_nonlinear_rejection_is_recorded_without_new_gate(case,monkeypatch):
    old=solver_point(case);monkeypatch.setattr(module,'_legacy_candidate',lambda *a,**k:old)
    original=case[5].replay
    def approximate_rejection(s,tau):
        r=original(s,tau)
        if np.array_equal(tau,case[2]):r.accepted=False;r.reasons=['explicit approximate-model rejection injection']
        return r
    monkeypatch.setattr(case[5],'replay',approximate_rejection)
    verified,row,reason=module.realized_candidate(*case)
    assert reason is None and verified.accepted
    assert not row['actuator_realization']['predictor_accepted']
    assert not row['actuator_realization']['predictor_native_acceptance_is_extra_gate']
    assert row['actuator_realization']['original_plant_accepted']


def test_archived_actual_late_source_processed_plan_equals_cert_and_strict_batch_passes():
    from kuka_table_sim.energy_state import HybridSnapshot
    from kuka_table_sim.circular_reference import make_circle_sim
    from kuka_table_sim.stage9_study import RoundsConfig,candidate_dispatch_mode
    root=Path(__file__).resolve().parents[1]/'results/stage9_constant_rounds_20261119'
    source=root/'continuous_constant10N_BH8';anchor=root/'late_dispatch_reconstruction_verified/actual_late_source.npz'
    evidence=root/'late_dispatch_realization_probe/summary.json'
    if not anchor.is_file() or not evidence.is_file():pytest.skip('local audited late-source evidence absent')
    cfg=RoundsConfig(**json.loads((source/'config.json').read_text())['config'])
    archived=json.loads(evidence.read_text());saved=HybridSnapshot.load(anchor)
    with np.load(anchor) as z:BH=float(z['B_H'])
    sim=saved.fork(make_circle_sim(record=False));sim.data.qfrc_actuator[:]=saved.previous
    hand=CompositeHand.from_dict(json.loads((source/'entry_Yield.json').read_text())['actual_program'])
    sim.power_observer=RuntimeContactLedger(sim,LedgerConfig(float(saved.energy),1.,BH,9.,.008),PaidRecovery(),hand)
    sim.disturbance=sim.power_observer.human.apply
    raw=np.array([.12171520500864595,.00115]);theta=raw.copy();thetas=[];raws=[]
    for k in range(10):
        t=float(sim.data.time)+.001*k
        if t>=archived['packet']['available_at']-1e-9:raw=np.asarray(archived['packet']['raw_J'])
        if k:theta=advance_shaping(theta,raw,np.array([cfg.gamma_E_J_s,cfg.gamma_H_J_s]),.001)
        thetas.append(theta.copy());raws.append(raw.copy())
    planned,error=plan_prefix(sim,hand,10,thetas,cfg,mode=Mode.TRACK,raw_thresholds=raws,
        candidate_fn=module.realized_candidate)
    assert error is None,error
    assert len(planned['commands'])==10
    changed=[r['qp']['actuator_realization'] for r in planned['rows'] if 'actuator_realization' in r['qp']]
    assert changed and all(r['accepted'] and all(r['checks'].values()) for r in changed)
    built,error=ContinuationCache().build(sim,hand,planned['commands'],cfg)
    assert error is None,error
    cert=built['cert'];np.testing.assert_array_equal(cert.commands[:10],planned['commands'])
    sim.power_observer.known_hand=built['program'];sim.power_observer.human.force_fn=built['program']
    actual=batch_commit(sim,cert,0,10,policy_modes=[candidate_dispatch_mode(r) for r in planned['rows']],
        pending_commands=cert.commands[:10])
    assert actual.native_steps==40
    assert snapshot_signature(state(sim))==snapshot_signature(cert.snapshots[10])
    np.testing.assert_array_equal(actual.native_rows[-1]['tau_a'],planned['commands'][-1])
