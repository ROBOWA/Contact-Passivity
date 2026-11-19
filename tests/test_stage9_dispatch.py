"""Small solved corrections remain candidates; no physical tolerance is relaxed."""
import numpy as np
import pytest
from kuka_table_sim.stage9_study import candidate_dispatch_mode


@pytest.mark.parametrize('delta',[0.,5e-12,5e-10,5e-9,1e-6,.1])
def test_reporting_or_roundoff_epsilon_does_not_relabel_a_solved_QP(delta):
    assert candidate_dispatch_mode(dict(qp_status='solved',qp_delta_peak_Nm=delta))=='candidate'


def test_only_exact_cheap_zero_witness_is_nominal():
    assert candidate_dispatch_mode(dict(qp_status='solved_nominal',qp_delta_peak_Nm=0.))=='nominal'
    with pytest.raises(ValueError):candidate_dispatch_mode(dict(qp_status='solved_nominal',qp_delta_peak_Nm=5e-12))


def test_native_micro_correction_rejects_nominal_label_and_accepts_verified_candidate():
    from kuka_table_sim.stage3_supervised_study import prepare_entry
    from kuka_table_sim.continuous_demo import private_clone,state,physical_nominal
    from kuka_table_sim.demo_runtime import RuntimeContactLedger,batch_commit,BatchRejected
    from kuka_table_sim.demo_hands import CompositeHand
    from kuka_table_sim.paid_recovery import PaidRecovery
    from kuka_table_sim.dual_ledger import LedgerConfig
    from kuka_table_sim.common_brake import BrakeConfig,CommonBrakeRollout
    from kuka_table_sim.compliant_yield import apply_torque_limits
    from kuka_table_sim.recovery_certificate import RouteIdentity,certify_route
    from kuka_table_sim.dual_fast_step import snapshot_signature
    source,snap,_=prepare_entry();sim=snap.fork(source);sim.data.qfrc_actuator[:]=snap.previous
    hand=CompositeHand(())
    sim.power_observer=RuntimeContactLedger(sim,LedgerConfig(4.,1.,.008,9.,.008),PaidRecovery(),hand)
    sim.disturbance=sim.power_observer.human.apply
    common=CommonBrakeRollout(sim,hand=hand,config=BrakeConfig(yield_duration_s=.08))
    s=state(sim);request,_=physical_nominal(sim,s,common)
    nominal=apply_torque_limits(request,s.previous,sim.arm.torque_limit,np.asarray(common.config.limits.slew_Nm_s),.001)
    wanted=nominal.copy();wanted[0]+=5e-9
    cert=certify_route(common,s,wanted[None],identity=RouteIdentity.capture(common,
        hand_trace_id=hand.fingerprint(),reference_id='explicit-micro-correction-test',pending_id='one-step'),
        prefix_phase='Track',ledger_independent_policy=True)
    assert cert.feasible,cert.first_failure
    before=snapshot_signature(state(sim))
    with pytest.raises(BatchRejected,match='causal controller/reference'):
        batch_commit(sim,cert,0,1,policy_modes=['nominal'])
    assert snapshot_signature(state(sim))==before
    actual=private_clone(sim,hand)
    row=dict(qp_status='solved',qp_delta_peak_Nm=float(abs(wanted-nominal).max()))
    result=batch_commit(actual,cert,0,1,policy_modes=[candidate_dispatch_mode(row)])
    assert result.native_steps==4
    np.testing.assert_array_equal(actual.power_observer.arrays()['tau_a'],np.repeat(wanted[None],4,axis=0))
    assert snapshot_signature(state(actual))==snapshot_signature(cert.snapshots[1])
