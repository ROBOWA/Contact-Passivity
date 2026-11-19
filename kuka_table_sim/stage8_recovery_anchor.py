"""Read the audited Stage-7 endpoint and reconstruct its causal bookkeeping.

The trusted local HybridSnapshot is produced by stage7_recovery_probe after
bit-identical native replay and zero-error controller-request reconstruction.
No audited state is inserted into a continuous demonstration.  This helper is
only for the explicitly requested independent exact-state recovery experiment.
The journal preserves raw/shaped thresholds, packet queue, clocks and history.
The unpersisted continuation payload is independently reverified as the same
fixed piY through its original expiry, rather than being asserted to exist.
"""
from dataclasses import replace
from enum import Enum
import hashlib
import json
from pathlib import Path

import numpy as np


def transaction_fingerprint(sim, manager):
    """Stable read-only digest of live fields a proposal must not change.

This includes physical/integrator/actuator state, immutable model identity,
controller memory, ledger accumulators, independent contact/payment timers,
reserve packets and supervisor activation/guard clocks.  It is evidence for
the tested transaction, not a general proof for arbitrary Python callbacks.
"""
    from .demo_runtime import controller_state_hash
    from .dual_fast_step import model_signature
    from .energy_state import _state_digest
    from .oracle_physics import integration_state
    h=hashlib.sha256(integration_state(sim.model,sim.data).tobytes())
    h.update(sim.data.qfrc_actuator.tobytes())
    h.update(model_signature(sim.model).encode())
    h.update(controller_state_hash(sim.controller).encode())
    _state_digest(sim.power_observer.ledger,h)
    _state_digest(sim.power_observer.paid,h)
    _state_digest(sim.power_observer.rows,h)
    hand=sim.power_observer.known_hand
    _state_digest(None if hand is None else hand.fingerprint(),h)
    fields={k:(v.value if isinstance(v,Enum) else v) for k,v in vars(manager).items()
            if k not in ('continuation','_last_check')}
    _state_digest(fields,h)
    ref=manager.continuation
    _state_digest(None if ref is None else
        (ref.identifier,ref.state_signature,ref.created_at),h)
    _state_digest((sim.n_steps,sim.n_control_updates),h)
    return h.hexdigest()


def reconstruct_supervisor(events, config):
    """Reconstruct endpoint fields only if no reserve packet is unresolved.

The archive records exact switching thresholds but not the separate IEEE bits
of R before eta was added.  R below is the inverse arithmetic reconstruction;
the exact archived raw thresholds themselves are retained for all guards.
"""
    from .dual_supervisor import Mode, ReserveMessage, SupervisorConfig
    from .recovery_supervisor import RecoverySupervisor
    m = RecoverySupervisor(SupervisorConfig(eta_E_J=config.eta_E_J,
        eta_H_J=config.eta_H_J, gamma_E_J_s=config.gamma_E_J_s,
        gamma_H_J_s=config.gamma_H_J_s, yield_power_tolerance_W=1e-7),
        event_prefix=events[0]['event_id'].rsplit('-', 1)[0])
    scheduled = {}; received = set(); last = {}
    for event in events:
        last[event['kind']] = event
        if event['kind'] == 'reserve_scheduled': scheduled[event['order']] = event
        if event['kind'] in ('reserve_received', 'reserve_rejected'):
            received.add(event['order'])
    pending = sorted(set(scheduled)-received)
    if pending:
        raise ValueError('archive omits reserve values for unresolved packets: '+str(pending))
    raw = last['reserve_received']; shape = last['shaping_step']
    m.reserve = ReserveMessage(raw['order'], raw['sampled_at'], raw['sent_at'],
        raw['available_at'], raw['theta_sw_J'][0]-config.eta_E_J,
        raw['theta_sw_J'][1]-config.eta_H_J, raw['trajectory_id'])
    m.theta_sw = np.asarray(raw['theta_sw_J'], float)
    m.theta_qp = np.asarray(shape['bounded_J'], float)
    m.events = list(events)
    m.initialized = True
    m.mode = Mode(events[-1]['mode'])
    m.terminal_latched = events[-1]['terminal_latched']
    latches = [e for e in events if e['kind'] in
        ('controller_guard_terminal_latch', 'controller_funding_terminal_latch')]
    m.terminal_latch_time = latches[0]['time'] if latches else None
    entry = last.get('strict_fixed_yield_entry')
    m.strict_yield_entry_time = None if entry is None else entry['time']
    m.destination = Mode.YIELD if entry is None else Mode(entry['destination'])
    m._last_tick = last['actual_balance_sample']['time']
    m._last_slow_sample = last['reserve_scheduled']['sampled_at']
    m._schedule_index = len(scheduled)
    m._queue = []
    m._last_guard = None  # independently checked below from actual sample
    sample = last['actual_balance_sample']
    if sample['b_E_J'] <= m.theta_sw[0]: m._last_guard = 'controller'
    elif sample['B_H_J'] <= m.theta_sw[1]: m._last_guard = 'human'
    m._shaping_tick = shape['time']
    m._qp_active = m.mode in (Mode.TRACK, Mode.RECOVER)
    m._qp_activation = False
    m._shaping_action = 'limiter' if m._qp_active else 'suspended'
    return m


def anchor_ledger_configuration(config,anchor_path):
    """Preserve actual recorded cap, independently of initial bank balance."""
    from .continuous_demo import controller_energy_cap
    from .dual_ledger import LedgerConfig
    cap=controller_energy_cap(config)
    with np.load(anchor_path) as saved:
        if 'E_cap' in saved and float(saved['E_cap'])!=cap:
            raise ValueError('anchor recorded E_cap differs from declared controller capacity')
        if 'E_min' in saved and float(saved['E_min'])!=1.:
            raise ValueError('anchor physical controller floor differs from unchanged E_min')
        if 'H_cap' in saved and float(saved['H_cap'])!=config.H_cap_J:
            raise ValueError('anchor human cap differs from unchanged declared H_cap')
    return LedgerConfig(1.+config.b_E0_J,1.,config.B_H0_J,cap,config.H_cap_J)


def reconstruct_anchor(source, anchor_path, *, output=None, reverify_tail=True):
    """Return a private exact physical/controller endpoint and journal manager.

Original initial ledger configuration and accumulated work/spill are restored;
bank assignments here reconstruct a component test, never a full-run reset.
"""
    from .circular_reference import make_circle_sim
    from .continuous_demo import DemoConfig, ContinuationCache, state
    from .demo_hands import CompositeHand
    from .demo_runtime import RuntimeContactLedger, controller_state_hash
    from .dual_fast_step import FastReplay, FastSnapshot, snapshot_signature
    from .dual_ledger import LedgerConfig
    from .energy_state import HybridSnapshot
    from .paid_recovery import PaidRecovery, RecoveryConfig as PaidConfig
    from .dual_supervisor import ContinuationRef
    from .recovery_supervisor import RecoveryContinuationVerification
    from .compliant_yield import requested_yield_torque, apply_torque_limits
    from .common_brake import CommonBrakeRollout, BrakeConfig
    source, anchor_path = Path(source), Path(anchor_path)
    read = lambda name: json.loads((source/name).read_text())
    config = DemoConfig(**read('config.json')['config'])
    summary, events = read('summary.json'), read('events.json')
    manager = reconstruct_supervisor(events, config)
    anchor = HybridSnapshot.load(anchor_path)
    sim = anchor.fork(make_circle_sim(record=False))
    sim.data.qfrc_actuator[:] = anchor.previous
    program = CompositeHand.from_dict(read('entry_Yield.json')['actual_program'])
    paid = PaidRecovery(PaidConfig(transfer_rate_J_s=config.transfer_rate_J_s,
        target_B_H_J=config.B_target_J,no_contact_dwell_s=config.no_contact_dwell_s,
        max_contact_gap_s=.0003,eta_E_J=config.eta_E_J,eta_H_J=config.eta_H_J))
    with np.load(source/'physical_log.npz') as z:
        times = z['t'].copy()
        actual_previous = z['tau_a'][-1].copy()
    for t in np.r_[times, float(sim.data.time)]:
        paid.observe_contact(float(t), program.contact_active(float(t)))
    observer = RuntimeContactLedger(sim, anchor_ledger_configuration(config,anchor_path), paid,program,
        carry_previous_known=True)
    ledger = observer.ledger
    ledger.state.E_c = float(anchor.energy)
    ledger.state.B_H = summary['final_balances_J'][1]
    ledger.work_a, ledger.work_h = summary['controller_work_J'], summary['human_work_J']
    ledger.spill_E, ledger.spill_H = summary['controller_spill_J'], summary['human_spill_J']
    ledger.refill = summary['paid_J']
    sim.power_observer, sim.disturbance = observer, observer.human.apply
    current = state(sim)
    if not np.array_equal(actual_previous, current.previous):
        raise ValueError('actual previous torque does not match archived physical channel')
    if abs(float(sim.data.time)-manager._last_tick)>1e-9:
        raise ValueError('post-guard archive clock differs from physical endpoint')
    manager._guard_state_signature = snapshot_signature(current)
    record = dict(source=str(source),anchor=str(anchor_path),
        anchor_sha256=hashlib.sha256(anchor_path.read_bytes()).hexdigest(),
        time_s=float(sim.data.time),controller_sha256=controller_state_hash(sim.controller),
        physical_snapshot_sha256=snapshot_signature(current),balances_J=current.balances.tolist(),
        manager=dict(mode=manager.mode.value,strict_yield_entry_s=manager.strict_yield_entry_time,
            latest_reserve_order=manager.reserve.order,raw_theta_J=manager.theta_sw.tolist(),
            shaped_theta_J=manager.theta_qp.tolist(),pending_packets=[],
            last_fast_tick_s=manager._last_tick,last_slow_sample_s=manager._last_slow_sample,
            last_shaping_tick_s=manager._shaping_tick,qp_active=manager._qp_active,
            event_count=len(manager.events)),
        human_contact=vars(paid.contact),ledger_closure_J=ledger.closure(),
        reserve_value_precision='exact archived raw threshold; R inverse subtraction, unarchived pre-addition bits not claimed',
        pending_actuator_scope='actual previous realized torque and native integration state; current fixed-Yield suffix, no pending Track commands',
        scope='independent component replay, never inserted into a continuous run')
    if reverify_tail:
        dispatch = [e for e in events if e['kind']=='verified_suffix_dispatch'][-1]
        horizon = dispatch['valid_through']-float(sim.data.time)
        steps = round(horizon/.001)
        if steps <= 0 or abs(steps*.001-horizon)>1e-8:
            raise ValueError('original remaining fixed-Yield horizon does not align')
        common = CommonBrakeRollout(sim,hand=program,config=BrakeConfig(yield_duration_s=config.yield_s))
        replay = FastReplay(sim,hand=program,sim_truth=True,limits=common.config.limits)
        s = current; commands = []; max_positive = 0.; minima = s.balances.copy()
        for _ in range(steps):
            d,*_ = common._evaluate(s)
            tau = apply_torque_limits(requested_yield_torque(sim.model,d,sim.arm),s.previous,
                sim.arm.torque_limit,np.asarray(common.config.limits.slew_Nm_s),.001)
            result = replay.replay(s,tau)
            if not result.accepted: raise ValueError('reconstructed fixed-Yield suffix failed: '+str(result.reasons))
            max_positive = max(max_positive,float(result.trace['pH'].max()))
            minima = np.minimum(minima,result.trace['balances'].min(axis=0))
            b = result.trace['balances'][-1]
            s = replace(s,state=result.final_state,E_c=float(b[0]+s.E_min),
                B_H=float(b[1]),previous=result.trace['tau_a'][-1])
            commands.append(tau)
        if max_positive > manager.config.yield_power_tolerance_W:
            raise ValueError('reconstructed fixed-Yield suffix violates power tolerance')
        commands = np.asarray(commands); commands.flags.writeable = False
        manager.continuation = ContinuationRef(dispatch['continuation_id'],
            snapshot_signature(current),float(sim.data.time),commands)
        manager._last_check = RecoveryContinuationVerification(True,snapshot_signature(current),
            float(sim.data.time),dispatch['valid_through'],True,True,True,commands,
            strict_fixed_yield=True,slew_checked=True,max_positive_p_H_W=max_positive)
        record['continuation'] = dict(identifier=dispatch['continuation_id'],steps=steps,
            valid_through_s=dispatch['valid_through'],minimum_balances_J=minima.tolist(),
            max_positive_p_H_W=max_positive,
            scope='fresh original-plant verification of same fixed piY through archived expiry; archived opaque payload not persisted')
    if output is not None:
        Path(output).write_text(json.dumps(record,indent=2)+'\n')
    return dict(sim=sim,program=program,manager=manager,config=config,
                cache=ContinuationCache(),record=record)
