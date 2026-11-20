"""Exact finite reference/torque route reuse, without a weaker backup gate.

A route is a sampled-state torque prefix followed by ONE verified common
Brake/fixed-Yield continuation. Its remaining suffix is a joint continuation
at every exact covered boundary. This is not an immediate-Brake certificate
unless that branch was separately requested and verified. A hand/reference
revision invalidates the old route; this module never extrapolates coverage
to an unmodeled recontact or a neighborhood of the recorded state.
"""
from dataclasses import asdict, dataclass, field
import hashlib
import json
from time import perf_counter
from types import MappingProxyType

import numpy as np

from .common_brake import AugmentedBrakeState,CommonBrakeResult,paired_prefix_reserves
from .compliant_yield import apply_torque_limits
from .dual_fast_step import FastResult, FastSnapshot, model_signature, snapshot_signature
from .dual_ledger import DualLedger,LedgerConfig


def _digest(value):
    return hashlib.sha256(json.dumps(value, sort_keys=True,
        separators=(',', ':'), allow_nan=False).encode()).hexdigest()


def _configuration_signature(common,replay):
    value=dict(brake=asdict(common.config),
        fixed_yield=asdict(common.yield_config),prefix_limits=asdict(replay.limits),
        native_step_s=float(common.model.opt.timestep),fast_step_s=float(common.Tf),
        control_interval=replay.timing.control_interval,
        prefix_truth=replay.sim_truth,terminal_truth=common.replay.sim_truth,
        prefix_model_scale=replay.normal_time_scale,
        terminal_model_scale=common.replay.normal_time_scale)
    # Legacy identity hashes are archival evidence. Only the opt-in account
    # adds the new semantic/point binding; model signature already binds masses.
    if replay.controller_accounting!='actuator_work':
        value.update(controller_accounting=replay.controller_accounting,
            gravity_reference_z=replay.gravity_reference_z,
            prefix_human_point=dict(body=replay.port.body_name,local=replay.port.local.tolist()),
            terminal_human_point=dict(body=common.replay.port.body_name,local=common.replay.port.local.tolist()))
    return _digest(value)


@dataclass(frozen=True)
class RouteIdentity:
    """Caller revision IDs plus native model/configuration identity.

    hand_trace_id MUST identify the complete immutable scripted force law,
    including future activation/recontact, not just force at the current time.
    Mutable/callable hand closures are not introspected; the owner must change
    that ID whenever their behavior changes. reference_id covers task/controller
    reference and auxiliary-state evolution; pending_id covers outstanding
    requests. The native snapshot separately includes actual time and torque.
    """
    model_sha256: str
    configuration_sha256: str
    hand_trace_id: str
    reference_id: str
    pending_id: str
    hand_object_id: int

    @classmethod
    def capture(cls, common, *, hand_trace_id, reference_id, pending_id,
                prefix_replay=None):
        replay = common.replay if prefix_replay is None else prefix_replay
        if not all(isinstance(x, str) and x for x in
                   [hand_trace_id, reference_id, pending_id]):
            raise ValueError('nonempty hand/reference/pending revision IDs required')
        if replay.hand is not common.hand:
            raise ValueError('prefix and termination must share the SAME scripted hand')
        if replay.accounting_identity!=common.replay.accounting_identity:
            raise ValueError('prefix and termination must share controller accounting and gravity reference')
        if (replay.controller_accounting!='actuator_work' and
            (replay.port.body_name!=common.replay.port.body_name or
             not np.array_equal(replay.port.local,common.replay.port.local))):
            raise ValueError('prefix and termination must share the same human material point')
        actual = model_signature(common.model)
        same_model = replay.model is common.model
        if actual != common.replay.model_sha256 or (not same_model and model_signature(replay.model) != actual):
            raise ValueError('changed/different native model: construct new replay objects')
        return cls(actual, _configuration_signature(common,replay), hand_trace_id, reference_id,
                   pending_id, id(common.hand))


@dataclass(frozen=True)
class Coverage:
    valid: bool
    reason: str
    _certificate_nonce: object = field(default=None,repr=False,compare=False)
    _cursor: int = field(default=-1,repr=False)
    _snapshot_sha256: str = field(default='',repr=False)
    _identity: RouteIdentity | None = field(default=None,repr=False)
    _boundary_state_id: str | None = field(default=None,repr=False)
    _model_objects: tuple = field(default=(),repr=False)
    _payload_sha256: str = field(default='',repr=False)


def _frozen_snapshot(snapshot):
    state, previous = snapshot.state.copy(), snapshot.previous.copy()
    state.flags.writeable = previous.flags.writeable = False
    return FastSnapshot(state, snapshot.E_c, snapshot.B_H, snapshot.E_min,
                        snapshot.E_cap, snapshot.H_cap, previous,
                        snapshot.controller_accounting,snapshot.gravity_reference_z)


@dataclass
class ExactRecoveryCertificate:
    feasible: bool
    first_failure: dict | None
    identity: RouteIdentity
    snapshots: tuple
    commands: np.ndarray
    requested_commands: np.ndarray
    phases: tuple
    trace: dict
    prefix_steps: int
    terminal: object | None
    immediate_brakes: dict
    seconds: float
    metadata: dict
    boundary_state_ids: tuple | None
    _common: object = field(repr=False)
    _prefix_replay: object = field(repr=False)
    objective_records: tuple = ()
    _coverage_nonce: object = field(default_factory=object,init=False,repr=False)
    _proof_binding: tuple = field(default=(),init=False,repr=False)

    def __post_init__(self):
        # Numeric proof storage is immutable; tokens also reject rebinding an
        # entire field/mapping after verification. Metadata is not proof data.
        self.trace=MappingProxyType(dict(self.trace))
        for array in [self.commands,self.requested_commands,*self.trace.values()]:
            array.flags.writeable=False
        self._proof_binding=(self.snapshots,self.commands,self.requested_commands,
                             self.phases,self.trace,self.objective_records)

    def _payload_signature(self,cursor):
        n=self._prefix_replay.timing.control_interval
        digest=hashlib.sha256(self.commands[cursor].tobytes()+
            self.requested_commands[cursor].tobytes()+self.phases[cursor].encode()+
            snapshot_signature(self.snapshots[cursor+1]).encode())
        if cursor<len(self.objective_records):digest.update(self.objective_records[cursor].encode())
        for name,values in sorted(self.trace.items()):
            piece=values[cursor*n:(cursor+1)*n]
            digest.update(name.encode()+piece.dtype.str.encode()+
                          str(piece.shape).encode()+piece.tobytes())
        return digest.hexdigest()

    def check_boundary(self, cursor, snapshot, identity, *, boundary_state_id=None):
        if not self.feasible:
            return Coverage(False, 'route_not_certified')
        current=(self.snapshots,self.commands,self.requested_commands,self.phases,self.trace,self.objective_records)
        if any(actual is not old for actual,old in zip(current,self._proof_binding)):
            return Coverage(False,'certificate_proof_storage_rebound')
        if identity != self.identity:
            return Coverage(False, 'hand_reference_pending_or_model_revision_changed')
        try:
            live = RouteIdentity.capture(self._common,
                hand_trace_id=identity.hand_trace_id, reference_id=identity.reference_id,
                pending_id=identity.pending_id, prefix_replay=self._prefix_replay)
        except ValueError:
            return Coverage(False, 'live_model_or_configuration_changed')
        if live != self.identity:
            return Coverage(False, 'live_model_or_configuration_changed')
        if not isinstance(cursor, (int, np.integer)) or not 0 <= cursor < len(self.commands):
            return Coverage(False, 'outside_unexpired_route')
        if snapshot_signature(snapshot) != snapshot_signature(self.snapshots[cursor]):
            return Coverage(False, 'actual_snapshot_not_exact_covered_boundary')
        if self.boundary_state_ids is not None and boundary_state_id != self.boundary_state_ids[cursor]:
            return Coverage(False, 'auxiliary_reference_or_controller_state_changed')
        return Coverage(True,'exact_native_suffix_with_joint_terminal_coverage',
            self._coverage_nonce,int(cursor),snapshot_signature(snapshot),identity,
            boundary_state_id,(id(self._common.model),id(self._prefix_replay.model)),
            self._payload_signature(cursor))

    def check_after_coverage(self,cursor,snapshot,identity,coverage,*,boundary_state_id=None):
        """Reuse ONE boundary proof; actual dispatch must independently hash model.

        The token is local to this exact certificate/cursor/native state/time/
        balances/torque/revision/auxiliary state. It does not authorize another
        boundary or skip the plant-model/hand check performed at every physical
        dispatch by execute_verified_candidate. In-place actual-model changes
        after token issuance are therefore still rejected before actuation.
        """
        if (not isinstance(coverage,Coverage) or not coverage.valid or
            coverage._certificate_nonce is not self._coverage_nonce):
            return Coverage(False,'coverage_token_not_from_this_certificate')
        if (not isinstance(cursor,(int,np.integer)) or not 0<=cursor<len(self.commands) or
            not self.feasible or coverage._cursor!=cursor or
            identity!=coverage._identity or identity!=self.identity):
            return Coverage(False,'coverage_token_boundary_or_revision_changed')
        if coverage._snapshot_sha256!=snapshot_signature(snapshot):
            return Coverage(False,'coverage_token_snapshot_changed')
        if boundary_state_id!=coverage._boundary_state_id:
            return Coverage(False,'coverage_token_auxiliary_state_changed')
        current=(self.snapshots,self.commands,self.requested_commands,self.phases,self.trace,self.objective_records)
        if any(actual is not old for actual,old in zip(current,self._proof_binding)):
            return Coverage(False,'certificate_proof_storage_rebound')
        common,replay=self._common,self._prefix_replay
        if (coverage._model_objects!=(id(common.model),id(replay.model)) or
            replay.hand is not common.hand or id(common.hand)!=identity.hand_object_id or
            _configuration_signature(common,replay)!=identity.configuration_sha256):
            return Coverage(False,'coverage_token_model_object_hand_or_configuration_changed')
        if (common.replay.model_sha256!=identity.model_sha256 or
            replay.model_sha256!=identity.model_sha256 or
            self._payload_signature(cursor)!=coverage._payload_sha256):
            return Coverage(False,'coverage_token_source_model_or_step_payload_changed')
        return coverage

    def remaining_reserves(self, cursor):
        """Max signed debit from CURRENT origin, including prefix zero."""
        if not self.feasible or not isinstance(cursor, (int, np.integer)) or not 0 <= cursor <= len(self.commands):
            raise ValueError('valid certified boundary required')
        count = self._prefix_replay.timing.control_interval
        future = self.trace['balances'][cursor * count:]
        return (np.maximum(0., np.max(self.snapshots[cursor].balances-future, axis=0))
                if len(future) else np.zeros(2))

    def step(self, cursor, snapshot, identity, *, boundary_state_id=None):
        """Cached true FastResult; no new simulation or weaker acceptance gate."""
        check = self.check_boundary(cursor, snapshot, identity, boundary_state_id=boundary_state_id)
        if not check.valid:
            raise ValueError(check.reason)
        return self._step_result(cursor,snapshot)

    def step_after_coverage(self,cursor,snapshot,identity,coverage,*,boundary_state_id=None):
        """No second model serialization; MUST use guarded physical executor."""
        check=self.check_after_coverage(cursor,snapshot,identity,coverage,
                                        boundary_state_id=boundary_state_id)
        if not check.valid:
            raise ValueError(check.reason)
        return self._step_result(cursor,snapshot)

    def _step_result(self,cursor,snapshot):
        n = self._prefix_replay.timing.control_interval
        trace = {name: values[n*cursor:n*(cursor+1)].copy()
                 for name, values in self.trace.items() if name != 'phase'}
        # FastResult debit is local to this fast step, not whole-route origin.
        trace['debit'] = snapshot.balances-trace['balances']
        return FastResult(True, [], trace, self.snapshots[cursor+1].state.copy(),
            0., True, self.identity.model_sha256, snapshot_signature(snapshot),
            self.identity.hand_object_id,
            ((self._prefix_replay.port.body_name,tuple(self._prefix_replay.port.local))
             if snapshot.controller_accounting=='gravity_settled' or self._prefix_replay.limits.force_field.enabled else None),
            self._prefix_replay.limits.native_force_upper_advisory,self._prefix_replay.limits.force_field)

    def immediate_brake(self, cursor, snapshot, identity, *, boundary_state_id=None):
        check = self.check_boundary(cursor, snapshot, identity, boundary_state_id=boundary_state_id)
        if not check.valid:
            raise ValueError(check.reason)
        if cursor not in self.immediate_brakes:
            raise ValueError('immediate Brake not certified at this boundary; verify fresh plan')
        return self.immediate_brakes[cursor]


def _prefix_failure(replay, snapshot, result, index, phase):
    if not result.trace:
        return dict(kind=result.reasons[0], prefix_step=index, phase=phase)
    a = result.trace
    for j in range(len(a['t'])):
        if np.any(a['balances'][j] < -replay.limits.energy_tolerance_J):
            col = 0 if a['balances'][j, 0] < -replay.limits.energy_tolerance_J else 1
            return dict(kind=('controller_floor', 'human_floor')[col],
                prefix_step=index, substep=j, phase=phase, time_s=float(a['t_end'][j]),
                balance_J=float(a['balances'][j, col]))
        residual, names, tolerances, raw = replay.hard_values(snapshot,
            {key: value[j:j+1] for key, value in a.items()})
        bad = np.flatnonzero(residual > 0)
        if len(bad):
            k = int(bad[0])
            return dict(kind='physical_prefix', prefix_step=index, substep=j,
                phase=phase, row=names[k], residual=float(raw[k]),
                tolerance=float(tolerances[k]), time_s=float(a['t_end'][j]))
        if a['unexpected'][j]:
            return dict(kind='unexpected_contact', prefix_step=index, substep=j,
                        phase=phase, time_s=float(a['t'][j]))
    return dict(kind=result.reasons[0], prefix_step=index, phase=phase)


def certify_route(common, initial, requests, *, identity, prefix_steps=None,
                  prefix_phase='Recover', prefix_replay=None,
                  immediate_brake_indices=(), boundary_state_ids=None,
                  ledger_independent_policy=False,objective_records=()):
    """Verify prefix ONCE and attach one common finite termination trajectory.

    requests is N x 7 requested torque, or callback(index, actual_snapshot)
    with explicit prefix_steps=N. Every request receives actual amp/slew
    processing, native replay and physical/account checks. No rejected step
    is dispatched. A sparse immediate_brake_indices list independently checks
    immediate Brake at known recontact/guard boundaries; otherwise the admitted
    continuation is the remaining exact prefix followed by Brake/fixed Yield.
    Optional boundary_state_ids are hashes of augmented reference/controller
    state at all N+1 prefix boundaries. Access then requires the matching live
    hash; the final prefix hash remains frozen throughout Brake/fixed Yield.
    ledger_independent_policy is an explicit owner declaration permitting
    account-only paid-transfer rebase; it is not inferred from a callback.
    """
    started = perf_counter()
    replay = common.replay if prefix_replay is None else prefix_replay
    live = RouteIdentity.capture(common, hand_trace_id=identity.hand_trace_id,
        reference_id=identity.reference_id, pending_id=identity.pending_id,
        prefix_replay=replay)
    if live != identity:
        raise ValueError('identity does not describe current replay/hand/configuration')
    if not replay.accounting_matches(initial):
        raise ValueError('initial snapshot controller accounting differs from route')
    if not replay.sim_truth or not common.replay.sim_truth:
        raise ValueError('physical exact-route certification requires original-model sim truth')
    if prefix_phase not in ('Recover', 'Track'):
        raise ValueError('prefix_phase must be Recover or Track')
    callback = callable(requests)
    if callback:
        if not isinstance(prefix_steps, (int, np.integer)) or prefix_steps < 0:
            raise ValueError('nonnegative explicit prefix_steps required for callback')
    else:
        requests = np.asarray(requests, float)
        if requests.ndim != 2 or requests.shape[1] != 7 or not np.all(np.isfinite(requests)):
            raise ValueError('finite N by 7 requested torque array required')
        if prefix_steps is not None and prefix_steps != len(requests):
            raise ValueError('prefix_steps does not match torque sequence')
        prefix_steps = len(requests)
    branches = sorted(set(immediate_brake_indices))
    if any(not isinstance(i, (int, np.integer)) or not 0 <= i <= prefix_steps for i in branches):
        raise ValueError('immediate Brake indices must be covered prefix boundaries')
    if boundary_state_ids is not None:
        boundary_state_ids = tuple(boundary_state_ids)
        if len(boundary_state_ids) != prefix_steps+1 or not all(
                isinstance(value, str) and value for value in boundary_state_ids):
            raise ValueError('N+1 nonempty augmented boundary-state IDs required')
    snapshots = [initial];commands = [];wanted = [];parts = [];phases = []
    objective_records=tuple(objective_records)
    if replay.limits.force_field.enabled and prefix_phase=='Track' and len(objective_records)!=prefix_steps:
        raise ValueError('force-field Track prefix requires one saved objective per command')
    current = initial;failure = None;terminal = None;immediate = {}
    if np.any(initial.balances < 0):
        failure = dict(kind='initial_floor_crossing', balances_J=initial.balances.tolist())
    for k in range(prefix_steps):
        if failure:
            break
        request = np.asarray(requests(k, current) if callback else requests[k], float)
        torque = apply_torque_limits(request, current.previous, replay.arm.torque_limit,
            np.asarray(replay.limits.slew_Nm_s), replay.timing.control_period)
        result = replay.replay(current, torque)
        if not result.accepted:
            failure = _prefix_failure(replay, current, result, k, prefix_phase)
            break
        if k<len(objective_records):
            from .force_field import validate_record
            record=json.loads(objective_records[k])
            validate_record(record,replay.limits.force_field,replay.force_observation(current,result),
                            snapshot_signature(current),torque)
        final = result.trace['balances'][-1]
        current = FastSnapshot(result.final_state.copy(), float(final[0]+current.E_min),
            float(final[1]), current.E_min, current.E_cap, current.H_cap,
            result.trace['tau_a'][-1].copy(),current.controller_accounting,current.gravity_reference_z)
        snapshots.append(current);commands.append(torque);wanted.append(request.copy())
        part = dict(result.trace, phase=np.full(len(result.trace['t']), prefix_phase))
        parts.append(part);phases.append(prefix_phase)
    if failure is None:
        d, *_ = common._evaluate(current)
        terminal = common.plan(AugmentedBrakeState(current, float(d.time), task_mode=prefix_phase))
        if not terminal.feasible:
            failure = dict(kind='terminal_continuation_failed', detail=terminal.first_failure,
                           boundary=prefix_steps)
        else:
            commands.extend(terminal.commands);wanted.extend(terminal.requested_commands)
            snapshots.extend(terminal.snapshots[1:]);phases.extend(terminal.phases)
            parts.append(terminal.trace)
    if failure is None:
        for index in branches:
            if index == prefix_steps:
                branch = terminal
            else:
                d, *_ = common._evaluate(snapshots[index])
                branch = common.plan(AugmentedBrakeState(snapshots[index], float(d.time),
                                    task_mode=prefix_phase))
            immediate[index] = branch
            if not branch.feasible:
                failure = dict(kind='required_immediate_brake_failed', boundary=index,
                               detail=branch.first_failure)
                break
    trace = ({key: np.concatenate([part[key] for part in parts]) for key in parts[0]}
             if parts else {})
    if trace:
        trace['debit'] = initial.balances-trace['balances']
    commands = np.asarray(commands, float).reshape(-1, 7)
    wanted = np.asarray(wanted, float).reshape(-1, 7)
    commands.flags.writeable = wanted.flags.writeable = False
    for value in trace.values():
        value.flags.writeable = False
    if boundary_state_ids is not None:
        boundary_state_ids = (boundary_state_ids[:min(len(snapshots), prefix_steps+1)] +
            (boundary_state_ids[-1],)*max(0, len(snapshots)-prefix_steps-1))
    metadata = dict(scope='exact finite deterministic prefix plus joint terminal continuation',
        native_step_s=float(common.model.opt.timestep), fast_step_s=float(common.Tf),
        prefix_steps=prefix_steps, full_prefix_completed=len(snapshots)-1 >= prefix_steps,
        immediate_brake_boundaries=list(immediate),
        immediate_brake_not_implied_at_other_boundaries=True,
        arbitrary_recontact_covered=False, approximate_predictor_used=False,
        lower_floors_clipped=False, terminal_horizon_renewed=False,
        auxiliary_boundary_state_ids_required=boundary_state_ids is not None,
        ledger_independent_policy_declared=bool(ledger_independent_policy),
        credits_zero=True,
        trace_revision_is_caller_contract=True)
    if initial.controller_accounting!='actuator_work':
        metadata.update(controller_accounting=initial.controller_accounting,
            gravity_reference_z=initial.gravity_reference_z,
            controller_debit_scope='signed actual work minus same-native-step model-specific ΔUg; caps and jumps included')
    return ExactRecoveryCertificate(failure is None, failure, identity,
        tuple(_frozen_snapshot(s) for s in snapshots), commands, wanted,
        tuple(phases), trace, prefix_steps, terminal, immediate,
        perf_counter()-started, metadata, boundary_state_ids, common, replay,objective_records)


def _settle_cached_accounts(trace, physical_snapshots, initial, dt, interval):
    """Sequential exact arithmetic used by native FastReplay; never clamp floors."""
    ledger=DualLedger(LedgerConfig(initial.E_c,initial.E_min,initial.B_H,
        initial.E_cap,initial.H_cap,initial.controller_accounting,initial.gravity_reference_z))
    count=len(trace['Pa'])
    balances=np.empty((count,2));spill=np.empty((count,2));errors=np.empty((count,2))
    snapshots=[_frozen_snapshot(initial)];failure=None
    if initial.controller_accounting=='gravity_settled':
        if 'delta_U_g_J' not in trace or len(trace['delta_U_g_J'])!=count:
            raise ValueError('gravity-settled cached route requires every native signed ΔUg')
    for j in range(count):
        if initial.controller_accounting=='gravity_settled':
            update=ledger.settle(dt,P_a=float(trace['Pa'][j]),p_H=float(trace['pH'][j]),
                                delta_U_g_J=float(trace['delta_U_g_J'][j]))
        else:
            update=ledger.settle(dt,P_a=float(trace['Pa'][j]),p_H=float(trace['pH'][j]))
        balances[j]=ledger.state.b_E,ledger.state.B_H
        spill[j]=update['spill_E_J'],update['spill_H_J']
        errors[j]=ledger.closure()
        if failure is None and np.any(balances[j]<0):
            col=0 if balances[j,0]<0 else 1
            failure=dict(kind=('controller_floor','human_floor')[col],
                native_prefix=j, time_s=float(trace['t_end'][j]),
                balance_J=float(balances[j,col]),scope='account_only_rebase')
        if (j+1)%interval==0:
            old=physical_snapshots[(j+1)//interval]
            # Reuse immutable physical state/actual torque, not old balances.
            snapshots.append(FastSnapshot(old.state,ledger.state.E_c,ledger.state.B_H,
                initial.E_min,initial.E_cap,initial.H_cap,old.previous,
                initial.controller_accounting,initial.gravity_reference_z))
    if count%interval or len(snapshots)!=len(physical_snapshots):
        raise ValueError('cached route is not aligned to complete fast steps')
    rebased=dict(trace,balances=balances,spill=spill,ledger_error=errors,
                 debit=initial.balances-balances)
    for name in ['balances','spill','ledger_error','debit']:
        rebased[name].flags.writeable=False
    return rebased,tuple(snapshots),failure


def _common_from_accounts(old,initial,trace,snapshots,commands,requests,phases,failure,dt):
    metadata=dict(old.metadata)
    y=trace['phase']=='Yield'
    fast_step=dt*(len(trace['Pa'])//len(phases))
    metadata.update(snapshot_sha256=snapshot_signature(initial),
        terminal_net_debits_J=trace['debit'][-1].tolist(),
        minimum_balances_J=trace['balances'].min(axis=0).tolist(),
        ledger_closure_max_J=float(abs(trace['ledger_error']).max()),
        full_horizon_completed=failure is None,account_only_rebased=True,
        physical_membership_and_strict_yield_proof_retained=True,
        terminal_yield_remaining_s=float(np.sum(y)*dt),
        max_positive_p_H_Yield_W=float(max(0.,trace['pH'][y].max())) if y.any() else None,
        positive_human_work_Yield_J=float(np.maximum(trace['pH'][y],0).sum()*dt),
        positive_human_work_Brake_J=float(np.maximum(trace['pH'][~y],0).sum()*dt),
        actual_delay_s=float(sum(p=='Delay' for p in phases)*fast_step),
        lower_floors_clipped=False,scope='account-only rebase of same finite physical continuation')
    if phases[0]=='Yield':
        metadata['original_yield_entry_time_s']=metadata.get('yield_entry_time_s')
        metadata['yield_entry_time_s']=None
        metadata['yield_membership_scope']='ongoing_yield_requires_prior_entry_coverage'
    # Original configuration horizon remains historical; remaining coverage is
    # explicit and must never be mistaken for a newly simulated/full horizon.
    metadata['original_yield_duration_s']=metadata.get('yield_duration_s')
    metadata['yield_duration_s']=float(np.sum(y)*dt)
    metadata['original_brake_duration_s']=metadata.get('brake_duration_s')
    metadata['brake_duration_s']=float(sum(p=='Brake' for p in phases)*fast_step)
    return CommonBrakeResult(failure is None,failure,commands,requests,tuple(phases),
        list(snapshots),trace,paired_prefix_reserves(trace['debit']),0.,metadata)


def rebase_certificate(cert,cursor,post_snapshot):
    """Propose an account-only certificate after a conserved paid transfer.

    No actual ledger is modified. Physics/time/previous torque/caps/Emin must
    exactly match the covered boundary. The complete remaining Pa/pH trace
    is resettled with zero credits, including all new upper spills, using the
    same DualLedger arithmetic as native replay. Every future floor and any
    separately required immediate-Brake branch must still pass. Applicable
    ONLY to a declared ledger-independent torque/reference/known-hand policy;
    the integrating owner must additionally recheck any budget-dependent QP
    nominal rows before committing a transfer or dispatching the cached torque.
    """
    started=perf_counter()
    if not cert.metadata.get('ledger_independent_policy_declared'):
        raise ValueError('account-only rebase requires declared ledger-independent policy')
    if not cert.metadata.get('credits_zero'):
        raise ValueError('cached account settlement requires verified zero credits')
    if not isinstance(cursor,(int,np.integer)) or not 0<=cursor<len(cert.commands):
        raise ValueError('unexpired covered cursor required')
    old=cert.snapshots[cursor]
    tag=None if cert.boundary_state_ids is None else cert.boundary_state_ids[cursor]
    coverage=cert.check_boundary(cursor,old,cert.identity,boundary_state_id=tag)
    if not coverage.valid:
        raise ValueError(coverage.reason)
    if (not np.array_equal(post_snapshot.state,old.state) or
        not np.array_equal(post_snapshot.previous,old.previous) or
        (post_snapshot.E_min,post_snapshot.E_cap,post_snapshot.H_cap)!=
        (old.E_min,old.E_cap,old.H_cap)):
        raise ValueError('paid transfer must preserve EXACT physics/time/torque/floors/caps')
    if (post_snapshot.controller_accounting!=old.controller_accounting or
        (old.controller_accounting=='gravity_settled' and
         post_snapshot.gravity_reference_z!=old.gravity_reference_z)):
        raise ValueError('paid transfer must preserve controller accounting and gravity reference')
    if not np.isfinite(post_snapshot.E_c) or not np.isfinite(post_snapshot.B_H):
        raise ValueError('finite proposed post-transfer balances required')
    de=old.E_c-post_snapshot.E_c;dh=post_snapshot.B_H-old.B_H
    tolerance=8.*np.spacing(max(1.,abs(old.E_c),abs(old.B_H)))
    if de < -tolerance or dh < -tolerance or abs(de-dh)>tolerance:
        raise ValueError('proposed ledger jump is not a conserved nonnegative paid transfer')
    interval=cert._prefix_replay.timing.control_interval
    dt=cert.metadata['native_step_s']
    sliced={key:values[cursor*interval:] for key,values in cert.trace.items()}
    physical=cert.snapshots[cursor:]
    # LedgerConfig validates proposed initial floors/caps; no bottom edit.
    trace,snapshots,failure=_settle_cached_accounts(sliced,physical,post_snapshot,dt,interval)
    commands=cert.commands[cursor:];requests=cert.requested_commands[cursor:]
    phases=cert.phases[cursor:];prefix=max(0,cert.prefix_steps-cursor)
    terminal_trace={key:values[prefix*interval:] for key,values in trace.items()}
    terminal_trace=dict(terminal_trace,debit=snapshots[prefix].balances-terminal_trace['balances'])
    terminal_trace['debit'].flags.writeable=False
    terminal_failure=None
    if np.any(terminal_trace['balances']<0):
        j,col=np.argwhere(terminal_trace['balances']<0)[0]
        terminal_failure=dict(kind=('controller_floor','human_floor')[int(col)],
            native_prefix=int(j),balance_J=float(terminal_trace['balances'][j,col]))
    terminal=_common_from_accounts(cert.terminal,snapshots[prefix],terminal_trace,
        snapshots[prefix:],commands[prefix:],requests[prefix:],phases[prefix:],terminal_failure,dt)
    immediate={}
    for index,branch in cert.immediate_brakes.items():
        if index<cursor:
            continue
        new_index=index-cursor
        btrace,bsnapshots,bfailure=_settle_cached_accounts(branch.trace,branch.snapshots,
            snapshots[new_index],dt,interval)
        immediate[new_index]=_common_from_accounts(branch,snapshots[new_index],btrace,
            bsnapshots,branch.commands,branch.requested_commands,branch.phases,bfailure,dt)
        if failure is None and bfailure:
            failure=dict(kind='required_immediate_brake_failed',boundary=new_index,detail=bfailure)
    metadata=dict(cert.metadata,account_only_rebased=True,
        paid_transfer_J=float(de),paid_transfer_closure_error_J=float(de-dh),
        paid_transfer_roundoff_tolerance_J=float(tolerance),
        original_cursor=int(cursor),prefix_steps=prefix,
        native_physics_replayed=False,physical_commands_and_reference_unchanged=True,
        minimum_balances_J=trace['balances'].min(axis=0).tolist(),
        ledger_closure_max_J=float(abs(trace['ledger_error']).max()),
        immediate_brake_boundaries=list(immediate),terminal_horizon_renewed=False)
    ids=None if cert.boundary_state_ids is None else cert.boundary_state_ids[cursor:]
    from .force_field import canonical
    objectives=[]
    for k,encoded in enumerate(cert.objective_records[cursor:cursor+prefix]):
        record=json.loads(encoded)
        if record['field']['active']:
            raise ValueError('active force-field prefix requires fresh post-payment optimization')
        record['snapshot_sha256']=snapshot_signature(snapshots[k])
        objectives.append(canonical(record))
    return ExactRecoveryCertificate(failure is None,failure,cert.identity,snapshots,
        commands,requests,phases,trace,prefix,terminal,immediate,
        perf_counter()-started,metadata,ids,cert._common,cert._prefix_replay,tuple(objectives))
