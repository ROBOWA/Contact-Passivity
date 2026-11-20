"""Pure fast-node supervision forecast on an already exact certified route.

No simulator advances or native-model serialization occur here. The physical
runtime must independently guard the actual model/input/queue and exact route
coverage before committing a block. This forecast does not admit a new QP.
"""
import copy
from dataclasses import dataclass
import math

import numpy as np

from .dual_fast_step import snapshot_signature
from .dual_supervisor import (
    ContinuationRef,Mode,ReserveMessage,SettledBalances,YieldEntryVerification,
)
from .recovery_supervisor import RecoveryContinuationVerification


def clone_supervisor(manager):
    """Copy mutable bookkeeping; preserve the readonly certificate graph."""
    shadow=copy.copy(manager)
    shadow.theta_qp=manager.theta_qp.copy()
    shadow.theta_sw=None if manager.theta_sw is None else manager.theta_sw.copy()
    # Historical event records are append-only. Copy the list, not the full
    # ever-growing history or any certificate references it might describe.
    shadow.events=list(manager.events)
    shadow._queue=list(manager._queue)
    # QP activation/tick/action state is scalar and is preserved by copy.copy.
    return shadow


def _certificate(cert):
    if not cert.feasible:raise ValueError('preflight requires a feasible exact route')
    fields=(cert.snapshots,cert.commands,cert.requested_commands,cert.phases,cert.trace,cert.objective_records)
    if len(cert._proof_binding)!=len(fields) or any(a is not b for a,b in zip(cert._proof_binding,fields)):
        raise ValueError('certificate proof data were rebound')
    if cert.commands.flags.writeable or any(a.flags.writeable for a in cert.trace.values()):
        raise ValueError('certificate proof arrays must be readonly')
    if (cert.identity.model_sha256!=cert._prefix_replay.model_sha256
        or cert.identity.model_sha256!=cert._common.replay.model_sha256):
        raise ValueError('certificate native model identity mismatch')
    if cert.terminal is not None and not cert.terminal.feasible:
        raise ValueError('certificate terminal continuation is not verified')


def route_ref(cert,cursor,now,identifier):
    if not isinstance(cursor,(int,np.integer)) or not 0<=cursor<len(cert.commands):
        raise ValueError('dispatchable route cursor required')
    return ContinuationRef(identifier,snapshot_signature(cert.snapshots[cursor]),
                           float(now),(cert,int(cursor)))


def route_verifier(cert=None,now=None,signature=None):
    """Only use at certified forecast nodes; never an actual-model guard."""
    if now is not None:
        # Direct callback form: route_verifier(ref, now, signature).
        return route_verifier()(cert,now,signature)
    def verify(ref,now,signature):
        valid=False
        reason=''
        try:
            route,index=ref.payload
            valid=(cert is None or route is cert)
            _certificate(route)
            if not isinstance(index,int) or not 0<=index<len(route.commands):
                raise ValueError('route cursor unavailable')
            snapshot=route.snapshots[index]
            if (signature!=snapshot_signature(snapshot) or ref.state_signature!=signature
                or abs(float(snapshot.state[0])-now)>1e-8):
                raise ValueError('forecast route state/time mismatch')
            if 'Yield' not in route.phases[index:]:
                raise ValueError('forecast route lacks terminal Yield coverage')
            if not valid:raise ValueError('forecast route object mismatch')
        except (ValueError,TypeError,AttributeError,IndexError) as exc:
            valid=False;reason=str(exc)
        if not valid:
            return RecoveryContinuationVerification(False,signature,now,now,False,False,False,
                first_failure=reason)
        phases=route.phases[index:];strict=all(p=='Yield' for p in phases)
        n=route._prefix_replay.timing.control_interval
        positive=float(max(0.,route.trace['pH'][n*index:].max())) if strict else 0.
        Tf=float(route._prefix_replay.timing.control_period)
        return RecoveryContinuationVerification(True,signature,now,now+(len(route.commands)-index)*Tf,
            True,True,True,route.commands[index:],strict_fixed_yield=strict,
            slew_checked=True,max_positive_p_H_W=positive)
    return verify


@dataclass(frozen=True)
class PreflightResult:
    shadow: object
    tickrows: list
    policy_modes: list
    first_guard_index: int | None
    count: int

    @property
    def manager(self):return self.shadow

    @property
    def rows(self):return self.tickrows

    def __iter__(self):
        return iter((self.shadow,self.tickrows,self.policy_modes,self.first_guard_index,self.count))


def preflight_block(manager,cert,cursor,count,*,first_tick_done=False,
                    source_first_yield_time=None,stop_on_dwell=False):
    """Forecast commands [cursor,cursor+count); shadow stops at last node.

first_guard_index is the absolute certificate index. If a guard occurs in a
preselected Track prefix, its remaining covered commands are marked pending;
no new QP is allowed. A failed node is logged but its command is not counted.
The caller installs the actual post-block continuation after physical commit.
"""
    _certificate(cert)
    if not isinstance(cursor,(int,np.integer)) or not isinstance(count,(int,np.integer)):
        raise ValueError('integer cursor/count required')
    if cursor<0 or count<0 or cursor+count>len(cert.commands):
        raise ValueError('block exceeds certified command suffix')
    if stop_on_dwell:
        raise NotImplementedError('dwell requires independent copied contact/Paid state; chunk at owner')
    shadow=clone_supervisor(manager);rows=[];modes=[];first_guard=None
    if not count:return PreflightResult(shadow,rows,modes,None,0)
    n=cert._prefix_replay.timing.control_interval
    Tf=shadow.config.fast_period_s;verify=route_verifier(cert)
    if abs(Tf-cert._prefix_replay.timing.control_period)>shadow.config.clock_tolerance_s:
        raise ValueError('forecast/certificate fast periods differ')
    orders=[shadow.reserve.order] if shadow.reserve is not None else []
    orders.extend(item[3].order for item in shadow._queue)
    order=max(orders,default=-1)
    for offset,index in enumerate(range(cursor,cursor+count)):
        snapshot=cert.snapshots[index];now=float(snapshot.state[0]);signature=snapshot_signature(snapshot)
        ref=route_ref(cert,index,now,f'forecast-route-{index}')
        if not shadow.install_continuation(ref,now,signature,verify):
            raise ValueError('certified forecast continuation installation failed')
        if source_first_yield_time is not None and offset==0:
            if (not math.isfinite(source_first_yield_time) or source_first_yield_time>now
                or shadow.strict_yield_entry_time is None
                or abs(shadow.strict_yield_entry_time-source_first_yield_time)>shadow.config.clock_tolerance_s):
                raise ValueError('source Yield history must already be physically audited/adopted by owner')
        phase=cert.phases[index]
        qp_requested=phase not in ('Yield','Delay','Brake')
        already=offset==0 and first_tick_done
        if already:
            if shadow._last_tick is None or abs(shadow._last_tick-now)>shadow.config.clock_tolerance_s:
                raise ValueError('first_tick_done requires existing same-time guard')
            guarded=getattr(shadow,'_guard_state_signature',signature)
            if guarded!=signature:raise ValueError('first tick guarded a different actual state')
            decision=shadow._decision(now,shadow.events[-1]['event_id'],shadow.mode in (Mode.TRACK,Mode.RECOVER))
        else:
            if shadow.slow_due(now):
                order+=1;R=cert.remaining_reserves(index);delay=.002+.001*(order%2)
                shadow.schedule_reserve(ReserveMessage(order,now,now,now+delay,*R,ref.identifier),now)
                shadow.note_slow_sample(now)
            if index:
                previous=cert.trace['pH'][n*(index-1):n*index]
                maximum=float(previous.max());gross=float(np.maximum(previous,0).sum()*Tf/n)
            elif shadow.mode in (Mode.YIELD,Mode.TERMINAL_YIELD):
                raise ValueError('source Yield needs an actual already-guarded first tick')
            else:maximum=None;gross=0.
            decision=shadow.fast_tick(now,SettledBalances(now,*snapshot.balances,maximum,gross),signature,verify,qp_requested=qp_requested)
        if decision.guard is not None and first_guard is None:first_guard=index
        if not decision.failure and phase in ('Delay','Brake') and shadow.mode in (Mode.TRACK,Mode.RECOVER):
            shadow.mode=Mode.BRAKE
            shadow.suspend_qp(now,'planned_certified_brake')
            shadow.destination=Mode.TERMINAL_YIELD if shadow.terminal_latched else Mode.YIELD
            event=shadow._event('planned_certified_brake',now,route_index=index)
            decision=shadow._decision(now,event,dispatch=shadow._last_check.command_suffix)
        if not decision.failure and phase=='Yield' and shadow.mode==Mode.BRAKE:
            remaining=cert.trace['pH'][n*index:]
            decision=shadow.finish_brake(now,signature,YieldEntryVerification(signature,now,
                shadow.config.fixed_yield_policy_id,True,True,True,True,
                float(max(0.,remaining.max())),(len(cert.commands)-index)*Tf))
        policy=('pending' if shadow.mode==Mode.BRAKE and phase not in ('Delay','Brake','Yield')
                else 'fixed_yield' if shadow.mode in (Mode.YIELD,Mode.TERMINAL_YIELD)
                else 'certified' if phase in ('Delay','Brake')
                else 'nominal')
        if not decision.failure and shadow.mode in (Mode.YIELD,Mode.TERMINAL_YIELD) and phase!='Yield':
            raise ValueError('fixed-Yield forecast has a non-Yield command phase')
        reserve=shadow.reserve
        rows.append(dict(index=index,block_offset=offset,t_s=now,mode=shadow.mode.value,
            policy_mode=policy,scheduled_phase=phase,raw_theta_J=decision.theta_sw_J,
            theta_qp_J=decision.theta_qp_J,reserves_J=None if reserve is None else
            (reserve.R_E_J,reserve.R_H_J),reserve_order=decision.reserve_order,
            reserve_age_s=decision.reserve_age_s,guard=decision.guard,
            terminal_latched=shadow.terminal_latched,qp_allowed=decision.qp_allowed,
            actual_balances_J=tuple(snapshot.balances),failure=decision.failure,
            first_tick_reused=already,qp_activation=decision.qp_activation,
            shaping_update=decision.shaping_update))
        if decision.failure:break
        modes.append(policy)
    return PreflightResult(shadow,rows,modes,first_guard,len(modes))
