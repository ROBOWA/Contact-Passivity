"""Transactional offline native execution of an exact certified command block.

No public model is declared magically immutable. A block runs on a PRIVATE
model/data/controller/observer graph, without arbitrary caller callbacks.
Every native physical/account prefix and fast successor must equal the already
certified route. Public model/state/hand/config/reference/queue are checked
before execution and again before commit. Changed inputs reject the complete
transaction without advancing the public simulation. This is deterministic
offline simulation, not a hardware, asynchronous or realtime execution claim.

The owner must preflight its virtual supervisor decisions or end blocks at
supervisor/input/reference/payment boundaries. This helper does not skip or
implement those decisions. Active non-nominal QP steps retain the strict
single-step QP decision proof; the optional candidate mode executes that already
accepted torque while causally progressing its nominal reference. Nominal
Track/Recover, pending queues and certified Brake/fixed Yield are supported.
"""
from dataclasses import asdict,dataclass,field
import copy
import hashlib
import importlib
import json
from time import perf_counter

import mujoco
import numpy as np

from .circular_reference import CircularForceController
from .compliant_yield import FixedYieldController,apply_torque_limits,requested_yield_torque
from .dual_fast_step import FastSnapshot,model_signature,snapshot_signature
from .dual_ledger import DualLedger,DualLedgerObserver,KnownHumanForce
from .energy_state import controller_bytes,controller_from_bytes,_state_digest
from .force_control import ForceApproachController
from .holding import HoldingController,Simulation
from .oracle_physics import TaskMeter,integration_state,restore_state,HumanPort
from .recover_reference import RecoverCircularForceController
from .scene import ArmIndex
from .selective_ports import TaskModel
from .spring_hand import SmoothHandAnchor,QuinticAnchor
from .demo_hands import CompositeHand
from .stage8_circle import CenteredCircularForceController
from .contact_governor import ContactGovernedCircle
from .force_field import ForceFieldConfig,ForceObservation,velocity_field,validate_record


class BatchRejected(ValueError):
    pass


class RuntimeContactLedger(DualLedgerObserver):
    """Owned native observer with an independent structured contact branch."""
    def __init__(self,sim,config,paid,hand,*,carry_previous_known=False):
        self.paid,self.known_hand=paid,hand
        previous=sim.data.qfrc_applied.copy()
        if np.any(previous) and not carry_previous_known:
            raise ValueError('explicit previous known-force channel required')
        _hand_spec(hand)
        sim.data.qfrc_applied[:]=0
        try:
            channel=KnownHumanForce(sim,hand,body=hand.body if hand else 'link5',
                                    local=hand.local if hand else (0.,.04,.12))
        finally:sim.data.qfrc_applied[:]=previous
        super().__init__(sim,config,human=channel)

    def sample_contact(self,t):
        if self.paid.contact is None or t-self.paid.contact.time_s>1e-10:
            hand=self.known_hand
            active=(False if hand is None else hand.contact_active(t) if type(hand) is CompositeHand else
                    bool(hand.start-1e-10<=t<hand.end-1e-10))
            return self.paid.observe_contact(t,active)
        return self.paid.contact

    def pre(self,sim,t):
        self.sample_contact(t)
        super().pre(sim,t)


_CONTROLLERS=(CircularForceController,RecoverCircularForceController,CenteredCircularForceController,ContactGovernedCircle,
              ForceApproachController,HoldingController,FixedYieldController)
_SAFE_MODULES={'kuka_table_sim.force_control','kuka_table_sim.circular_reference',
    'kuka_table_sim.recover_reference','kuka_table_sim.trajectories',
    'kuka_table_sim.ft_sensor','kuka_table_sim.scene','kuka_table_sim.holding',
    'kuka_table_sim.compliant_yield','kuka_table_sim.contact_governor','kuka_table_sim.energy_state','kuka_table_sim.force_field'}
_SAFE_GRAPH_TYPES=frozenset(value for name in _SAFE_MODULES
    for value in vars(importlib.import_module(name)).values()
    if isinstance(value,type) and value.__module__==name) | {CenteredCircularForceController}


def _json_hash(value):
    return hashlib.sha256(json.dumps(value,sort_keys=True,allow_nan=False,
        separators=(',',':')).encode()).hexdigest()


def _controller_hash(controller):
    digest=hashlib.sha256()
    _state_digest(controller_from_bytes(controller_bytes(controller),None),digest)
    return digest.hexdigest()


def controller_state_hash(controller_or_blob):
    """Canonical augmented controller digest, excluding persistent model alias."""
    value=(controller_from_bytes(controller_or_blob,None) if isinstance(controller_or_blob,bytes)
           else controller_from_bytes(controller_bytes(controller_or_blob),None))
    digest=hashlib.sha256();_state_digest(value,digest)
    return digest.hexdigest()


def _assert_owned_graph(value,seen=None):
    """Reject custom callbacks/classes before serializing the accepted controller."""
    seen=set() if seen is None else seen
    if id(value) in seen:return
    seen.add(id(value))
    if isinstance(value,np.ndarray) and value.dtype.hasobject:
        raise BatchRejected('object arrays are not a closed controller graph')
    if value is None or isinstance(value,(str,bytes,bool,int,float,np.generic,np.ndarray,mujoco.MjModel,mujoco.MjData)):
        return
    if isinstance(value,dict):
        for item in value.values():_assert_owned_graph(item,seen)
    elif isinstance(value,(list,tuple)):
        for item in value:_assert_owned_graph(item,seen)
    elif type(value) in _SAFE_GRAPH_TYPES and hasattr(value,'__dict__'):
        for item in vars(value).values():_assert_owned_graph(item,seen)
    else:
        raise BatchRejected('unsupported mutable/callback controller graph: '+type(value).__name__)


def _hand_spec(hand):
    if hand is None:return None
    if type(hand) is CompositeHand:
        return dict(kind='composite',program=hand.to_dict())
    if type(hand) is not SmoothHandAnchor or type(hand.anchor_fn) is not QuinticAnchor:
        raise BatchRejected('batch requires structured SmoothHandAnchor/QuinticAnchor; no arbitrary hand callback')
    if any(name in vars(hand) for name in ('__call__','sample','window')):
        raise BatchRejected('overridden hand callback')
    return dict(kind='smooth',K=hand.K0.tolist(),D=hand.D0.tolist(),start=hand.start,ramp=hand.ramp,
        hold=hand.hold,body=hand.body,local=hand.local.tolist(),
        anchor_initial=hand.anchor_fn.initial.tolist(),anchor_final=hand.anchor_fn.final.tolist(),
        anchor_start=hand.anchor_fn.start,anchor_duration=hand.anchor_fn.duration)


def _private_hand(spec):
    if spec is None:return None
    if spec['kind']=='composite':return CompositeHand.from_dict(spec['program'])
    hand=SmoothHandAnchor(QuinticAnchor(spec['anchor_initial'],spec['anchor_final'],
        spec['anchor_start'],spec['anchor_duration']),spec['K'],spec['D'],
        start=spec['start'],ramp=spec['ramp'],hold=spec['hold'],
        body=spec['body'],local=spec['local'])
    for array in [hand.K0,hand.D0,hand.local,hand.anchor_fn.initial,hand.anchor_fn.final]:
        array.flags.writeable=False
    return hand


def _observer_type(observer):
    # Import lazily: ContactLedger adds only independently sampled known-contact
    # history to the accepted native observer; its private paid state is copied.
    from .recovery_study import ContactLedger
    if type(observer) not in (DualLedgerObserver,ContactLedger,RuntimeContactLedger):
        raise BatchRejected('unsupported observer callback')
    return type(observer)


def _capture_guard(sim,cert,queue,reference_id,queue_id):
    if type(sim) is not Simulation or sim.recorder is not None or sim.oracle is not None:
        raise BatchRejected('batch accepts native Simulation with no recorder/oracle callbacks')
    if any(name in vars(sim) for name in ('step','advance')):
        raise BatchRejected('overridden native simulation callback')
    for name in dir(mujoco):
        if name.startswith('get_mjcb_') and getattr(mujoco,name)() is not None:
            raise BatchRejected('custom native MuJoCo callback is not supported')
    observer=getattr(sim,'power_observer',None)
    _observer_type(observer)
    if any(name in vars(observer) for name in ('pre','post','sample_contact')):
        raise BatchRejected('overridden observer callback')
    if (type(observer.ledger) is not DualLedger or any(x in vars(observer.ledger) for x in ('settle','closure','paid_refill')) or
        type(observer.task) is not TaskMeter or 'sample' in vars(observer.task) or
        type(observer.predictor) is not TaskModel or 'sample' in vars(observer.predictor)):
        raise BatchRejected('overridden ledger/task/predictor callback')
    if hasattr(observer,'paid'):
        from .paid_recovery import PaidRecovery
        if type(observer.paid) is not PaidRecovery or any(x in vars(observer.paid) for x in ('observe_contact','_event','step')):
            raise BatchRejected('overridden contact/recovery callback')
        if observer.paid.contact is not None and observer.paid.contact.time_s>sim.data.time+1e-10:
            raise BatchRejected('future contact history cannot stand in for actual current history')
    if observer._ready or sim.n_steps%sim.timing.control_interval:
        raise BatchRejected('batch requires complete fast/native boundary')
    if type(sim.controller) not in _CONTROLLERS or any(x in vars(sim.controller) for x in ('compute','observe')):
        raise BatchRejected('unsupported/overridden controller callback')
    if hasattr(sim.controller,'model') and sim.controller.model is not sim.model:
        raise BatchRejected('controller and actual native model differ')
    _assert_owned_graph(sim.controller)
    human=observer.human
    if type(human) is not KnownHumanForce or np.any(human.base) or 'apply' in vars(human):
        raise BatchRejected('exact known human channel with zero unmetered base required')
    hand=human.force_fn
    if hand is not cert._common.hand:
        raise BatchRejected('actual hand identity differs from certified complete trace')
    if hand is not None and (human.port.body_name!=hand.body or not np.array_equal(human.port.local,hand.local)):
        raise BatchRejected('actual and certified human material points differ')
    if sim.disturbance!=human.apply or np.any(sim.data.xfrc_applied):
        raise BatchRejected('unexpected disturbance callback/channel')
    if hasattr(observer,'known_hand') and observer.known_hand is not hand:
        raise BatchRejected('contact and physical hand traces disagree')
    snapshot=FastSnapshot.capture(sim,observer.ledger)
    ledger=observer.ledger
    ledger_values={k:v for k,v in vars(ledger).items() if k not in ('state','config')}
    predictor=model_signature(observer.predictor.model)
    return dict(model_sha256=model_signature(sim.model),snapshot_sha256=snapshot_signature(snapshot),
        controller_sha256=_controller_hash(sim.controller),hand=_hand_spec(hand),
        hand_identity=id(hand),reference_id=reference_id,queue_id=queue_id,
        queue_sha256=hashlib.sha256(queue.dtype.str.encode()+str(queue.shape).encode()+queue.tobytes()).hexdigest(),
        config=_json_hash(dict(timing=asdict(sim.timing),observer=asdict(observer.config),
            ledger=asdict(ledger.config),gravity_reference=observer.gravity_reference_z,
            predictor_stride=observer.predictor_stride,predictor_model=predictor,
            arm={key:(value.tolist() if isinstance(value,np.ndarray) else value) for key,value in vars(sim.arm).items()},
            q_home=sim.q_home.tolist())),
        ledger_values=ledger_values,n_steps=sim.n_steps,n_updates=sim.n_control_updates,
        observer_rows=len(observer.rows),paid_state=(None if not hasattr(observer,'paid') else
            _paid_digest(observer.paid)))


def _paid_digest(paid):
    values={}
    for key,value in vars(paid).items():
        if key=='events':continue
        values[key]=asdict(value) if hasattr(value,'__dataclass_fields__') else value
    values['event_count']=len(paid.events)
    return _json_hash(values)


@dataclass
class PreparedBatch:
    sim: object=field(repr=False)
    cert: object=field(repr=False)
    cursor: int
    count: int
    identity: object
    reference_id: str
    queue_id: str
    policy_modes: tuple
    guard: dict
    coverage: object=field(repr=False)
    queue: np.ndarray=field(repr=False)
    boundary_state_id: str | None=None
    preparation_seconds: float=0.
    used: bool=False
    specification_sha256: str=''
    controller_state_hashes: tuple | None=None


def _prepared_signature(p):
    return _json_hash(dict(cursor=p.cursor,count=p.count,identity=asdict(p.identity),
        cert_instance=id(p.cert._coverage_nonce),reference_id=p.reference_id,
        queue_id=p.queue_id,policy_modes=p.policy_modes,boundary_state_id=p.boundary_state_id,
        controller_state_hashes=p.controller_state_hashes))


@dataclass
class BatchResult:
    fast_steps: int
    native_steps: int
    final_snapshot: object
    native_rows: list
    seconds: dict
    metadata: dict


def prepare_batch(sim,cert,cursor,count,*,identity=None,reference_id=None,queue_id=None,
                  pending_commands=None,policy_modes=None,boundary_state_id=None,
                  controller_states=None):
    started=perf_counter();identity=cert.identity if identity is None else identity
    reference_id=identity.reference_id if reference_id is None else reference_id
    queue_id=identity.pending_id if queue_id is None else queue_id
    if reference_id!=identity.reference_id or queue_id!=identity.pending_id:
        raise BatchRejected('reference/queue revision differs from route identity')
    if (not isinstance(cursor,(int,np.integer)) or cursor<0 or
        not isinstance(count,(int,np.integer)) or count<=0 or cursor+count>len(cert.commands)):
        raise BatchRejected('positive unexpired complete block required')
    if pending_commands is not None and not isinstance(pending_commands,np.ndarray):
        raise BatchRejected('guarded pending queue must be its live numpy array')
    if pending_commands is not None and pending_commands.dtype!=np.float64:
        raise BatchRejected('live pending queue must use float64 without a hidden conversion copy')
    queue=np.empty((0,7)) if pending_commands is None else np.asarray(pending_commands,float)
    if queue.ndim!=2 or queue.shape[1]!=7 or not np.all(np.isfinite(queue)):
        raise BatchRejected('finite pending request queue required')
    guard=_capture_guard(sim,cert,queue,reference_id,queue_id)
    if (getattr(sim.controller,'force_field_config',ForceFieldConfig()) != cert._prefix_replay.limits.force_field):
        raise BatchRejected('force-field behavior configuration differs from certificate')
    if sim.power_observer.ledger.config.native_force_upper_advisory!=cert._prefix_replay.limits.native_force_upper_advisory:
        raise BatchRejected('native verification/actual ledger policy mismatch')
    if guard['model_sha256']!=identity.model_sha256:
        raise BatchRejected('actual native model differs from certified model')
    source=FastSnapshot.capture(sim,sim.power_observer.ledger)
    coverage=cert.check_boundary(cursor,source,identity,boundary_state_id=boundary_state_id)
    if not coverage.valid:raise BatchRejected(coverage.reason)
    phases=cert.phases[cursor:cursor+count]
    if policy_modes is None:
        policy_modes=tuple('nominal' if p in ('Track','Recover') else
                           'fixed_yield' if p=='Yield' else 'certified' for p in phases)
    elif isinstance(policy_modes,str):policy_modes=(policy_modes,)*count
    else:policy_modes=tuple(policy_modes)
    if len(policy_modes)!=count or any(m not in ('nominal','candidate','pending','fixed_yield','certified') for m in policy_modes):
        raise BatchRejected('one supported policy mode per fast command required')
    if any(m=='certified' and p not in ('Delay','Brake') for m,p in zip(policy_modes,phases)):
        raise BatchRejected('only Brake/delay may freeze reference with certified-only commands')
    for k,mode in enumerate(policy_modes):
        if mode=='pending' and (len(queue)<=k or not np.array_equal(queue[k],cert.commands[cursor+k])):
            raise BatchRejected('pending mode requires the exact live already-processed ready-command queue')
    prepared=PreparedBatch(sim,cert,int(cursor),int(count),identity,reference_id,queue_id,
        policy_modes,guard,coverage,queue,boundary_state_id,perf_counter()-started)
    if controller_states is not None:
        if len(controller_states)!=count+1:
            raise BatchRejected('N+1 augmented controller schedule states required')
        hashes=tuple(controller_state_hash(value) if isinstance(value,bytes) else value for value in controller_states)
        if any(not isinstance(value,str) or len(value)!=64 for value in hashes):
            raise BatchRejected('controller schedule requires trusted bytes or canonical SHA256 values')
        if hashes[0]!=guard['controller_sha256']:
            raise BatchRejected('actual augmented controller does not match scheduled initial state')
        prepared.controller_state_hashes=hashes
    prepared.specification_sha256=_prepared_signature(prepared)
    return prepared


class _OwnedCommandQueue:
    def __init__(self,branch,controller,prepared,hand):
        self.branch,self.original,self.prepared,self.hand=branch,controller,prepared,hand
        self.start_step=branch.n_steps;self.tau_cmd=prepared.cert.commands[prepared.cursor].copy()
        self.eval_data=mujoco.MjData(branch.model)
        self.port=HumanPort(branch.model,hand.body if hand else 'link5',hand.local if hand else (0.,.04,.12))

    def _evaluate(self,data):
        d=self.eval_data;m=self.branch.model
        restore_state(m,d,integration_state(m,data))
        mujoco.mj_step1(m,d)
        point,velocity,*_=self.port.sample(d,np.zeros(3))
        force=np.zeros(3) if self.hand is None else self.hand(float(d.time),point,velocity)
        self.port.apply(d,force,np.zeros(m.nv));mujoco.mj_forward(m,d)
        return d

    def compute(self,data):
        p=self.prepared;k=(self.branch.n_steps-self.start_step)//self.branch.timing.control_interval
        wanted=p.cert.commands[p.cursor+k];mode=p.policy_modes[k]
        if mode in ('nominal','candidate','fixed_yield'):
            d=self._evaluate(data)
            config=p.cert._prefix_replay.limits.force_field
            if config.enabled and mode in ('nominal','candidate'):
                point,velocity,*_=self.port.sample(d,np.zeros(3))
                force=np.zeros(3) if self.hand is None else self.hand(float(d.time),point,velocity)
                sample=ForceObservation(float(d.time),self.port.body_name,tuple(self.port.local),tuple(force),'simulated_current_force')
                index=p.cursor+k
                record=json.loads(p.cert.objective_records[index]) if index<len(p.cert.objective_records) else None
                if record is None:
                    if velocity_field(config,sample)['active']:raise BatchRejected('active field lacks saved objective')
                else:
                    try:field=validate_record(record,config,sample,snapshot_signature(p.cert.snapshots[index]),wanted)
                    except ValueError as exc:raise BatchRejected(str(exc)) from exc
                    if field['active'] and mode!='candidate':raise BatchRejected('active field cannot use nominal optimum shortcut')
            request=(self.original.compute(d) if mode in ('nominal','candidate') else
                requested_yield_torque(self.branch.model,d,self.branch.arm))
            previous=p.cert.snapshots[p.cursor+k].previous
            actual=apply_torque_limits(request,previous,self.branch.arm.torque_limit,
                np.asarray(p.cert._prefix_replay.limits.slew_Nm_s),self.branch.timing.control_period)
            if mode=='candidate' and config.enabled and record is not None and not np.array_equal(actual,record['nominal_Nm']):
                raise BatchRejected('saved field nominal differs from causal controller')
            if mode!='candidate' and not np.allclose(actual,wanted,atol=1e-10,rtol=0):
                raise BatchRejected('causal controller/reference left exact certified torque route')
            if mode in ('nominal','candidate') and hasattr(self.original,'filter_intervened'):
                # compute() consumed the PREVIOUS executed-command flag. Set
                # this command's actual deviation afterward for NEXT tick's
                # existing integrator freeze, including external slew and QP.
                self.original.filter_intervened=bool(np.max(abs(wanted-request))>1e-10)
        self.tau_cmd=wanted.copy()
        return wanted.copy()

    def observe(self,model,data,t):
        observe=getattr(self.original,'observe',None)
        if observe is not None:observe(model,data,t)

    def __getattr__(self,name):
        return getattr(self.original,name)


def _private_branch(p):
    sim=p.sim;source=sim.power_observer
    branch=Simulation.__new__(Simulation)
    branch.model=copy.deepcopy(sim.model);branch.timing=copy.deepcopy(sim.timing)
    branch.arm=ArmIndex.from_model(branch.model);branch.q_home=sim.q_home.copy()
    branch.data=mujoco.MjData(branch.model);mujoco.mj_copyData(branch.data,branch.model,sim.data)
    branch.n_steps,branch.n_control_updates=sim.n_steps,sim.n_control_updates
    branch.recorder=branch.oracle=None
    hand=_private_hand(p.guard['hand'])
    controller=controller_from_bytes(controller_bytes(sim.controller),branch.model)
    observer=copy.copy(source);observer.model=branch.model;observer.rows=list(source.rows)
    observer.ledger=copy.deepcopy(source.ledger);observer.task=TaskMeter(branch.model)
    observer.predictor=copy.deepcopy(source.predictor);observer._final=mujoco.MjData(branch.model)
    observer._gravity_endpoint=mujoco.MjData(branch.model)
    old_force=branch.data.qfrc_applied.copy();branch.data.qfrc_applied[:]=0
    observer.human=KnownHumanForce(branch,hand,body=source.human.port.body_name,local=source.human.port.local)
    branch.data.qfrc_applied[:]=old_force
    observer._ready=False
    if hasattr(source,'paid'):
        observer.__class__=RuntimeContactLedger
        observer.paid=copy.copy(source.paid);observer.paid.events=list(source.paid.events)
        observer.known_hand=hand
    branch.power_observer=observer;branch.disturbance=observer.human.apply
    branch.controller=_OwnedCommandQueue(branch,controller,p,hand)
    return branch


def _execute_owned_block(p):
    branch=_private_branch(p);cert=p.cert;n=branch.timing.control_interval
    source_rows=len(branch.power_observer.rows)
    for j in range(p.count*n):
        branch.step();index=p.cursor*n+j;trace=cert.trace;row=branch.power_observer.rows[-1]
        if (not np.array_equal(branch.data.qpos,trace['q'][index]) or
            not np.array_equal(branch.data.qvel,trace['v'][index]) or
            not np.array_equal(row['tau_a'],trace['tau_a'][index]) or
            not np.array_equal(row['human_force'],trace['human_force'][index]) or
            not np.array_equal(row['human_point'],trace['human_point'][index]) or
            not np.array_equal(row['human_velocity'],trace['human_v'][index]) or
            not np.array_equal([row['b_E'],row['B_H']],trace['balances'][index]) or
            row['P_a']!=trace['Pa'][index] or row['p_H']!=trace['pH'][index] or
            row['task_force'][2]!=trace['Fn'][index]):
            raise BatchRejected('private actual native prefix differs from certified physical/account trace')
        if branch.power_observer.ledger.config.controller_accounting=='gravity_settled':
            for key in ('delta_U_g_J','U_g_end'):
                if key not in trace or row[key]!=trace[key][index]:
                    raise BatchRejected('gravity settlement differs from certified native prefix')
        if (j+1)%n==0:
            if branch.power_observer.ledger.config.native_force_upper_advisory:
                from .contact_policy import attach_native_diagnostics
                attach_native_diagnostics(branch.power_observer.rows[-n:],
                    {key:values[index-n+1:index+1] for key,values in trace.items() if key in ('Fn','Fn_end')})
            expected=cert.snapshots[p.cursor+(j+1)//n]
            actual=FastSnapshot.capture(branch,branch.power_observer.ledger)
            if snapshot_signature(actual)!=snapshot_signature(expected):
                raise BatchRejected('private full fast successor differs from exact certified boundary')
            if (p.controller_state_hashes is not None and
                controller_state_hash(branch.controller.original)!=p.controller_state_hashes[(j+1)//n]):
                raise BatchRejected('causal augmented controller does not match scheduled fast state')
    if model_signature(branch.model)!=p.identity.model_sha256:
        raise BatchRejected('private model changed during owned execution')
    return branch,branch.power_observer.rows[source_rows:]


def commit_batch(p,*,reference_id=None,queue_id=None):
    started=perf_counter()
    if p.used:raise BatchRejected('prepared batch already consumed')
    if _prepared_signature(p)!=p.specification_sha256:
        raise BatchRejected('prepared reference/mode/queue specification changed')
    reference_id=p.reference_id if reference_id is None else reference_id
    queue_id=p.queue_id if queue_id is None else queue_id
    if _capture_guard(p.sim,p.cert,p.queue,reference_id,queue_id)!=p.guard:
        raise BatchRejected('public model/state/hand/config/reference/queue changed before execution')
    private_started=perf_counter();branch,rows=_execute_owned_block(p)
    native_seconds=perf_counter()-private_started
    # No caller callbacks run between this complete optimistic guard and the
    # synchronous state/ledger/row commit. Public drift is never overwritten.
    if _capture_guard(p.sim,p.cert,p.queue,reference_id,queue_id)!=p.guard:
        raise BatchRejected('public model/state/hand/config/reference/queue changed before commit')
    if _prepared_signature(p)!=p.specification_sha256:
        raise BatchRejected('prepared specification changed before commit')
    coverage=p.cert.check_after_coverage(p.cursor,FastSnapshot.capture(p.sim,p.sim.power_observer.ledger),
        p.identity,p.coverage,boundary_state_id=p.boundary_state_id)
    if not coverage.valid:raise BatchRejected(coverage.reason)
    sim=p.sim;observer=sim.power_observer;private=branch.power_observer
    controller=controller_from_bytes(controller_bytes(branch.controller.original),sim.model)
    mujoco.mj_copyData(sim.data,sim.model,branch.data)
    sim.n_steps,sim.n_control_updates=branch.n_steps,branch.n_control_updates
    sim.controller=controller
    for key,value in vars(private.ledger).items():
        if key=='state':
            vars(observer.ledger.state).update(vars(value))
        else:setattr(observer.ledger,key,value)
    observer.rows.extend(rows)
    for key in ('_last_q','_last_v','_velocity','_position','_storage','_kinetic','_ug','_mass','_bias','_snapshot','_ready'):
        if hasattr(private,key):setattr(observer,key,copy.deepcopy(getattr(private,key)))
    for key in ('force','sample','time'):
        setattr(observer.human,key,copy.deepcopy(getattr(private.human,key)))
    if hasattr(observer,'paid'):
        original_count=len(observer.paid.events)
        observer.paid.events.extend(private.paid.events[original_count:])
        vars(observer.paid).update({key:value for key,value in vars(private.paid).items() if key!='events'})
    p.used=True
    return BatchResult(p.count,p.count*sim.timing.control_interval,
        FastSnapshot.capture(sim,observer.ledger),rows,
        dict(prepare=p.preparation_seconds,private_native=native_seconds,
             commit_total=perf_counter()-started),
        dict(scope='transactional exact deterministic native block; no realtime/asynchronous/hardware claim',
            all_native_prefixes_bit_identical=True,model_sha256=p.identity.model_sha256,
            maximum_actual_debit_error_J=0.,controller_schedule_checked=p.controller_state_hashes is not None,
            final_controller_sha256=controller_state_hash(sim.controller),
            no_floor_clipping=True,arbitrary_callbacks_invoked=False,
            owner_virtual_supervisor_preflight_required=True))


def batch_commit(sim,cert,cursor,count,**kwargs):
    return commit_batch(prepare_batch(sim,cert,cursor,count,**kwargs))


@dataclass
class BatchAttempt:
    committed: bool
    reason: str | None
    requested_fast_steps: int
    fast_steps_applied: int
    snapshot_before_sha256: str
    snapshot_after_sha256: str
    result: BatchResult | None=field(default=None,repr=False)

    def summary(self):
        """Small log record; never serialize native rows into event history."""
        return dict(committed=self.committed,reason=self.reason,
            requested_fast_steps=self.requested_fast_steps,fast_steps_applied=self.fast_steps_applied,
            snapshot_before_sha256=self.snapshot_before_sha256,
            snapshot_after_sha256=self.snapshot_after_sha256,
            public_snapshot_unchanged=self.snapshot_before_sha256==self.snapshot_after_sha256,
            uncommitted_rejection=not self.committed)


def _try_transaction(sim,count,action):
    before_steps=sim.n_steps
    before=snapshot_signature(FastSnapshot.capture(sim,sim.power_observer.ledger))
    try:
        result=action()
    except BatchRejected as exc:
        applied=sim.n_steps-before_steps
        if applied:
            raise RuntimeError('transactional rejection occurred after public native advancement') from exc
        after=snapshot_signature(FastSnapshot.capture(sim,sim.power_observer.ledger))
        # Preserve an external change detected by the optimistic guard. Do not
        # restore state/model or pretend an external edit was our actuation.
        return BatchAttempt(False,str(exc),count,0,before,after)
    after=snapshot_signature(FastSnapshot.capture(sim,sim.power_observer.ledger))
    return BatchAttempt(True,None,count,result.fast_steps,before,after,result)


def try_commit_batch(prepared,**kwargs):
    """Catch only an audited pre-commit rejection; unexpected faults still raise."""
    return _try_transaction(prepared.sim,prepared.count,lambda:commit_batch(prepared,**kwargs))


def try_batch_commit(sim,cert,cursor,count,**kwargs):
    """Return explicit committed/uncommitted status without weakening any gate."""
    return _try_transaction(sim,count,lambda:batch_commit(sim,cert,cursor,count,**kwargs))
