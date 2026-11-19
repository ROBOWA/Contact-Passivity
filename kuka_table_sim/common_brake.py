"""One actual-dynamics Brake -> fixed-Yield trajectory for paired reserves.

This module does not select between Track/Brake/Yield or implement recovery.
It replays a prescribed, actuator-processed finite policy on isolated data.
The same realized trajectory supplies E and H prefix debits, including delay,
upper overflow and the attached fixed-Yield segment. A failed rollout is never
a verified fallback merely because its truncated reserve is small.
"""
from dataclasses import dataclass, field
from time import perf_counter

import mujoco
import numpy as np

from .compliant_yield import FixedYieldConfig, requested_yield_torque, apply_torque_limits
from .dual_fast_step import FastLimits, FastReplay, FastSnapshot, snapshot_signature
from .holding import full_mass_matrix
from .oracle_physics import restore_state


@dataclass(frozen=True)
class BrakeConfig:
    brake_duration_s: float = .08
    yield_duration_s: float = .08
    initial_delay_steps: int = 1
    kp_joint_s2: float = 400.
    kd_joint_s: float = 40.
    active_entry_speed_m_s: float = .001
    joint_stop_speed_rad_s: float = .03
    yield_pH_tolerance_W: float = 1e-7
    limits: FastLimits = field(default_factory=lambda: FastLimits(force_low_N=0.))
    strategy: str = 'joint_quintic'

    def __post_init__(self):
        if self.strategy not in ('joint_quintic','yield_damping'):
            raise ValueError('known fixed braking strategy required')
        values=(self.brake_duration_s,self.yield_duration_s,self.kp_joint_s2,
                self.kd_joint_s,self.active_entry_speed_m_s,
                self.joint_stop_speed_rad_s,self.yield_pH_tolerance_W)
        if not all(np.isfinite(x) and x>=0 for x in values):
            raise ValueError('finite nonnegative Brake/Yield parameters required')
        if self.brake_duration_s<=0 or self.yield_duration_s<=0 or self.initial_delay_steps<0:
            raise ValueError('positive finite horizons and nonnegative delay required')


@dataclass(frozen=True)
class AugmentedBrakeState:
    snapshot: FastSnapshot
    captured_time_s: float
    task_mode: str = 'Track'
    contact_mode: str = 'known-smooth'
    task_phase_rad: float | None = None
    human_anchor_phase: str = 'scripted'
    pending_commands: np.ndarray | None = None

    def __post_init__(self):
        if not np.isfinite(self.captured_time_s):raise ValueError('finite captured time required')
        if self.task_phase_rad is not None and not np.isfinite(self.task_phase_rad):
            raise ValueError('finite task phase required')
        pending=self.pending_commands
        if pending is not None and (np.ndim(pending)!=2 or np.shape(pending)[1]!=7 or not np.all(np.isfinite(pending))):
            raise ValueError('pending commands must be finite N by 7 requests')

    @classmethod
    def capture(cls,sim,ledger,*,task_mode='Track',contact_mode='known-smooth',
                human_anchor_phase='scripted',pending_commands=None):
        phase=getattr(sim.controller,'circle_phase',None)
        pending=None if pending_commands is None else np.asarray(pending_commands,float).copy()
        if pending is not None and (pending.ndim!=2 or pending.shape[1]!=7 or not np.all(np.isfinite(pending))):
            raise ValueError('pending commands must be finite N by 7 requests')
        return cls(FastSnapshot.capture(sim,ledger),float(sim.data.time),task_mode,
                   contact_mode,None if phase is None else float(phase),
                   str(human_anchor_phase),pending)


def paired_prefix_reserves(prefix_debits):
    """R_i=max_{s including 0} d_i(s), not terminal net debit."""
    debits=np.asarray(prefix_debits,float)
    if debits.ndim!=2 or debits.shape[1]!=2 or not np.all(np.isfinite(debits)):
        raise ValueError('finite paired E/H prefix array required')
    return np.maximum(0.,debits.max(axis=0)) if len(debits) else np.zeros(2)


@dataclass
class CommonBrakeResult:
    feasible: bool
    first_failure: dict | None
    commands: np.ndarray
    requested_commands: np.ndarray
    phases: tuple
    snapshots: list
    trace: dict
    reserves_J: np.ndarray
    seconds: float
    metadata: dict

    @property
    def R_E(self):return float(self.reserves_J[0])

    @property
    def R_H(self):return float(self.reserves_J[1])


def quintic_coefficients(q0,v0,a0,qf,vf,duration):
    """Joint C2 reference. It is never directly installed in the plant."""
    T=float(duration)
    coeff=np.zeros((6,len(q0)))
    coeff[:3]=np.asarray(q0),np.asarray(v0),.5*np.asarray(a0)
    target=np.array([qf-(q0+T*v0+.5*T*T*a0),vf-(v0+T*a0),-a0])
    matrix=np.array([[T**3,T**4,T**5],[3*T*T,4*T**3,5*T**4],
                     [6*T,12*T*T,20*T**3]])
    coeff[3:]=np.linalg.solve(matrix,target)
    return coeff


def evaluate_quintic(coeff,t):
    return (np.array([t**k for k in range(6)])@coeff,
            np.array([0.]+[k*t**(k-1) for k in range(1,6)])@coeff,
            np.array([0.,0.]+[k*(k-1)*t**(k-2) for k in range(2,6)])@coeff)


class CommonBrakeRollout:
    def __init__(self,sim,*,hand=None,config=BrakeConfig(),yield_config=FixedYieldConfig(),
                 normal_time_scale=1.,sim_truth=True):
        self.config,self.yield_config,self.hand=config,yield_config,hand
        self.replay=FastReplay(sim,hand=hand,normal_time_scale=normal_time_scale,
                               sim_truth=sim_truth,limits=config.limits)
        self.model=self.replay.model
        self.eval_data=mujoco.MjData(self.model)
        self.Tf=sim.timing.control_period
        for duration in (config.brake_duration_s,config.yield_duration_s):
            if abs(duration/self.Tf-round(duration/self.Tf))>1e-8:
                raise ValueError('horizons must be integer fast steps')

    def _evaluate(self,snapshot):
        m,d=self.model,self.eval_data
        restore_state(m,d,snapshot.state)
        d.ctrl[self.replay.arm.actuator_ids]=snapshot.previous
        mujoco.mj_step1(m,d)
        point,velocity,*_=self.replay.port.sample(d,np.zeros(3))
        force=np.zeros(3) if self.hand is None else self.hand(float(d.time),point,velocity)
        self.replay.port.apply(d,force,np.zeros(m.nv))
        mujoco.mj_forward(m,d)
        return d,point,velocity,np.asarray(force)

    def _first_failure(self,result,phase,source=None):
        a=result.trace
        if not a:return dict(kind=result.reasons[0],phase=phase)
        if 'torque_slew' in result.reasons:
            return dict(kind='torque_slew',phase=phase,time_s=float(a['t'][0]))
        for j in range(len(a['t'])):
            if phase=='Yield' and a['pH'][j]>self.config.yield_pH_tolerance_W:
                return dict(kind='yield_positive_human_power',phase=phase,
                            time_s=float(a['t'][j]),substep=j,p_H_W=float(a['pH'][j]),
                            tolerance_W=self.config.yield_pH_tolerance_W,
                            human_point_m=a['human_point'][j].tolist(),
                            human_velocity_m_s=a['human_v'][j].tolist(),
                            human_force_N=a['human_force'][j].tolist())
            for column,name in [(0,'controller_floor'),(1,'human_floor')]:
                if a['balances'][j,column]<-self.config.limits.energy_tolerance_J:
                    return dict(kind=name,phase=phase,time_s=float(a['t_end'][j]),
                                substep=j,balance_J=float(a['balances'][j,column]))
            if a['unexpected'][j]:
                return dict(kind='unexpected_contact',phase=phase,time_s=float(a['t'][j]),substep=j)
            if source is not None:
                residual,names,tolerances,raw=self.replay.hard_values(source,
                    {key:value[j:j+1] for key,value in a.items()})
                bad=np.flatnonzero(residual>0)
                if len(bad):
                    k=int(bad[0])
                    return dict(kind='physical_prefix',row=names[k],phase=phase,
                        time_s=float(a['t_end'][j]),substep=j,
                        residual=float(raw[k]),tolerance=float(tolerances[k]))
        if not result.accepted:return dict(kind=result.reasons[0],phase=phase,
            time_s=float(a['t_end'][0]),detail=result.reasons)
        return None

    def _finish(self,initial,snapshots,commands,requests,phases,parts,failure,started,metadata):
        trace={}
        if parts:
            trace={key:np.concatenate([part[key] for part in parts]) for key in parts[0]}
            trace['debit']=initial.balances-trace['balances']
            trace['phase']=np.concatenate([np.full(len(part['t']),phase) for part,phase in zip(parts,phases)])
        prefix=trace.get('debit',np.zeros((0,2)))
        reserves=paired_prefix_reserves(prefix)
        metadata.update(full_horizon_completed=failure is None,
            snapshot_sha256=snapshot_signature(initial),sim_truth=self.replay.sim_truth,
            model_sha256=self.replay.model_sha256,normal_time_scale=self.replay.normal_time_scale,
            terminal_net_debits_J=prefix[-1].tolist() if len(prefix) else [0.,0.],
            lower_floors_clipped=False,scope='finite deterministic original-model rollout; no uniform backup proof')
        if initial.controller_accounting!='actuator_work':
            metadata.update(controller_accounting=initial.controller_accounting,
                gravity_reference_z=initial.gravity_reference_z,
                controller_debit_scope='actual actuator work minus signed same-native-step conservative ΔUg, plus upper spill')
        if len(prefix):
            yields=trace['phase']=='Yield'
            metadata.update(minimum_balances_J=trace['balances'].min(axis=0).tolist(),
                max_positive_p_H_Yield_W=float(max(0.,trace['pH'][yields].max())) if np.any(yields) else None,
                positive_human_work_Yield_J=float(np.maximum(trace['pH'][yields],0).sum()*self.model.opt.timestep),
                positive_human_work_Brake_J=float(np.maximum(trace['pH'][~yields],0).sum()*self.model.opt.timestep),
                ledger_closure_max_J=float(abs(trace['ledger_error']).max()),
                actual_delay_s=float(sum(p=='Delay' for p in phases)*self.Tf))
        return CommonBrakeResult(failure is None,failure,np.asarray(commands).reshape(-1,7),
            np.asarray(requests).reshape(-1,7),tuple(phases),snapshots,trace,reserves,
            perf_counter()-started,metadata)

    def _advance(self,current,request,phase,snapshots,commands,requests,phases,parts):
        actual=apply_torque_limits(request,current.previous,self.replay.arm.torque_limit,
                                   np.asarray(self.config.limits.slew_Nm_s),self.Tf)
        result=self.replay.replay(current,actual)
        commands.append(actual.copy());requests.append(np.asarray(request).copy());phases.append(phase)
        if result.trace:
            parts.append(result.trace)
            final=result.trace['balances'][-1]
            following=FastSnapshot(result.final_state.copy(),float(final[0]+current.E_min),
                float(final[1]),current.E_min,current.E_cap,current.H_cap,
                result.trace['tau_a'][-1].copy(),current.controller_accounting,current.gravity_reference_z)
            snapshots.append(following)
        else:following=current
        return following,self._first_failure(result,phase,current)

    def plan(self,augmented):
        if isinstance(augmented,FastSnapshot):
            d,_,_,_=self._evaluate(augmented)
            augmented=AugmentedBrakeState(augmented,float(d.time))
        start=perf_counter();initial=augmented.snapshot;current=initial
        snapshots=[initial];commands=[];requests=[];phases=[];parts=[];failure=None
        pending=augmented.pending_commands
        if pending is None:pending=np.tile(initial.previous,(self.config.initial_delay_steps,1))
        metadata=dict(policy=('joint C2 quintic inverse-dynamics Brake -> same fixed compliant Yield'
            if self.config.strategy=='joint_quintic' else 'fixed shared-piY mass-damping Brake -> same fixed compliant Yield'),
            brake_strategy=self.config.strategy,
            captured_time_s=augmented.captured_time_s,task_mode=augmented.task_mode,
            contact_mode=augmented.contact_mode,task_phase_rad=augmented.task_phase_rad,
            frozen_task_phase=True,human_anchor_phase=augmented.human_anchor_phase,
            brake_duration_s=self.config.brake_duration_s,yield_duration_s=self.config.yield_duration_s,
            yield_entry_time_s=None,pending_commands_count=len(pending))
        if np.any(initial.balances<0):
            failure=dict(kind='initial_floor_crossing',phase=augmented.task_mode,
                time_s=augmented.captured_time_s,balances_J=initial.balances.tolist(),
                beyond_tolerance=bool(np.any(initial.balances < -self.config.limits.energy_tolerance_J)))
            return self._finish(initial,snapshots,commands,requests,phases,parts,failure,start,metadata)
        d,_,_,_=self._evaluate(initial)
        if abs(float(d.time)-augmented.captured_time_s)>1e-8:
            raise ValueError('captured timestamp differs from actual sampled state')
        for request in pending:
            current,failure=self._advance(current,request,'Delay',snapshots,commands,requests,phases,parts)
            if failure:return self._finish(initial,snapshots,commands,requests,phases,parts,failure,start,metadata)
        d,point,velocity,force=self._evaluate(current)
        q0,v0,a0=d.qpos.copy(),d.qvel.copy(),d.qacc.copy()
        T=self.config.brake_duration_s
        if self.config.strategy=='joint_quintic':
            vf=np.zeros(7)
            if np.linalg.norm(force)>1e-9:
                target=self.config.active_entry_speed_m_s*force/np.linalg.norm(force)
                self.replay.port.sample(d,force)
                vf=np.linalg.pinv(self.replay.port.jac,rcond=1e-8)@target
            qf=q0+.5*T*(v0+vf)+(T*T/12)*a0
            lo=self.model.jnt_range[:,0]+self.config.limits.joint_margin_rad
            hi=self.model.jnt_range[:,1]-self.config.limits.joint_margin_rad
            if np.any(qf<lo) or np.any(qf>hi):
                failure=dict(kind='brake_reference_joint_endpoint',phase='Brake',time_s=float(d.time))
                return self._finish(initial,snapshots,commands,requests,phases,parts,failure,start,metadata)
            coeff=quintic_coefficients(q0,v0,a0,qf,vf,T)
            metadata.update(brake_initial_qdd_rad_s2=a0.tolist(),brake_final_reference_q=qf.tolist(),
                            brake_final_reference_velocity=vf.tolist())
        else:
            metadata.update(policy='fixed shared-piY mass-damping Brake -> same fixed compliant Yield',
                brake_strategy='yield_damping',brake_initial_qdd_rad_s2=a0.tolist(),
                brake_torque_law='exact requested_yield_torque; no new gains or imposed kinematics')
        for k in range(round(T/self.Tf)):
            d,_,_,_=self._evaluate(current)
            if self.config.strategy=='yield_damping':
                request=requested_yield_torque(self.model,d,self.replay.arm,self.yield_config)
            else:
                qr,vr,ar=evaluate_quintic(coeff,k*self.Tf)
                commanded_accel=ar+self.config.kp_joint_s2*(qr-d.qpos)+self.config.kd_joint_s*(vr-d.qvel)
                request=(full_mass_matrix(self.model,d)@commanded_accel+d.qfrc_bias
                         -d.qfrc_constraint-d.qfrc_applied-d.qfrc_passive)
            current,failure=self._advance(current,request,'Brake',snapshots,commands,requests,phases,parts)
            if failure:return self._finish(initial,snapshots,commands,requests,phases,parts,failure,start,metadata)
        d,_,vh,_=self._evaluate(current)
        metadata.update(brake_end_time_s=float(d.time),
            handoff_joint_speed_max_rad_s=float(abs(d.qvel).max()),handoff_point_speed_m_s=float(np.linalg.norm(vh)))
        if abs(d.qvel).max()>self.config.joint_stop_speed_rad_s:
            failure=dict(kind='brake_handoff_not_stopped',phase='Brake',time_s=float(d.time),
                         joint_speed_max_rad_s=float(abs(d.qvel).max()))
            return self._finish(initial,snapshots,commands,requests,phases,parts,failure,start,metadata)
        if self.config.strategy=='yield_damping':
            _,_,vh,force=self._evaluate(current)
            pH=-float(force@vh)
            metadata['handoff_p_H_W']=pH
            if pH>self.config.yield_pH_tolerance_W:
                failure=dict(kind='brake_handoff_positive_human_power',phase='Brake',
                    time_s=float(d.time),p_H_W=pH,tolerance_W=self.config.yield_pH_tolerance_W)
                return self._finish(initial,snapshots,commands,requests,phases,parts,failure,start,metadata)
        metadata['yield_entry_time_s']=float(d.time)
        for _ in range(round(self.config.yield_duration_s/self.Tf)):
            d,_,_,_=self._evaluate(current)
            request=requested_yield_torque(self.model,d,self.replay.arm,self.yield_config)
            current,failure=self._advance(current,request,'Yield',snapshots,commands,requests,phases,parts)
            if failure:return self._finish(initial,snapshots,commands,requests,phases,parts,failure,start,metadata)
        return self._finish(initial,snapshots,commands,requests,phases,parts,None,start,metadata)

    def replay_tail(self,snapshot,commands,phases=None):
        """Reverify CURRENT state, including any upcoming Brake/Yield handoff.

        An all-Yield suffix is ongoing piY coverage: the caller must retain
        its already-validated entry. Do not impose another stopped entry on
        legitimate human-induced motion during ongoing compliant Yield.
        """
        started=perf_counter();current=snapshot;snapshots=[snapshot]
        actual=[];requests=[];parts=[];labels=[];failure=None
        commands=np.asarray(commands,float)
        if commands.ndim!=2 or commands.shape[1]!=7 or not np.all(np.isfinite(commands)):
            raise ValueError('finite N by 7 suffix required')
        phases=['Brake']*len(commands) if phases is None else list(phases)
        if len(phases)!=len(commands):raise ValueError('suffix phase lengths differ')
        if not len(commands) or 'Yield' not in phases:
            return self._finish(snapshot,snapshots,actual,requests,labels,parts,
                dict(kind='missing_terminal_yield_suffix',phase='Brake'),started,
                dict(policy='stored suffix rejected without terminal coverage',frozen_task_phase=True))
        first_yield=phases.index('Yield')
        metadata=dict(policy='stored suffix freshly reverified from current snapshot',
            frozen_task_phase=True,yield_entry_time_s=None,
            yield_membership_scope=('brake_to_yield_entry' if first_yield else
                'ongoing_yield_requires_prior_entry_coverage'),
            terminal_yield_remaining_s=sum(p=='Yield' for p in phases)*self.Tf)
        for index,(request,phase) in enumerate(zip(commands,phases)):
            if phase not in ('Delay','Brake','Yield'):raise ValueError('unknown suffix phase')
            if phase=='Yield':
                d,_,vh,_=self._evaluate(current)
                if index==first_yield and first_yield>0:
                    speed=float(abs(d.qvel).max())
                    metadata.update(brake_end_time_s=float(d.time),
                        handoff_joint_speed_max_rad_s=speed,
                        handoff_point_speed_m_s=float(np.linalg.norm(vh)))
                    if speed>self.config.joint_stop_speed_rad_s:
                        failure=dict(kind='brake_handoff_not_stopped',phase='Brake',
                            time_s=float(d.time),joint_speed_max_rad_s=speed,
                            source='replay_tail')
                        break
                    metadata['yield_entry_time_s']=float(d.time)
                expected=apply_torque_limits(requested_yield_torque(self.model,d,self.replay.arm,
                    self.yield_config),current.previous,self.replay.arm.torque_limit,
                    np.asarray(self.config.limits.slew_Nm_s),self.Tf)
                if np.max(abs(request-expected))>self.config.limits.torque_tolerance_Nm:
                    failure=dict(kind='stored_fixed_yield_policy_mismatch',phase=phase,
                                 time_s=float(d.time),maximum_torque_difference_Nm=float(abs(request-expected).max()))
                    break
            # A stored suffix is actual processed torque: no silent reclipping.
            result=self.replay.replay(current,request)
            actual.append(request.copy());requests.append(request.copy());labels.append(phase)
            if result.trace:
                parts.append(result.trace);b=result.trace['balances'][-1]
                current=FastSnapshot(result.final_state.copy(),float(b[0]+current.E_min),float(b[1]),
                    current.E_min,current.E_cap,current.H_cap,result.trace['tau_a'][-1].copy(),
                    current.controller_accounting,current.gravity_reference_z)
                snapshots.append(current)
            failure=self._first_failure(result,phase,snapshots[-2] if result.trace else current)
            if failure:break
        return self._finish(snapshot,snapshots,actual,requests,labels,parts,failure,started,metadata)
