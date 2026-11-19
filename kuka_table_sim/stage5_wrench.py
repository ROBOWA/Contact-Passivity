"""Known direct point-force inputs; no spring/damper hand derivative is reused.

World: f=F g(t) d, fdot=F gdot d. Body: f=R Fg d and
fdot=R Fgdot d + omega_world x f. In both cases outgoing pH=-f.vH
and dpH=-fdot.vH-f.aH. Native adapters keep the accepted actuator,
integrator, cap/spill and zero-credit accounting paths unchanged.
"""
from dataclasses import dataclass
import hashlib,json
from time import perf_counter

import mujoco
import numpy as np

from .common_brake import CommonBrakeRollout,BrakeConfig
from .compliant_yield import FixedYieldConfig
from .dual_fast_step import FastReplay,FastResult,FastLimits,snapshot_signature
from .dual_ledger import DualLedger,LedgerConfig,KnownHumanForce
from .oracle_physics import integration_state,restore_state
from .spring_hand import point_acceleration_affine
from .human_activity import human_branch_status


def _vec(value,name):
    value=np.asarray(value,dtype=float)
    if value.shape!=(3,) or not np.all(np.isfinite(value)):
        raise ValueError(name+' must be a finite world/body three-vector')
    return np.frombuffer(value.tobytes(),dtype=float)


@dataclass(frozen=True)
class DirectWrenchSample:
    t: float
    point: np.ndarray
    point_velocity: np.ndarray
    force: np.ndarray
    force_rate: np.ndarray
    activity: float
    activity_rate: float
    branch: str
    frame: str

    @property
    def p_H(self):return -float(self.force@self.point_velocity)


@dataclass(frozen=True)
class DirectSmoothWrench:
    body: str='link5'
    local: tuple=(0.,.04,.12)
    direction: tuple=(0.,1.,0.)
    magnitude_N: float=.2
    start: float=0.
    ramp: float=.05
    hold: float=.10
    frame: str='world'

    def __post_init__(self):
        object.__setattr__(self,'local',_vec(self.local,'local material point'))
        direction=_vec(self.direction,'direction');length=float(np.linalg.norm(direction))
        if length<=0:raise ValueError('nonzero direction required')
        unit=direction if abs(length-1.)<1e-12 else direction/length
        object.__setattr__(self,'direction',_vec(unit,'unit direction'))
        if (not isinstance(self.body,str) or not self.body or self.frame not in ('world','body') or
            not all(np.isfinite(v) for v in (self.magnitude_N,self.start,self.ramp,self.hold)) or
            self.magnitude_N<0 or self.ramp<=0 or self.hold<0):
            raise ValueError('known body/frame and finite nonnegative amplitude/hold, positive ramp required')

    @property
    def end(self):return self.start+2*self.ramp+self.hold

    def contact_active(self,t):return bool(self.start<=float(t)<=self.end)

    def window(self,t):
        if not np.isfinite(t):raise ValueError('finite force time required')
        u=float(t)-self.start
        if u<0 or u>2*self.ramp+self.hold:return 0.,0.,'inactive'
        if u<self.ramp:x,sign,branch=u/self.ramp,1.,'ramp_in'
        elif u<=self.ramp+self.hold:return 1.,0.,'plateau'
        else:x,sign,branch=(2*self.ramp+self.hold-u)/self.ramp,-1.,'ramp_out'
        x=float(np.clip(x,0.,1.))
        return x**3*(10-15*x+6*x*x),sign*30*x*x*(1-x)**2/self.ramp,branch

    def magnitude_impulse(self,t0,t1):
        """Analytic integral of |f| over the declared (possibly partial) pulse."""
        def antiderivative(t):
            u=float(np.clip(t-self.start,0.,2*self.ramp+self.hold))
            primitive=lambda x:2.5*x**4-3*x**5+x**6
            if u<=self.ramp:return self.ramp*primitive(u/self.ramp)
            if u<=self.ramp+self.hold:return .5*self.ramp+u-self.ramp
            x=(u-self.ramp-self.hold)/self.ramp
            return .5*self.ramp+self.hold+self.ramp*(x-primitive(x))
        if not np.isfinite(t0+t1) or t1<t0:raise ValueError('ordered finite impulse interval required')
        return self.magnitude_N*(antiderivative(t1)-antiderivative(t0))

    def sample(self,t,point,velocity,rotation=None,angular_velocity=None):
        g,gd,branch=self.window(t);direction=self.direction
        if self.frame=='body':
            if rotation is None or angular_velocity is None:
                raise ValueError('body-frame force requires actual native R and world angular velocity')
            R=np.asarray(rotation,float);omega=_vec(angular_velocity,'world angular velocity')
            if (R.shape!=(3,3) or not np.all(np.isfinite(R)) or
                not np.allclose(R.T@R,np.eye(3),atol=1e-8) or np.linalg.det(R)<0):
                raise ValueError('proper native body rotation required')
            direction=R@direction
        force=self.magnitude_N*g*direction
        rate=self.magnitude_N*gd*direction
        if self.frame=='body':rate=rate+np.cross(omega,force)
        return DirectWrenchSample(float(t),_vec(point,'point'),_vec(velocity,'point velocity'),
            _vec(force,'force'),_vec(rate,'world force rate'),float(g),float(gd),branch,self.frame)

    def sample_native(self,model,data,t=None,point=None,velocity=None):
        """Call after native position/velocity evaluation; never forward actual data."""
        bid=model.body(self.body).id
        R=data.xmat[bid].reshape(3,3)
        if point is None:point=data.xpos[bid]+R@self.local
        jp,jr=np.zeros((3,model.nv)),np.zeros((3,model.nv))
        if velocity is None:
            mujoco.mj_jac(model,data,jp,jr,point,bid);velocity=jp@data.qvel
        elif self.frame=='body':mujoco.mj_jacBody(model,data,jp,jr,bid)
        omega=jr@data.qvel if self.frame=='body' else np.zeros(3)
        return self.sample(float(data.time) if t is None else t,point,velocity,R,omega)

    def __call__(self,t,point,velocity):
        if self.frame!='world':
            raise ValueError('use DirectFastReplay/DirectKnownHumanForce for body-frame native context')
        return self.sample(t,point,velocity).force

    def to_dict(self):
        return dict(schema='direct-known-wrench-v1',body=self.body,local=self.local.tolist(),
            direction=self.direction.tolist(),magnitude_N=self.magnitude_N,start=self.start,
            ramp=self.ramp,hold=self.hold,frame=self.frame)

    @classmethod
    def from_dict(cls,value):
        value=dict(value)
        if value.pop('schema',None)!='direct-known-wrench-v1':raise ValueError('unknown direct-wrench schema')
        return cls(**value)

    def fingerprint(self):
        return hashlib.sha256(json.dumps(self.to_dict(),sort_keys=True,separators=(',',':'),allow_nan=False).encode()).hexdigest()


def direct_power_rate(sample,velocity,ac0,torque_map,actual_torque):
    """Direct-force row: NO K/D hand term; supplied contact acceleration is local."""
    v=_vec(velocity,'point velocity');a0=_vec(ac0,'point acceleration intercept')
    A=np.asarray(torque_map,float);tau=np.asarray(actual_torque,float)
    if A.ndim!=2 or A.shape[0]!=3 or tau.shape!=(A.shape[1],) or not np.all(np.isfinite(A)) or not np.all(np.isfinite(tau)):
        raise ValueError('finite compatible actual torque/acceleration map required')
    acceleration=a0+A@tau
    constant=-float(sample.force_rate@v)-float(sample.force@a0)
    return dict(p_H=-float(sample.force@v),dp_H_dt=-float(sample.force_rate@v)-float(sample.force@acceleration),
        gradient_tau=-sample.force@A,constant=constant,point_acceleration=acceleration,
        force_rate=sample.force_rate.copy(),scope='direct wrench derivative; frozen-current-contact acceleration map')


class DirectKnownHumanForce(KnownHumanForce):
    def __init__(self,sim,force_fn=None,body=None,local=None):
        self.model=sim.model
        body=body or (force_fn.body if force_fn is not None else 'link5')
        local=(force_fn.local if force_fn is not None else (0.,.04,.12)) if local is None else local
        super().__init__(sim,force_fn,body,local)

    def apply(self,t_k,data):
        point,velocity,*_=self.port.sample(data,np.zeros(3))
        wrench=self.force_fn
        if wrench is not None and (wrench.body!=self.port.body_name or not np.array_equal(wrench.local,self.port.local)):
            raise ValueError('direct wrench and actual human material point differ')
        force=(np.zeros(3) if wrench is None else
               wrench.sample_native(self.model,data,t_k,point,velocity).force)
        self.force=np.asarray(force).copy();self.sample=self.port.apply(data,force,self.base);self.time=t_k


class DirectFastReplay(FastReplay):
    def __init__(self,sim,*,hand=None,normal_time_scale=1.,sim_truth=False,limits=FastLimits()):
        if hand is not None and type(hand) is not DirectSmoothWrench:
            raise ValueError('DirectSmoothWrench or None required')
        super().__init__(sim,hand=hand,normal_time_scale=normal_time_scale,sim_truth=sim_truth,limits=limits)
        self.evaluation_data=mujoco.MjData(self.model)

    def evaluate(self,snapshot):
        """Isolated consistent current q/qv/qdd under PREVIOUS actual torque."""
        m,d=self.model,self.evaluation_data;restore_state(m,d,snapshot.state)
        d.ctrl[self.arm.actuator_ids]=snapshot.previous;mujoco.mj_step1(m,d)
        point,velocity,*_=self.port.sample(d,np.zeros(3))
        sample=self._sample(d,float(d.time),point,velocity)
        self.port.apply(d,sample.force,np.zeros(m.nv));mujoco.mj_forward(m,d)
        return d,point,velocity,sample.force

    def _sample(self,data,t,point,velocity):
        if self.hand is not None:return self.hand.sample_native(self.model,data,t,point,velocity)
        return DirectWrenchSample(t,point,velocity,np.zeros(3),np.zeros(3),0.,0.,'inactive','world')

    def replay(self,snapshot,torque,*,stop_on_first_violation=False):
        if self.controller_accounting!='actuator_work' or snapshot.controller_accounting!='actuator_work':
            raise ValueError('direct-wrench replay is legacy actuator-work only; gravity mode requires the supported smooth-hand replay')
        # Native stepping/quadrature mirrors accepted FastReplay. The sole
        # force-input change is explicit native pose context for a direct law.
        started=perf_counter();tau=np.asarray(torque,float)
        if tau.shape!=(7,) or not np.all(np.isfinite(tau)):
            return FastResult(False,['invalid_torque'],{},None,perf_counter()-started,self.sim_truth,self.model_sha256)
        cfg,m,d=self.limits,self.model,self.data
        amp=float(np.max(abs(tau)-self.arm.torque_limit))
        slew=float(np.max(abs(tau-snapshot.previous)-np.asarray(cfg.slew_Nm_s)*self.timing.control_period))
        if amp>cfg.torque_tolerance_Nm:
            return FastResult(False,['torque_magnitude'],{},None,perf_counter()-started,self.sim_truth,self.model_sha256)
        restore_state(m,d,snapshot.state)
        if np.any(d.xfrc_applied):
            return FastResult(False,['unmetered_external_wrench'],{},None,perf_counter()-started,self.sim_truth,self.model_sha256)
        ledger=DualLedger(LedgerConfig(snapshot.E_c,snapshot.E_min,snapshot.B_H,snapshot.E_cap,snapshot.H_cap))
        d.ctrl[self.arm.actuator_ids]=tau;rows=[];first=None
        for j in range(self.timing.control_interval):
            t=float(d.time);mujoco.mj_step1(m,d);v=d.qvel.copy()
            point,vh,*_=self.port.sample(d,np.zeros(3));sample=self._sample(d,t,point,vh)
            J=self.port.jac.copy();jd=np.zeros_like(J)
            mujoco.mj_jacDot(m,d,jd,None,point,self.port.body)
            jdotv=jd@v;self.port.apply(d,sample.force,np.zeros(m.nv))
            mujoco.mj_step2(m,d);measured=self.task.sample(d)
            pa=float(d.qfrc_actuator@v);ph=-float(sample.force@vh)
            update=ledger.settle(m.opt.timestep,P_a=pa,p_H=ph)
            x,vt,_,_=self._kinematics(d.qpos,d.qvel)
            restore_state(m,self.endpoint,integration_state(m,d));mujoco.mj_step1(m,self.endpoint)
            pe,ve,*_=self.port.sample(self.endpoint,np.zeros(3))
            end_sample=self._sample(self.endpoint,float(self.endpoint.time),pe,ve)
            self.port.apply(self.endpoint,end_sample.force,np.zeros(m.nv));mujoco.mj_forward(m,self.endpoint)
            fn_end=float(self.task.sample(self.endpoint)['F'][2])
            row=dict(t=t,t_end=float(d.time),q=d.qpos.copy(),v=d.qvel.copy(),tool=x,tool_v=vt,
                Fn=float(measured['F'][2]),Fn_end=fn_end,unexpected=measured['nu'],tau_a=d.qfrc_actuator.copy(),
                Pa=pa,pH=ph,human_force=sample.force.copy(),human_force_rate=sample.force_rate.copy(),
                human_point=point.copy(),human_v=vh.copy(),human_acceleration=J@d.qacc+jdotv,
                dp_H_dt_native=-float(sample.force_rate@vh)-float(sample.force@(J@d.qacc+jdotv)),
                human_generalized_power=float(d.qfrc_applied@v),power_identity_error=float(-ph-d.qfrc_applied@v),
                activity=sample.activity,activity_rate=sample.activity_rate,
                debit=snapshot.balances-np.array([ledger.state.b_E,ledger.state.B_H]),
                balances=np.array([ledger.state.b_E,ledger.state.B_H]),E_c=ledger.state.E_c,
                spill=np.array([update['spill_E_J'],update['spill_H_J']]),ledger_error=np.asarray(ledger.closure()))
            rows.append(row)
            if stop_on_first_violation:
                if np.min(row['balances'])<0:
                    col=0 if row['balances'][0]<0 else 1
                    first=dict(kind=('controller_floor','human_floor')[col],native_substep=j,
                        time_s=float(d.time),balance_J=float(row['balances'][col]))
                else:
                    trace={k:np.asarray([value]) for k,value in row.items()}
                    residual,names,tolerances,raw=self.hard_values(snapshot,trace)
                    bad=np.flatnonzero(residual>0)
                    if len(bad):
                        k=int(bad[0]);first=dict(kind='physical_prefix',row=names[k],native_substep=j,
                            time_s=float(d.time),value=float(raw[k]),tolerance=float(tolerances[k]))
                    elif row['unexpected']:first=dict(kind='unexpected_contact',native_substep=j,time_s=float(d.time))
                if first:break
        trace={k:np.asarray([r[k] for r in rows]) for k in rows[0]};reasons=[]
        if slew>cfg.torque_tolerance_Nm:reasons.append('torque_slew')
        if np.max(abs(trace['tau_a']-tau))>cfg.torque_tolerance_Nm:reasons.append('applied_torque')
        if np.min(trace['balances']) < -cfg.energy_tolerance_J:reasons.append('energy_prefix')
        residual,_,_,_=self.hard_values(snapshot,trace)
        if np.max(residual)>0:reasons.append('physical_prefix')
        if np.any(trace['unexpected']):reasons.append('unexpected_contact')
        if first and not reasons:reasons.append(first['kind'])
        result=FastResult(not reasons,reasons,trace,integration_state(m,d).copy(),perf_counter()-started,
            self.sim_truth,self.model_sha256,snapshot_signature(snapshot),id(self.hand))
        result.first_violation=first
        return result

    def local_power_rows(self,snapshot,nominal,theta_qp,lambda_H=(10.,10.),lambda_E=5.):
        if self.controller_accounting!='actuator_work' or snapshot.controller_accounting!='actuator_work':
            raise ValueError('direct-wrench shaping is legacy actuator-work only')
        m=self.model;d=mujoco.MjData(m);restore_state(m,d,snapshot.state)
        d.ctrl[self.arm.actuator_ids]=nominal;mujoco.mj_step1(m,d)
        point,vh,*_=self.port.sample(d,np.zeros(3));sample=self._sample(d,float(d.time),point,vh)
        self.port.apply(d,sample.force,np.zeros(m.nv));mujoco.mj_forward(m,d)
        A=np.zeros((2,7));value=np.zeros(2)
        branch=human_branch_status(self.hand,float(d.time),sample)
        if not branch['definitely_inactive']:
            affine=point_acceleration_affine(m,d,body=self.port.body_name,local=self.port.local,
                frozen_contact_torque=d.qfrc_constraint.copy(),human_force=sample.force)
            rate=direct_power_rate(sample,vh,affine.ac0,affine.A,nominal)
            value[0]=rate['dp_H_dt']+sum(lambda_H)*rate['p_H'];A[0]=rate['gradient_tau']
        value[1]=float(nominal@d.qvel);A[1]=d.qvel
        if snapshot.E_cap is not None and snapshot.E_c>=snapshot.E_cap-1e-12 and value[1]<0:
            value[1]=0.;A[1]=0.
        upper=np.array([np.prod(lambda_H)*(snapshot.B_H-theta_qp[1]),
                        lambda_E*(snapshot.E_c-snapshot.E_min-theta_qp[0])])-value
        if branch['definitely_inactive']:upper[0]=0.
        return A,upper,dict(value=value.tolist(),
            soft_enabled=[not branch['definitely_inactive'],True],human_branch=branch,
            scope='direct dpH=-fdot.v-f.a; NO spring/damper hand term; frozen calibrated contact acceleration, native sensitivity gap')


class DirectCommonBrakeRollout(CommonBrakeRollout):
    def __init__(self,sim,*,hand=None,config=BrakeConfig(),yield_config=FixedYieldConfig(),
                 normal_time_scale=1.,sim_truth=True):
        super().__init__(sim,hand=hand,config=config,yield_config=yield_config,
                         normal_time_scale=normal_time_scale,sim_truth=sim_truth)
        self.replay=DirectFastReplay(sim,hand=hand,normal_time_scale=normal_time_scale,
                                    sim_truth=sim_truth,limits=config.limits)
        self.model=self.replay.model;self.eval_data=mujoco.MjData(self.model)

    def _evaluate(self,snapshot):
        return self.replay.evaluate(snapshot)
