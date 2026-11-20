"""Stage13 A reference-only SEARCH governor, opt-in on an existing circle.

Entry retains the original deficit detector (5 N / ten 1 ms samples at 10 N).
Reentry needs >6 N for twenty updates. The physical-time normal search/lag,
distance/floor/timeout limits remain in ForceApproachController. HOLD is finite
search exhaustion, not a new permission to descend. Independent safety stays
with the original QP, two banks, native verifier and certified backup.
"""
import copy
from dataclasses import replace
import numpy as np
from .circular_reference import CircularForceController, circle_phase, circular_offset
from .force_control import ForceApproachController, SEARCH, HOLD, SLIDE, smootherstep
from .energy_state import ProgressClock
from .trajectories import move_to_trajectory


class ContactGovernedCircle(CircularForceController):
    @classmethod
    def from_controller(cls, previous, now):
        if not isinstance(previous,CircularForceController): raise TypeError('existing circle required')
        obj=copy.deepcopy(previous,{id(previous.model):previous.model})
        obj.__class__=cls
        obj.contact_clock=ProgressClock(.1);obj.contact_clock.reset(float(now))
        obj.contact_resume_force_N=6.;obj.contact_resume_samples=20
        obj.contact_policy_events=[];obj.contact_model_stable=True
        obj.contact_resuming=False
        obj.contact_reacquired_at=None
        return obj

    def _update_fsm(self,t,f_n,z,vz):
        old=self.phase
        if old==SEARCH:
            # Use the SAME bounded search logic, with an explicit reentry window.
            cfg=self.cfg
            self.cfg=replace(cfg,contact_threshold=self.contact_resume_force_N,
                             contact_samples=self.contact_resume_samples)
            try: ForceApproachController._update_fsm(self,t,f_n,z,vz)
            finally: self.cfg=cfg
        else: ForceApproachController._update_fsm(self,t,f_n,z,vz)
        if self.phase!=old:
            self.contact_policy_events.append(dict(time_s=float(t),old=old,new=self.phase,
                measured_Fn_N=float(f_n),phase_rad=float(self.circle_phase)))
        self.contact_model_stable=self.phase==SLIDE and not self.contact_resuming
        self.contact_clock.set_target(0. if self.phase in (SEARCH,HOLD) else 1.)

    def _enter_contact(self,t,z,f_n):
        if self.phase!=SEARCH: return super()._enter_contact(t,z,f_n)
        # Preserve the circle origin, phase/clock, and normal jet. No wall-clock
        # phase restart or discontinuous w_pos reset at reacquisition.
        self.n_reacquired+=1;self.phase=SLIDE
        self.f_start=max(f_n,0.);self.t_contact=t;self.t_last_good=t;self.z_good=z
        self.f_int=0.;self._deficit_count=0;self.lost=False;self.contact_count=0
        self.normal_traj=move_to_trajectory(t,self.z_d,self.zd_dot,self.zd_ddot,self.z_d,
            v_max=self.cfg.recovery_speed_max,a_max=self.cfg.recovery_accel_max,T_min=.1)
        self.contact_resuming=True
        self.contact_reacquired_at=float(t)

    def compute(self,data):
        self.contact_clock.advance(float(data.time))
        tau=super().compute(data)
        if self.contact_resuming and self.w_pos<=0.:
            self.normal_traj=None;self.contact_resuming=False;self.contact_model_stable=True
        return tau

    def _tangential_reference(self,t):
        if self.phase==SEARCH and self.z_d<self.search_floor-1e-6:
            raise RuntimeError('bounded SEARCH reference below declared floor')
        if self.circle_start is None and self.phase==SLIDE:self.circle_start=self.contact_clock.sigma
        elapsed=0. if self.circle_start is None else max(0.,self.contact_clock.sigma-self.circle_start)
        p,v,a=circular_offset(elapsed,self.circle)
        phase,rate,accel=circle_phase(elapsed,self.circle)
        alpha,adot=self.contact_clock.alpha,self.contact_clock.alpha_dot
        v,a=v*alpha,a*alpha**2+v*adot
        self.circle_phase,self.circle_phase_rate,self.circle_phase_accel=phase,rate*alpha,accel*alpha**2+rate*adot
        self.circle_velocity=v.copy()
        self.s_d,self.sd_dot,self.sd_ddot=self.circle.radius_m*np.array([phase,self.circle_phase_rate,self.circle_phase_accel])
        if hasattr(self,'origin_shift'):
            u=np.clip(float(t)/self.entry_shift_s,0.,1.)
            sd=(30*u*u-60*u**3+30*u**4)/self.entry_shift_s if 0<u<1 else 0.
            sdd=(60*u-180*u*u+120*u**3)/self.entry_shift_s**2 if 0<u<1 else 0.
            p=p+(smootherstep(u)-1)*self.origin_shift
            v=v+sd*self.origin_shift;a=a+sdd*self.origin_shift
        return p,v,a

    def _force_desired(self,t):
        if (self.contact_resuming or self.phase in (SEARCH,HOLD) or
            (self.contact_reacquired_at is not None and t<self.contact_reacquired_at+self.cfg.force_ramp_time)):
            return ForceApproachController._force_desired(self,t)
        if self.circle_start is None:return ForceApproachController._force_desired(self,t)
        phase,*_=circle_phase(max(0.,self.contact_clock.sigma-self.circle_start),self.circle)
        return self.cfg.force_desired+self.circle.force_amplitude_N*np.sin(phase)
