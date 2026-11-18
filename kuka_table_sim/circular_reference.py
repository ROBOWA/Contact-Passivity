"""True planar circular wiping through the existing force/torque controller.

This is a task-reference extension only, not an energy supervisor. The existing
approach, FT measurement, force feedback, posture control and actuator clipping
remain in ForceApproachController. Circle entry starts at the approach point.
"""
from dataclasses import dataclass
import math
import numpy as np

from .force_control import ForceApproachController, ForceControlConfig, SLIDE
from .holding import Simulation
from .recorder import Recorder
from .scene import ArmIndex, TimingConfig, load_model


@dataclass(frozen=True)
class CircleConfig:
    radius_m: float = .02
    period_s: float = 6.
    entry_ramp_s: float = 1.
    orientation_rad: float = 0.
    force_amplitude_N: float = .3

    def __post_init__(self):
        vals=(self.radius_m,self.period_s,self.entry_ramp_s,self.orientation_rad,self.force_amplitude_N)
        if not all(math.isfinite(v) for v in vals):raise ValueError('finite circle parameters required')
        if min(self.radius_m,self.period_s,self.entry_ramp_s)<=0 or self.force_amplitude_N<0:
            raise ValueError('positive radius/period/ramp and nonnegative force amplitude required')


def circle_phase(elapsed: float, config: CircleConfig):
    """C2 phase: quintic angular-speed entry, then exact constant angular speed."""
    w=2*np.pi/config.period_s
    if elapsed<=0:return 0.,0.,0.
    if elapsed>=config.entry_ramp_s:return w*(elapsed-.5*config.entry_ramp_s),w,0.
    u=elapsed/config.entry_ramp_s
    return (w*config.entry_ramp_s*(2.5*u**4-3*u**5+u**6),
            w*(10*u**3-15*u**4+6*u**5),
            w/config.entry_ramp_s*(30*u**2-60*u**3+30*u**4))


def circular_offset(elapsed: float, config: CircleConfig):
    phase,w,a=circle_phase(elapsed,config)
    angle=config.orientation_rad
    e1=np.array([np.cos(angle),np.sin(angle),0.])
    e2=np.array([-np.sin(angle),np.cos(angle),0.])
    radial=np.cos(phase)*e1+np.sin(phase)*e2
    tangent=-np.sin(phase)*e1+np.cos(phase)*e2
    return config.radius_m*(radial-e1),config.radius_m*w*tangent,config.radius_m*(a*tangent-w*w*radial)


class CircularForceController(ForceApproachController):
    def __init__(self,*args,circle=CircleConfig(),**kwargs):
        self.circle=circle
        super().__init__(*args,**kwargs)

    def _init_state(self):
        super()._init_state()
        self.circle_start=None
        self.circle_phase=0.
        self.circle_phase_rate=0.
        self.circle_phase_accel=0.
        self.circle_velocity=np.zeros(3)

    def _tangential_reference(self,t):
        if self.phase==SLIDE and self.circle_start is None:self.circle_start=t
        elapsed=0. if self.circle_start is None else max(0.,t-self.circle_start)
        if self.circle_start is not None and self.phase!=SLIDE:
            # The present reproduction envelope has uninterrupted contact. Later
            # supervisors must govern phase explicitly on contact loss/re-entry.
            raise RuntimeError('circular reference requires uninterrupted contact after entry')
        self.circle_phase,self.circle_phase_rate,self.circle_phase_accel=circle_phase(elapsed,self.circle)
        displacement,velocity,acceleration=circular_offset(elapsed,self.circle)
        self.circle_velocity=velocity
        self.s_d=self.circle.radius_m*self.circle_phase
        self.sd_dot=self.circle.radius_m*self.circle_phase_rate
        self.sd_ddot=self.circle.radius_m*self.circle_phase_accel
        return displacement,velocity,acceleration

    def _force_desired(self,t):
        base=super()._force_desired(t)
        if self.circle_start is None or self.phase!=SLIDE:return base
        phase,*_=circle_phase(max(0.,t-self.circle_start),self.circle)
        return self.cfg.force_desired+self.circle.force_amplitude_N*np.sin(phase)

    def _tangential_feedforward(self,f_n,in_contact_phase):
        velocity=self.circle_velocity
        speed=np.linalg.norm(velocity)
        self.f_friction_ff=0.
        if not in_contact_phase or speed==0:return np.zeros(3)
        self.f_friction_ff=(self.cfg.friction_ff*max(f_n,0.)*np.tanh(speed/self.cfg.friction_ff_speed)
                            +self.cfg.friction_viscous_ff*speed)
        return self.f_friction_ff*velocity/speed

    def diagnostics(self):
        d=super().diagnostics()
        d.update(circle_phase=self.circle_phase,circle_phase_rate=self.circle_phase_rate,
                 circle_phase_accel=self.circle_phase_accel,circle_turns=self.circle_phase/(2*np.pi))
        return d


def make_circular_sim(circle=CircleConfig(),config=None,timestep=TimingConfig.timestep,
                      control_period=TimingConfig.control_period,duration=30.,record=True):
    config=config or ForceControlConfig()
    if circle.force_amplitude_N>=config.force_desired:
        raise ValueError('circle force amplitude must retain a positive normal target')
    timing=TimingConfig(timestep=timestep,control_period=control_period)
    model=load_model(timing)
    controller=CircularForceController(model,ArmIndex.from_model(model),timing.control_period,
                                       config,circle=circle)
    sim=Simulation(model,timing,controller)
    if record:
        sim.recorder=Recorder(sim,duration)
        sim.reset()
    return sim


make_circle_sim = make_circular_sim
