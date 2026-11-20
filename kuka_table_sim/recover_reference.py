"""Opt-in measured-state C2 recovery references through the existing torque law.

This module supplies references, not an energy supervisor or an admission proof.
The caller must verify and slew-limit actual torque using the existing physical
execution path.  No model/data/ledger state is reset by ``from_controller``.
"""
from __future__ import annotations

from dataclasses import dataclass
import copy
import math

import mujoco
import numpy as np

from .circular_reference import CircleConfig, CircularForceController
from .force_control import APPROACH, CONTACT, SLIDE
from .trajectories import descent_trajectory, poly_eval, quintic_coef, Trajectory1D


def _vec(value):
    a = np.asarray(value, dtype=float)
    if a.shape != (3,) or not np.all(np.isfinite(a)):
        raise ValueError("finite Cartesian three-vector required")
    return a.copy()


@dataclass(frozen=True)
class ReferenceSample:
    position: np.ndarray
    velocity: np.ndarray
    acceleration: np.ndarray
    phase: float
    phase_rate: float
    phase_accel: float
    mode: str


def circle_state(origin, circle: CircleConfig, phase, rate, accel):
    """Exact x(phi), x_phi*nu, x_phiphi*nu²+x_phi*alpha."""
    origin = _vec(origin)
    angle = circle.orientation_rad
    e1 = np.array([np.cos(angle), np.sin(angle), 0.])
    e2 = np.array([-np.sin(angle), np.cos(angle), 0.])
    radial = np.cos(phase)*e1 + np.sin(phase)*e2
    tangent = -np.sin(phase)*e1 + np.cos(phase)*e2
    return (origin + circle.radius_m*(radial-e1), circle.radius_m*rate*tangent,
            circle.radius_m*(accel*tangent-rate*rate*radial))


class CartesianQuintic:
    def __init__(self, t0, duration, x0, v0, a0, x1, v1, a1):
        self.t0, self.duration = float(t0), float(duration)
        if not np.isfinite(self.t0) or not np.isfinite(self.duration) or self.duration <= 0:
            raise ValueError("finite positive duration required")
        values = [_vec(v) for v in (x0, v0, a0, x1, v1, a1)]
        self.start, self.end = tuple(values[:3]), tuple(values[3:])
        self.coefficients = np.asarray([quintic_coef(*p, self.duration) for p in zip(*values)])

    @property
    def t_end(self):
        return self.t0+self.duration

    def sample(self, t):
        u = np.clip(float(t)-self.t0, 0., self.duration)
        return tuple(np.asarray(v) for v in zip(*(poly_eval(c, u) for c in self.coefficients)))


class CircleRecoveryReference:
    """Quintic Cartesian connector, then an explicit continuous phase clock.

    During the connector, phase is a *schedule*, not an assertion that the
    Cartesian quintic lies on the circle.  After its endpoint, phase continues
    as phi1+nu1*dt+alpha1*dt²/2.  Default nu1=omega and alpha1=0 gives nominal
    constant-speed Track without restarting the legacy elapsed-time clock.
    """
    def __init__(self, origin, circle, t0, duration, x0, v0, a0, phase_end,
                 *, phase_start=0., rate_start=0., accel_start=0.,
                 rate_end=None, accel_end=0.):
        self.origin, self.circle = _vec(origin), circle
        self.t0, self.duration = float(t0), float(duration)
        self.phase_end = float(phase_end)
        self.rate_end = float(2*np.pi/circle.period_s if rate_end is None else rate_end)
        self.accel_end = float(accel_end)
        if not np.all(np.isfinite([phase_start, rate_start, accel_start, self.phase_end,
                                   self.rate_end, self.accel_end])):
            raise ValueError("finite phase boundary state required")
        endpoint = circle_state(self.origin, circle, self.phase_end, self.rate_end, self.accel_end)
        self.cartesian = CartesianQuintic(t0, duration, x0, v0, a0, *endpoint)
        self.phase_coefficients = quintic_coef(phase_start, rate_start, accel_start,
            self.phase_end, self.rate_end, self.accel_end, self.duration)

    @property
    def t_end(self):
        return self.cartesian.t_end

    def sample(self, t):
        elapsed = float(t)-self.t_end
        if elapsed >= 0.:
            phase = self.phase_end+self.rate_end*elapsed+.5*self.accel_end*elapsed**2
            rate = self.rate_end+self.accel_end*elapsed
            x, v, a = circle_state(self.origin, self.circle, phase, rate, self.accel_end)
            return ReferenceSample(x, v, a, phase, rate, self.accel_end, "Track")
        phase, rate, accel = poly_eval(self.phase_coefficients, max(0., float(t)-self.t0))
        x, v, a = self.cartesian.sample(t)
        return ReferenceSample(x, v, a, phase, rate, accel, "Connector")


class C2ForceRamp:
    """Force target and its derivatives; no force measurement is changed."""
    def __init__(self, reference, base_force, amplitude, duration, start_force,
                 *, start_rate=0., start_accel=0.):
        self.reference = reference
        self.base_force, self.amplitude = float(base_force), float(amplitude)
        self.t0, self.duration = reference.t0, float(duration)
        if self.duration <= 0 or not np.all(np.isfinite([self.duration, self.base_force,
                self.amplitude, start_force, start_rate, start_accel])):
            raise ValueError("finite force states and positive ramp duration required")
        endpoint = self.nominal(self.t0+self.duration)
        self.coefficients = quintic_coef(start_force, start_rate, start_accel,
                                         *endpoint, self.duration)

    def nominal(self, t):
        s = self.reference.sample(t)
        return (self.base_force+self.amplitude*np.sin(s.phase),
                self.amplitude*np.cos(s.phase)*s.phase_rate,
                self.amplitude*(np.cos(s.phase)*s.phase_accel-
                                np.sin(s.phase)*s.phase_rate**2))

    def sample(self, t):
        if float(t) >= self.t0+self.duration:
            return self.nominal(t)
        return poly_eval(self.coefficients, max(0., float(t)-self.t0))


@dataclass(frozen=True)
class RecoveryConfig:
    connector_duration_s: float = .8
    force_ramp_s: float = 1.
    approach_stop_s: float = .4
    approach_timeout_s: float = 6.
    normal_blend_s: float = .1
    # Zero retains the archived legacy reference. Positive values capture the
    # actual free-space posture/orientation with a C2 target before descent.
    pose_capture_s: float = 0.
    approach_speed_scale: float = 1.

    def __post_init__(self):
        times = (self.connector_duration_s, self.force_ramp_s, self.approach_stop_s,
                 self.approach_timeout_s, self.normal_blend_s, self.approach_speed_scale)
        if not all(math.isfinite(v) and v > 0 for v in times):
            raise ValueError("finite positive recovery times and speed scale required")
        if not math.isfinite(self.pose_capture_s) or self.pose_capture_s < 0:
            raise ValueError("finite nonnegative pose capture time required")


def tcp_kinematics(model, data, tcp):
    """Measured x, Jv, J*qacc+Jdot*v from a consistent sampled native state.

    The caller supplies data whose qacc describes the actually applied command;
    this function performs no forward dynamics, reset, or future-state query.
    """
    site = model.site(tcp).id if isinstance(tcp, str) else int(tcp)
    point = data.site_xpos[site].copy()
    body = int(model.site_bodyid[site])
    jac, jacdot = np.zeros((3, model.nv)), np.zeros((3, model.nv))
    mujoco.mj_jacSite(model, data, jac, None, site)
    mujoco.mj_jacDot(model, data, jacdot, None, point, body)
    return point, jac@data.qvel, jac@data.qacc+jacdot@data.qvel


class _NormalReference:
    def __init__(self, reference, normal):
        self.reference, self.normal = reference, normal.copy()

    def __call__(self, t):
        sample = self.reference.sample(t)
        return tuple(float(a@self.normal) for a in
                     (sample.position, sample.velocity, sample.acceleration))


class RecoverCircularForceController(CircularForceController):
    """Reference-only opt-in adapter; original mode and torque algebra stay intact.

    Stale force/tangential/rotation integrals are explicitly cleared on creation
    and normal contact acquisition.  Actual amplitude/slew handling remains in
    the caller.  Contact loss/approach timeout raises instead of silently
    restarting Track; an external supervisor must choose the response.
    """
    @classmethod
    def from_controller(cls, previous, data, *, config=RecoveryConfig(),
                        phase_end=None, contact_present=None, rate_end=None,
                        accel_end=0., entry_kinematics=None):
        if not isinstance(previous, CircularForceController):
            raise TypeError("existing CircularForceController required")
        obj = cls(previous.model, previous.arm, previous.dt, previous.cfg, circle=previous.circle)
        if hasattr(previous,'force_field_config'):
            obj.force_field_config=previous.force_field_config
        for name in ("q_home", "x_ref", "quat_d", "z_surface", "z_floor", "z_good",
                     "ft_latest", "torque_limit", "_sat_prev", "filter_intervened"):
            setattr(obj, name, copy.deepcopy(getattr(previous, name)))
        obj.recovery_config = config
        obj.recovery_created_at = float(data.time)
        obj.recovery_phase_start = float(previous.circle_phase)
        obj.recovery_phase_end = (obj.recovery_phase_start+2*np.pi/obj.circle.period_s*config.connector_duration_s
                                  if phase_end is None else float(phase_end))
        obj.recovery_rate_end, obj.recovery_accel_end = rate_end, accel_end
        obj.recovery_reference = obj.force_reference = None
        obj.recovery_contact_time = None
        measured = tcp_kinematics(obj.model, data, obj.tcp) if entry_kinematics is None else entry_kinematics
        if len(measured) != 3:
            raise ValueError("entry kinematics must contain position, velocity, acceleration")
        obj.recovery_entry = tuple(_vec(a) for a in measured)
        obj._recovery_data = None
        obj._clear_recovery_integrals()
        obj._capture_goal_quat = obj.quat_d.copy()
        obj._capture_goal_home = obj.q_home.copy()
        obj._capture_start_home = data.qpos[obj.arm.qpos_adr].copy()
        obj._capture_start_quat = np.empty(4)
        mujoco.mju_mat2Quat(obj._capture_start_quat, data.site_xmat[obj.tcp])
        if np.dot(obj._capture_start_quat, obj._capture_goal_quat) < 0:
            obj._capture_goal_quat *= -1
        measured_force = obj.normal_force(data)
        if contact_present is None:
            contact_present = measured_force > obj.cfg.contact_threshold
        if contact_present:
            obj._start_connector(data, measured_force, obj.recovery_entry)
        else:
            obj.recovery_status = "NormalApproach"
            obj.phase, obj.w_pos = APPROACH, 1.
            x, v, a = obj.recovery_entry
            n = obj.normal
            endpoint = x+.5*v*config.approach_stop_s
            obj._approach_planar = CartesianQuintic(float(data.time), config.approach_stop_s,
                x, v, a, endpoint, np.zeros(3), np.zeros(3))
            if config.pose_capture_s > 0:
                # Match the measured Cartesian jet while the posture/orientation
                # targets leave the fixed-Yield equilibrium continuously. This
                # is a reference change, never an imposed state or torque.
                duration = max(config.pose_capture_s, config.approach_stop_s)
                endpoint = x+.5*v*duration
                obj._approach_planar = CartesianQuintic(float(data.time), duration,
                    x, v, a, endpoint, np.zeros(3), np.zeros(3))
                descent = descent_trajectory(float(data.time)+duration, endpoint@n, 0., 0.,
                    obj.z_surface+obj.cfg.creep_distance, obj.z_floor,
                    v_peak=min(obj.cfg.approach_speed, obj.cfg.recovery_speed_max)*config.approach_speed_scale,
                    v_creep=obj.cfg.creep_speed*config.approach_speed_scale,
                    a_max=obj.cfg.recovery_accel_max)
                normal_coef = obj._approach_planar.coefficients.T@n
                obj.normal_traj = Trajectory1D(float(data.time),
                    [(duration, normal_coef)]+descent.segments)
            else:
                obj.normal_traj = descent_trajectory(float(data.time), x@n, v@n, a@n,
                    obj.z_surface+obj.cfg.creep_distance, obj.z_floor,
                    v_peak=min(obj.cfg.approach_speed, obj.cfg.recovery_speed_max),
                    v_creep=obj.cfg.creep_speed, a_max=obj.cfg.recovery_accel_max)
        return obj

    def _clear_recovery_integrals(self):
        self.f_int = 0.
        self.tan_int[:] = 0.
        self.rot_int[:] = 0.
        self.int_scale, self.taper_active = 1., False

    def _start_connector(self, data, measured_force, kinematics=None):
        t = float(data.time)
        x, v, a = tcp_kinematics(self.model, data, self.tcp) if kinematics is None else kinematics
        origin = self.x_ref.copy()
        origin[2] = float(x@self.normal)  # force-control plane at actual touchdown, not a pose reset
        self.recovery_reference = CircleRecoveryReference(origin, self.circle, t,
            self.recovery_config.connector_duration_s, x, v, a, self.recovery_phase_end,
            phase_start=self.recovery_phase_start, rate_end=self.recovery_rate_end,
            accel_end=self.recovery_accel_end)
        self.force_reference = C2ForceRamp(self.recovery_reference, self.cfg.force_desired,
            self.circle.force_amplitude_N, self.recovery_config.force_ramp_s, max(float(measured_force), 0.))
        self.recovery_contact_time, self.t_contact, self.t_last_good = t, t, t
        self.recovery_connector_entry = tuple(_vec(k) for k in (x, v, a))
        self.recovery_status, self.phase = "Connector", CONTACT
        self.normal_traj = _NormalReference(self.recovery_reference, self.normal)
        self._clear_recovery_integrals()

    def compute(self, data):
        if self.recovery_config.pose_capture_s > 0:
            u = np.clip((float(data.time)-self.recovery_created_at)/self.recovery_config.pose_capture_s, 0., 1.)
            weight = u**3*(10.-15.*u+6.*u*u)
            self.q_home = ((1.-weight)*self._capture_start_home+weight*self._capture_goal_home)
            # Geodesic quaternion interpolation with C2 scalar progress; no
            # Euler angle singularity and no physical orientation assignment.
            dot = np.clip(np.dot(self._capture_start_quat, self._capture_goal_quat), -1., 1.)
            if dot > 1.-1e-12:
                self.quat_d = ((1.-weight)*self._capture_start_quat+weight*self._capture_goal_quat)
                self.quat_d /= np.linalg.norm(self.quat_d)
            else:
                angle = np.arccos(dot)
                self.quat_d = (np.sin((1.-weight)*angle)*self._capture_start_quat+
                               np.sin(weight*angle)*self._capture_goal_quat)/np.sin(angle)
        self._recovery_data = data
        try:
            return super().compute(data)
        finally:
            self._recovery_data = None

    def _update_fsm(self, t, f_n, z, vz):
        if self.recovery_reference is None:
            if t-self.recovery_created_at > self.recovery_config.approach_timeout_s:
                raise RuntimeError("recovery normal approach timeout; supervisor response required")
            self.contact_count = self.contact_count+1 if f_n > self.cfg.contact_threshold else 0
            if self.contact_count < self.cfg.contact_samples:
                return
            self._start_connector(self._recovery_data, f_n)
        if f_n > self.cfg.release_threshold:
            self.t_last_good, self.z_good = t, z
        elif t-self.t_last_good > self.cfg.release_time:
            raise RuntimeError("recovery contact lost; supervisor response required")
        self.recovery_status = self.recovery_reference.sample(t).mode
        self.phase = SLIDE if self.recovery_status == "Track" else CONTACT
        # Base compute subtracts dt/cfg.mode_blend_time before smootherstep.
        # Offset that update so its final weight follows the declared C2 blend.
        linear = max(0., 1.-(t-self.recovery_contact_time)/self.recovery_config.normal_blend_s)
        base_step = self.dt/self.cfg.mode_blend_time if self.cfg.mode_blend_time > 0 else 1.
        self.w_pos = linear+base_step

    def _tangential_reference(self, t):
        if self.recovery_reference is None:
            x, v, a = self._approach_planar.sample(t)
            phase, rate, accel = self.recovery_phase_start, 0., 0.
        else:
            s = self.recovery_reference.sample(t)
            x, v, a, phase, rate, accel = (s.position, s.velocity, s.acceleration,
                                          s.phase, s.phase_rate, s.phase_accel)
        self.circle_phase, self.circle_phase_rate, self.circle_phase_accel = phase, rate, accel
        self.circle_velocity = v-(v@self.normal)*self.normal
        self.s_d, self.sd_dot, self.sd_ddot = self.circle.radius_m*np.asarray([phase, rate, accel])
        plane = self.x_ref-(self.x_ref@self.normal)*self.normal
        return tuple(y-(y@self.normal)*self.normal for y in (x-plane, v, a))

    def _force_desired(self, t):
        return 0. if self.force_reference is None else float(self.force_reference.sample(t)[0])

    def diagnostics(self):
        d = super().diagnostics()
        if self.force_reference is not None:
            f, fdot, fddot = self.force_reference.sample(self.sample_t)
            d.update(recovery_force_target=f, recovery_force_rate=fdot, recovery_force_accel=fddot)
        return d
