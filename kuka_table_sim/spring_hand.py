"""Known moving-point spring/damper hand and local power-rate sensitivities.

The anchor is scripted and independently known. Forces are on the robot and
``p_H=-f_H @ v_c`` is outgoing positive. This module contains no state policy,
QP, tank reset, wrench estimator or probabilistic bound.

The acceleration affine model freezes explicitly supplied current contact
forces. It is not the exact candidate-torque derivative of MuJoCo's native
constraint solve, whose contact reactions can depend on actuator torque.
"""
from dataclasses import dataclass
from typing import Callable

import mujoco
import numpy as np

from .holding import full_mass_matrix


def _vector(value, name):
    value = np.asarray(value, dtype=float)
    if value.shape != (3,) or not np.all(np.isfinite(value)):
        raise ValueError(f'{name} must be a finite world 3-vector')
    return value.copy()


def _matrix(value, name):
    value = np.asarray(value, dtype=float)
    if value.ndim == 0:
        value = float(value)*np.eye(3)
    elif value.shape == (3,):
        value = np.diag(value)
    if value.shape != (3, 3) or not np.all(np.isfinite(value)):
        raise ValueError(f'{name} must be a finite scalar, diagonal or 3x3 matrix')
    if not np.allclose(value, value.T, atol=1e-12, rtol=0) or np.linalg.eigvalsh(value).min() < -1e-12:
        raise ValueError(f'{name} must be symmetric positive semidefinite')
    return value.copy()


@dataclass(frozen=True)
class AnchorState:
    position: np.ndarray
    velocity: np.ndarray
    acceleration: np.ndarray

    def __post_init__(self):
        for name in ('position', 'velocity', 'acceleration'):
            object.__setattr__(self, name, _vector(getattr(self, name), name))


@dataclass(frozen=True)
class QuinticAnchor:
    """A C2 world-position move between two fixed points, held outside its move."""
    initial: np.ndarray
    final: np.ndarray
    start: float = 0.
    duration: float = 1.

    def __post_init__(self):
        object.__setattr__(self, 'initial', _vector(self.initial, 'initial'))
        object.__setattr__(self, 'final', _vector(self.final, 'final'))
        if not np.isfinite(self.start) or not np.isfinite(self.duration) or self.duration <= 0:
            raise ValueError('finite start and positive finite duration required')

    def __call__(self, t):
        x = float(np.clip((t-self.start)/self.duration, 0., 1.))
        s = x**3*(10-15*x+6*x*x)
        ds = 30*x*x*(1-x)**2/self.duration
        dds = (60*x-180*x*x+120*x**3)/self.duration**2
        delta = self.final-self.initial
        return AnchorState(self.initial+s*delta, ds*delta, dds*delta)


@dataclass(frozen=True)
class HandSample:
    t: float
    point: np.ndarray
    point_velocity: np.ndarray
    anchor: AnchorState
    K: np.ndarray
    D: np.ndarray
    K_dot: np.ndarray
    D_dot: np.ndarray
    force: np.ndarray
    activity: float
    activity_rate: float
    branch: str

    @property
    def active(self):
        return self.activity > 0.

    @property
    def p_H(self):
        return -float(self.force @ self.point_velocity)


class SmoothHandAnchor:
    """Known linear hand on one smooth activity window.

    Effective K,D are quintic-windowed. On the full-contact plateau the PDF
    constant-K,D formula applies directly. During entry/release the exact
    derivative also includes K_dot and D_dot terms; those terms are explicit.
    Outside [start, start+2*ramp+hold], force and derivatives are exactly zero.
    A list of instances can represent several independent scripted pushes.
    """
    def __init__(self, anchor_fn: Callable, stiffness=100., damping=5., *,
                 start=0., ramp=.2, hold=1., body='link5', local=(0., .04, .12)):
        self.anchor_fn = anchor_fn
        self.K0, self.D0 = _matrix(stiffness, 'stiffness'), _matrix(damping, 'damping')
        self.start, self.ramp, self.hold = float(start), float(ramp), float(hold)
        if not all(np.isfinite(v) for v in (start, ramp, hold)) or ramp <= 0 or hold < 0:
            raise ValueError('finite window, positive ramp and nonnegative hold required')
        self.body, self.local = str(body), _vector(local, 'body-local point')

    @property
    def end(self):
        return self.start+2*self.ramp+self.hold

    def window(self, t):
        u = float(t)-self.start
        if u <= 0 or u >= 2*self.ramp+self.hold:
            return 0., 0., 'inactive'
        if u < self.ramp:
            x, sign, branch = u/self.ramp, 1., 'ramp_in'
        elif u <= self.ramp+self.hold:
            return 1., 0., 'active_plateau'
        else:
            x, sign, branch = (2*self.ramp+self.hold-u)/self.ramp, -1., 'ramp_out'
        return x**3*(10-15*x+6*x*x), sign*30*x*x*(1-x)**2/self.ramp, branch

    def sample(self, t, point, velocity):
        point, velocity = _vector(point, 'point'), _vector(velocity, 'velocity')
        anchor = self.anchor_fn(float(t))
        if not isinstance(anchor, AnchorState):
            anchor = AnchorState(*anchor)
        activity, rate, branch = self.window(t)
        K, D = activity*self.K0, activity*self.D0
        K_dot, D_dot = rate*self.K0, rate*self.D0
        force = (np.zeros(3) if activity == 0 else
                 K @ (anchor.position-point)+D @ (anchor.velocity-velocity))
        return HandSample(float(t), point, velocity, anchor, K, D, K_dot, D_dot,
                          force, activity, rate, branch)

    def __call__(self, t, point, velocity):
        return self.sample(t, point, velocity).force


@dataclass(frozen=True)
class PointAccelerationAffine:
    point: np.ndarray
    velocity: np.ndarray
    J: np.ndarray
    Jdot_v: np.ndarray
    mass: np.ndarray
    ac0: np.ndarray
    A: np.ndarray
    frozen_contact_torque: np.ndarray
    scope: str = 'sampled frozen-contact local model; not exact native contact sensitivity'

    def acceleration(self, actual_torque):
        torque = np.asarray(actual_torque, dtype=float)
        if torque.shape != (self.A.shape[1],) or not np.all(np.isfinite(torque)):
            raise ValueError('finite actually-applied joint torque vector required')
        return self.ac0+self.A @ torque


def point_acceleration_affine(model, data, *, body='link5', local=(0., .04, .12),
                              frozen_contact_torque=None, human_force=None,
                              other_external_torque=None):
    """Construct ac=ac0+J M^-1 tau from one consistent sampled q,v state.

    Call after a consistent position/velocity evaluation (e.g. mj_step1 on an
    isolated predictor or mj_forward on isolated data). No future realized
    contact force is read. ``frozen_contact_torque`` must be explicitly supplied
    from the calibrated predictor's CURRENT contact model. Omitting it means a
    declared zero-contact-force local model. Known current hand force, passive
    joint force and other explicit external force are kept separate from tau.
    """
    bid = model.body(body).id
    local = _vector(local, 'body-local point')
    point = data.xpos[bid]+data.xmat[bid].reshape(3, 3) @ local
    J, Jdot = np.zeros((3, model.nv)), np.zeros((3, model.nv))
    mujoco.mj_jac(model, data, J, None, point, bid)
    mujoco.mj_jacDot(model, data, Jdot, None, point, bid)
    mass = full_mass_matrix(model, data)
    contact = np.zeros(model.nv) if frozen_contact_torque is None else np.asarray(frozen_contact_torque, float).copy()
    external = np.zeros(model.nv) if other_external_torque is None else np.asarray(other_external_torque, float).copy()
    if contact.shape != (model.nv,) or external.shape != (model.nv,) or not np.all(np.isfinite(np.r_[contact, external])):
        raise ValueError('finite generalized contact/external forces required')
    hand = np.zeros(3) if human_force is None else _vector(human_force, 'human force')
    non_actuator = contact+external+J.T @ hand+data.qfrc_passive-data.qfrc_bias
    inverse_action = np.linalg.solve(mass, J.T).T
    return PointAccelerationAffine(point.copy(), J @ data.qvel, J.copy(),
        Jdot @ data.qvel, mass, J @ np.linalg.solve(mass, non_actuator)+Jdot @ data.qvel,
        inverse_action, contact)


def power_rate_and_torque_gradient(sample, velocity, ac0, torque_map, actual_torque):
    """Outgoing pH, exact smooth-branch dpH/dt and its local torque gradient.

    Plateau: -[K(vh-vc)+D ah]^T vc +(D^T vc-f)^T ac.
    Entry/release additionally use -(Kdot(xh-xc)+Ddot(vh-vc))^T vc.
    The torque map must use actual applied torque, not unprocessed ctrl.
    """
    velocity = _vector(velocity, 'point velocity')
    ac0 = _vector(ac0, 'zero-actuator point acceleration')
    torque_map, actual_torque = np.asarray(torque_map, float), np.asarray(actual_torque, float)
    if torque_map.ndim != 2 or torque_map.shape[0] != 3 or actual_torque.shape != (torque_map.shape[1],):
        raise ValueError('incompatible acceleration torque map')
    if not np.all(np.isfinite(torque_map)) or not np.all(np.isfinite(actual_torque)):
        raise ValueError('finite actual torque and acceleration map required')
    acceleration = ac0+torque_map @ actual_torque
    relative_v = sample.anchor.velocity-velocity
    window_derivative = sample.K_dot @ (sample.anchor.position-sample.point)+sample.D_dot @ relative_v
    first = sample.K @ relative_v+sample.D @ sample.anchor.acceleration+window_derivative
    coefficient = sample.D.T @ velocity-sample.force
    rate = -float(first @ velocity)+float(coefficient @ acceleration)
    return dict(p_H=-float(sample.force @ velocity), dp_H_dt=rate,
                gradient_tau=coefficient @ torque_map,
                constant=-float(first @ velocity)+float(coefficient @ ac0),
                point_acceleration=acceleration,
                force_rate=first-sample.D @ acceleration,
                transition_rate_term=-float(window_derivative @ velocity),
                branch=sample.branch,
                scope='analytic smooth hand derivative with supplied local acceleration model')
