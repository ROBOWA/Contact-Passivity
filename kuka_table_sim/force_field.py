"""C's stateless world-force velocity reference at a body-local material point.

This behavior has no hand model or future-input interface. The surrounding
simulator/predictor still uses its known spring hand and contact model.
"""
from dataclasses import dataclass, asdict
import hashlib
import json
import numpy as np


@dataclass(frozen=True)
class ForceFieldConfig:
    enabled: bool = False
    weight: float = 1000.
    gain_m_s_N: float = .01
    deadband_N: float = .1
    full_activation_N: float = 1.
    target_speed_m_s: float = .04

    def __post_init__(self):
        values = (self.weight, self.gain_m_s_N, self.deadband_N,
                  self.full_activation_N, self.target_speed_m_s)
        if (type(self.enabled) is not bool or not np.isfinite(values).all() or
            min(self.weight, self.gain_m_s_N, self.deadband_N) < 0 or
            self.full_activation_N <= self.deadband_N or self.target_speed_m_s <= 0):
            raise ValueError('finite nonnegative field gains and ordered activation required')


@dataclass(frozen=True)
class ForceObservation:
    time_s: float
    body: str
    local_m: tuple
    force_world_N: tuple
    provenance: str
    frame: str = 'world'
    convention: str = 'human_on_robot'

    def __post_init__(self):
        if (not np.isfinite(self.time_s) or not self.body or not self.provenance or
            self.frame != 'world' or self.convention != 'human_on_robot'):
            raise ValueError('timed world human-on-robot observation required')
        for name in ('local_m', 'force_world_N'):
            value = np.asarray(getattr(self, name), float)
            if value.shape != (3,) or not np.isfinite(value).all():
                raise ValueError('finite material point and force three-vectors required')
            object.__setattr__(self, name, tuple(float(x) for x in value))


def canonical(value):
    def convert(x):
        if isinstance(x, np.ndarray): return x.tolist()
        if isinstance(x, np.generic): return x.item()
        raise TypeError(type(x).__name__)
    return json.dumps(value, default=convert, sort_keys=True, separators=(',', ':'), allow_nan=False)


def digest(value):
    return hashlib.sha256(canonical(value).encode()).hexdigest()


def velocity_field(config, observation):
    """Only current force + point contract enter this reference shaper.

    w_eff = w*smootherstep((|f|-deadband)/(full-deadband));
    gamma(r) = activation*vmax*tanh(gain*r/vmax)/r. Both target and
    effective cost enter continuously at the deadband. TARGET bound only.
    """
    if type(config) is not ForceFieldConfig or type(observation) is not ForceObservation:
        raise ValueError('explicit field configuration and force observation required')
    f = np.asarray(observation.force_world_N)
    r = float(np.linalg.norm(f))
    u = float(np.clip((r-config.deadband_N)/(config.full_activation_N-config.deadband_N), 0., 1.))
    activation = u**3*(10.-15.*u+6.*u*u)
    weight = config.weight*activation if config.enabled and config.gain_m_s_N > 0 else 0.
    gamma = activation*config.target_speed_m_s*np.tanh(config.gain_m_s_N*r/config.target_speed_m_s)/r if r else 0.
    target = gamma*f if weight else np.zeros(3)
    return dict(config=asdict(config), observation=asdict(observation),
                active=bool(weight > 0), w_effective=float(weight),
                gamma_m_s_N=float(gamma if weight else 0.), target_world_m_s=target.tolist())


def quadratic_value(H, g, delta, constant=0.):
    d = np.asarray(delta, float)
    return float(.5*d@np.asarray(H)@d + np.asarray(g)@d + constant)


def commanded_objective(H, g, torque, nominal, constant=0.):
    """Evaluate the exact represented command relative to represented nominal.

    A solver's raw delta is diagnostic data: (nominal+delta)-nominal need not
    equal delta in floating point. Producer, realization and validation use
    this same convention without relaxing exact proof or physical checks.
    """
    return quadratic_value(H,g,np.asarray(torque,float)-np.asarray(nominal,float),constant)


def assemble_objective(H0, GH, v0, field):
    H0, GH, v0 = np.asarray(H0, float), np.asarray(GH, float), np.asarray(v0, float)
    if GH.shape != (3, len(H0)) or v0.shape != (3,) or not np.isfinite(np.r_[H0.ravel(), GH.ravel(), v0]).all():
        raise ValueError('finite endpoint material-point objective required')
    if not field['active']: return H0.copy(), np.zeros(len(H0)), 0.
    w = field['w_effective']; error = v0-np.asarray(field['target_world_m_s'])
    return H0+w*GH.T@GH, w*GH.T@error, float(.5*w*(error@error))


def tracking_objective(torque_limits, linear, field=None):
    from .dual_candidate_qp import tracking_hessian
    H0 = tracking_hessian(np.diag(1./np.asarray(torque_limits)**2), linear['Jlin'],
                          linear['Jang'], linear['L'], 10.*np.eye(3), .1)
    if field is None: return H0, np.zeros(len(H0)), 0., H0
    H, g, c = assemble_objective(H0, linear['GH'], linear['vH0_plus'], field)
    return H, g, c, H0


def objective_record(field, snapshot_sha256, nominal, linear=None, H0=None):
    record = dict(field=field, snapshot_sha256=snapshot_sha256, nominal_Nm=np.asarray(nominal).tolist())
    if linear is not None:
        H, g, c = assemble_objective(H0, linear['GH'], linear['vH0_plus'], field)
        record.update(H0=np.asarray(H0).tolist(), GH=linear['GH'].tolist(),
                      vH0_plus=linear['vH0_plus'].tolist(), H=H.tolist(), g=g.tolist(), constant=c)
    return record


def validate_record(record, config, observation, snapshot_sha256, torque=None):
    """Reproduce the saved objective; caller binds the sealed FD map to a route.

    No new physics replay or new force prediction occurs here. The current
    observation is independently acquired by the runtime at the covered state.
    """
    expected = velocity_field(config, observation)
    if (canonical(record['field']) != canonical(expected) or
        record['snapshot_sha256'] != snapshot_sha256):
        raise ValueError('stale force-field config/sample/contact/snapshot')
    if expected['active']:
        H, g, c = assemble_objective(record['H0'], record['GH'], record['vH0_plus'], expected)
        if (not np.array_equal(H, record['H']) or not np.array_equal(g, record['g']) or c != record['constant']):
            raise ValueError('saved force-field objective differs from assembly')
        if torque is not None:
            value = commanded_objective(H, g, torque, record['nominal_Nm'], c)
            if value != record['executed_objective']:
                raise ValueError('saved force-field executed objective differs')
    return expected
