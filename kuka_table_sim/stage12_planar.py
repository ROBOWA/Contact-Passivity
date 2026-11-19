"""Opt-in table-plane Kelvin--Voigt hand, using the accepted tensor law.

This is a virtual bilateral known hand, not a native human/body collision
model.  K=k*Pi and D=d*Pi project the COMPUTED force (including robot vertical
motion), not merely the prescribed anchor path.  The existing smooth-hand
sample/derivative, structured serialization and replay paths remain unchanged.
"""
from __future__ import annotations

import hashlib
import json

import mujoco
import numpy as np

from .demo_hand_calibration import LinearAnchor
from .oracle_physics import HumanPort, integration_state, restore_state
from .spring_hand import QuinticAnchor, SmoothHandAnchor
from .stage11_proximal import collision_surface_distance, point_kinematics


PRIOR_STRONG_DIRECTION_WORLD = (
    -.8752578083501471, .15544851515773495, .4579951179405219)


def unit(value, name='direction'):
    value = np.asarray(value, dtype=float)
    if value.shape != (3,) or not np.isfinite(value).all():
        raise ValueError(f'finite world 3-vector {name} required')
    norm = float(np.linalg.norm(value))
    if norm <= 1e-12:
        raise ValueError(f'nonzero {name} required')
    return value / norm


def planar_projector(normal):
    normal = unit(normal, 'table normal')
    return normal, np.eye(3) - np.outer(normal, normal)


def table_plane(model, data, geom='tabletop'):
    """Actual fixed table geom +Z world normal; either sign defines same Pi."""
    gid = model.geom(geom).id
    bid = int(model.geom_bodyid[gid])
    ancestor = bid
    while ancestor:
        if model.body_dofnum[ancestor] or model.body_mocapid[ancestor] >= 0:
            raise ValueError('constant planar hand requires a fixed stationary table')
        ancestor = int(model.body_parentid[ancestor])
    rotation = np.asarray(data.geom_xmat[gid]).reshape(3, 3).copy()
    normal, projection = planar_projector(rotation[:, 2])
    return dict(table_geom=geom, table_geom_id=int(gid),
                table_geom_body=model.body(bid).name,
                table_normal_world=normal.tolist(),
                planar_projection_world=projection.tolist(),
                table_world_orientation=rotation.tolist(),
                table_world_position_m=np.asarray(data.geom_xpos[gid]).tolist(),
                normal_source='actual fixed tabletop geom local +Z transformed by native FK')


def select_direction(policy, projection, *, velocity, tangent, radial,
                     prior=PRIOR_STRONG_DIRECTION_WORLD, world=(1., 0., 0.),
                     outward=None, inward_preference=False):
    """Project the declared direction; never silently flip opposition.

    The optional explicit inward-preference flag can reverse the direction.
    Its resulting velocity/power alignment is recorded, not assumed opposing.
    Actual KV force can subsequently rotate/reverse; no unilateral clipping is
    hidden in this direction choice.
    """
    projection = np.asarray(projection, dtype=float)
    if projection.shape != (3, 3) or not np.isfinite(projection).all():
        raise ValueError('finite 3x3 plane projection required')
    requested = {'prior_strong': prior, 'opposition': -np.asarray(velocity),
                 'tangent': tangent, 'radial': radial, 'world': world}.get(policy)
    if requested is None:
        raise ValueError('unknown planar direction policy')
    requested = unit(requested)
    direction = unit(projection @ requested, 'nonzero projected direction')
    projected_requested = direction.copy()
    flipped = False
    if outward is not None:
        outward = unit(outward, 'audited point outward normal')
        if inward_preference and float(direction @ outward) > 0:
            direction = -direction
            flipped = True
    return direction, dict(requested_direction_world=requested.tolist(),
        projected_requested_direction_world=projected_requested.tolist(),
        initial_offset_direction_world=direction.tolist(),
        inward_preference_requested=bool(inward_preference),
        flipped_to_inward=flipped,
        initial_direction_dot_outward=(None if outward is None else float(direction @ outward)),
        initial_direction_dot_point_velocity_m_s=float(direction @ np.asarray(velocity)),
        direction_selection_scope='plane projection; optional EXPLICIT inward flip can change opposing into assisting; actual KV force is not clipped to inward')


def make_episode(sim, name, config):
    """Existing runner episode API; all branches share the exact full-matrix law."""
    data = mujoco.MjData(sim.model)
    restore_state(sim.model, data, integration_state(sim.model, sim.data))
    mujoco.mj_kinematics(sim.model, data)
    mujoco.mj_comPos(sim.model, data)
    plane = table_plane(sim.model, data)
    normal = np.asarray(plane['table_normal_world'])
    projection = np.asarray(plane['planar_projection_world'])
    body, local = config.human_body, tuple(config.human_local)
    port = HumanPort(sim.model, body, local)
    point, velocity, *_ = port.sample(data, np.zeros(3))
    phase = float(sim.controller.circle_phase) + sim.controller.circle.orientation_rad
    tangent = np.array([-np.sin(phase), np.cos(phase), 0.])
    radial = np.array([np.cos(phase), np.sin(phase), 0.])
    surface = unit(config.human_surface_normal_local)
    outward = data.xmat[sim.model.body(body).id].reshape(3, 3) @ surface
    policy = getattr(config, 'planar_direction_policy', 'prior_strong')
    direction, chosen = select_direction(policy, projection, velocity=velocity,
        tangent=tangent, radial=radial,
        prior=getattr(config, 'planar_prior_direction_world', PRIOR_STRONG_DIRECTION_WORLD),
        world=getattr(config, 'planar_direction_world', (1., 0., 0.)),
        outward=outward,
        inward_preference=getattr(config, 'planar_inward_preference', False))
    k = float(getattr(config, 'planar_K_N_m', 120.))
    d = float(getattr(config, 'planar_D_Ns_m', 15.))
    offset = float(getattr(config, 'planar_offset_m', .01))
    ramp = float(getattr(config, 'planar_ramp_s', .25))
    hold = float(getattr(config, 'planar_hold_s', .8))
    follow = float(getattr(config, 'planar_anchor_follow_fraction', 0.))
    if not np.isfinite([k, d, offset, ramp, hold, follow]).all() or min(k, d, offset, hold) < 0 or ramp <= 0:
        raise ValueError('finite nonnegative planar gains/offset/hold and positive ramp required')
    start = float(data.time) + sim.timing.control_period
    duration = 2 * ramp + hold
    initial = point + offset * direction
    anchor_velocity = follow * (projection @ velocity)
    kind = getattr(config, 'planar_anchor_kind', 'quintic')
    if kind == 'quintic':
        anchor = QuinticAnchor(initial, initial + duration * anchor_velocity, start, duration)
    elif kind == 'linear':
        anchor = LinearAnchor(initial, anchor_velocity, start, duration)
    else:
        raise ValueError('quintic or linear planar anchor required')
    hand = SmoothHandAnchor(anchor, k * projection, d * projection,
        start=start, ramp=ramp, hold=hold, body=body, local=local)
    provenance = dict(**plane, body=body, local=list(local), K=hand.K0.tolist(),
                      D=hand.D0.tolist(), start=start, ramp=ramp, hold=hold,
                      anchor_kind=kind, anchor_initial=initial.tolist(),
                      anchor_final=anchor.final.tolist(), direction=chosen)
    encoded = json.dumps(provenance, sort_keys=True, separators=(',', ':'), allow_nan=False).encode()
    return hand, dict(name=name, time_s=start, end_s=hand.end,
        installed_s=float(data.time), pending_install_delay_s=sim.timing.control_period,
        body=body, local=local, point=point, velocity=velocity,
        K=hand.K0, D=hand.D0, ramp_s=ramp, hold_s=hold,
        anchor=initial, anchor_final=anchor.final, anchor_kind=kind,
        anchor_duration_s=duration, anchor_follow_fraction=follow,
        anchor_offset_world_m=offset * direction, anchor_retreat_m=0.,
        direction_policy=policy, reference_phase_rad=phase,
        reference_tangent_world=tangent, reference_radial_world=radial,
        material_point_kinematics=point_kinematics(sim.model, data, body, local),
        collision_surface=collision_surface_distance(sim.model, body, local),
        surface_normal_world=outward, planar_K_N_m=k, planar_D_Ns_m=d,
        plane_provenance_sha256=hashlib.sha256(encoded).hexdigest(),
        planar_force_equation='F=activity*Pi*(k*(xh-xc)+d*(vh-vc)); Kdot/Ddot use the same constant Pi',
        planar_force_tolerance_N=1e-12, **plane, **chosen,
        direction_scope='virtual bilateral spring-damper known input at audited material point; actual projected force can rotate or pull, actual F dot surface normal must be audited separately')
