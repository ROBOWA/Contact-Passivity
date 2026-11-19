"""Opt-in larger, same-centre circle with a controlled C2 warm-up entry.

The existing circle remains untouched.  This module changes references only;
all motion is produced by the original torque controller and native integrator.
"""
from __future__ import annotations

import argparse
from dataclasses import asdict, replace
import json
from functools import lru_cache
from pathlib import Path
from time import perf_counter

import mujoco
import numpy as np

from .circular_reference import CircleConfig, CircularForceController, make_circle_sim, circle_phase
from .compliant_yield import apply_torque_limits
from .dual_fast_step import FastLimits,tool_speed_satisfied
from .dual_ledger import DualLedgerObserver, LedgerConfig
from .energy_state import HybridSnapshot
from .force_control import SLIDE, smootherstep
from .holding import Simulation
from .scene import ArmIndex, TimingConfig, load_model


class CenteredCircularForceController(CircularForceController):
    """Shift the entry point continuously while retaining the old circle centre."""
    def __init__(self, *args, legacy_radius_m=.02, entry_shift_s=2.,
                 center_xy_shift_m=(0., 0.), **kwargs):
        self.legacy_radius_m = float(legacy_radius_m)
        self.entry_shift_s = float(entry_shift_s)
        self.center_xy_shift_m = np.asarray(center_xy_shift_m, float)
        if self.center_xy_shift_m.shape != (2,) or not np.all(np.isfinite(self.center_xy_shift_m)):
            raise ValueError('finite two-vector centre shift required')
        if not np.isfinite(self.entry_shift_s) or self.entry_shift_s <= 0:
            raise ValueError('positive controlled entry duration required')
        super().__init__(*args, **kwargs)

    def reset(self, model, data, q_home):
        super().reset(model, data, q_home)
        self.legacy_origin = self.x_ref.copy()
        self.origin_shift = (self.circle.radius_m-self.legacy_radius_m)*np.array([
            np.cos(self.circle.orientation_rad), np.sin(self.circle.orientation_rad), 0.])
        self.origin_shift += np.r_[self.center_xy_shift_m, 0.]
        # x_ref is the final reference origin.  The offset below cancels this
        # shift at t=0 and has zero velocity/acceleration at both boundaries.
        self.x_ref += self.origin_shift

    def _tangential_reference(self, t):
        p, v, a = super()._tangential_reference(t)
        u = np.clip(float(t)/self.entry_shift_s, 0., 1.)
        s = smootherstep(u)
        sd = (30*u*u-60*u**3+30*u**4)/self.entry_shift_s if 0 < u < 1 else 0.
        sdd = (60*u-180*u*u+120*u**3)/self.entry_shift_s**2 if 0 < u < 1 else 0.
        return p+(s-1)*self.origin_shift, v+sd*self.origin_shift, a+sdd*self.origin_shift


class _WarmupSlew:
    """Original actuator amplitude/slew intersection during physical warmup."""
    def __init__(self, sim):
        self.previous = sim.data.qfrc_actuator.copy()
        self.rates = np.asarray(FastLimits().slew_Nm_s)

    def command(self, sim, requested):
        actual = apply_torque_limits(requested, self.previous, sim.arm.torque_limit,
                                     self.rates, sim.timing.control_period)
        sim.controller.filter_intervened = bool(np.max(abs(actual-requested)) > 1e-10)
        self.previous = actual.copy()
        return actual

    def pre(self, sim, t): pass
    def post(self, sim, t): pass


def enlarged_circle(scale=1.25):
    if not np.isfinite(scale) or scale <= 1:
        raise ValueError('a strictly enlarged finite circle is required')
    old = CircleConfig()
    return replace(old, radius_m=old.radius_m*scale, period_s=old.period_s*scale)


def make_enlarged_sim(scale=1.25, *, center_xy_shift_m=(0.,0.), entry_shift_s=2.,
                      force_amplitude_N=None):
    timing = TimingConfig()
    model = load_model(timing)
    circle = enlarged_circle(scale)
    if force_amplitude_N is not None:
        circle = replace(circle, force_amplitude_N=float(force_amplitude_N))
    ctl = CenteredCircularForceController(model, ArmIndex.from_model(model),
        timing.control_period, circle=circle,
        center_xy_shift_m=center_xy_shift_m, entry_shift_s=entry_shift_s)
    sim = Simulation(model, timing, ctl)
    sim.oracle = _WarmupSlew(sim)
    return sim


def _elapsed_for_phase(phase, circle):
    if not np.isfinite(phase) or phase < 0:
        raise ValueError('finite nonnegative entry phase required')
    w = 2*np.pi/circle.period_s
    if phase >= .5*w*circle.entry_ramp_s:
        return .5*circle.entry_ramp_s+phase/w
    lo, hi = 0., circle.entry_ramp_s
    for _ in range(50):
        mid = .5*(lo+hi)
        if circle_phase(mid, circle)[0] < phase: lo = mid
        else: hi = mid
    return .5*(lo+hi)


def prepare_enlarged_entry(scale=1.25, *, center_xy_shift_m=(0.,0.),
                           target_phase_rad=None, entry_shift_s=2., force_amplitude_N=None):
    """Same API as Stage3 prepare_entry, same phase to nearest fast tick.

    Reproduces the legacy 12s warmup solely to measure its entry phase; it does
    not copy any legacy physical state.  Enlarged motion starts from the same
    home, with a C2 5mm reference shift for the default +25% radius.
    """
    from .stage3_supervised_study import prepare_entry
    legacy, _, _ = prepare_entry()
    phase = float(legacy.controller.circle_phase)
    target_phase = phase if target_phase_rad is None else float(target_phase_rad)
    _elapsed_for_phase(target_phase, enlarged_circle(scale))
    old_omega = 2*np.pi/legacy.controller.circle.period_s
    sim = make_enlarged_sim(scale, center_xy_shift_m=center_xy_shift_m, entry_shift_s=entry_shift_s,
                            force_amplitude_N=force_amplitude_N)
    obs = GeometryObserver(sim, LedgerConfig(20., 1., .05, 20., .1))
    sim.power_observer = obs
    while sim.controller.circle_start is None:
        sim.advance(sim.timing.control_interval)
        if sim.data.time > 15:
            raise RuntimeError('enlarged circle did not acquire nominal contact')
    omega = 2*np.pi/sim.controller.circle.period_s
    # The controller's last computed reference is at physical time t-Tf.
    target = sim.controller.circle_start+_elapsed_for_phase(target_phase, sim.controller.circle)
    n = int(round((target+sim.timing.control_period-sim.data.time)/sim.timing.control_period))
    sim.advance(n*sim.timing.control_interval)
    sim.oracle = None  # subsequent runner applies exactly the same actuator path
    sim.stage8_circle_metadata = dict(scale=scale, old_circle=asdict(legacy.controller.circle),
        circle=asdict(sim.controller.circle), old_entry_time_s=float(legacy.data.time),
        new_entry_time_s=float(sim.data.time), old_entry_phase_rad=phase,
        new_entry_phase_rad=float(sim.controller.circle_phase), old_omega_rad_s=old_omega,
        new_omega_rad_s=omega, controlled_origin_shift_m=sim.controller.origin_shift.tolist(),
        center_xy_shift_m=sim.controller.center_xy_shift_m.tolist(), target_entry_phase_rad=target_phase,
        origin_shift_duration_s=sim.controller.entry_shift_s,
        old_center_m=(legacy.controller.x_ref-np.array([.02,0,0])).tolist(),
        new_center_m=(sim.controller.x_ref-np.array([sim.controller.circle.radius_m,0,0])).tolist(),
        phase_alignment_error_rad=float(sim.controller.circle_phase-phase),
        physical_state_copied_from_legacy=False, in_run_pose_resets=0)
    return sim, HybridSnapshot.capture(sim, obs.ledger.state.E_c,
        sim.data.qfrc_actuator.copy(), np.zeros(sim.model.nv)), obs


def phase_aligned_offset(metadata, old_offset_s):
    return ((metadata['old_entry_phase_rad']+metadata['old_omega_rad_s']*old_offset_s
             -metadata['new_entry_phase_rad'])/metadata['new_omega_rad_s'])


def phase_aligned_offsets(scale=1.25, old_offsets=(12., 12.8, 13.6), **entry_kwargs):
    """Measure entry once and return exact phase-based onset offsets plus audit."""
    sim, _, _ = prepare_enlarged_entry(scale, **entry_kwargs)
    meta = sim.stage8_circle_metadata
    return tuple(phase_aligned_offset(meta, v) for v in old_offsets), meta


TOOL_COLLISION_GEOMS = ('ft_sensor_collision', 'tool_holder_collision',
                         'tool_shaft_collision', 'tool_tip')


@lru_cache(maxsize=8)
def _tool_mesh_hulls(model):
    # A linear support functional attains the same maximum on the convex hull.
    # Compile once, avoiding 45k FT-mesh vertices at each native evaluation.
    from scipy.spatial import ConvexHull
    result = []
    for g in range(model.ngeom):
        if (model.body(int(model.geom_bodyid[g])).name in ('tool_mount','ft_sensor','sphere_tool')
                and model.geom_type[g] == mujoco.mjtGeom.mjGEOM_MESH):
            mesh = int(model.geom_dataid[g]); first = int(model.mesh_vertadr[mesh])
            vertices = np.asarray(model.mesh_vert[first:first+model.mesh_vertnum[mesh]], float)
            result.append((g, vertices[ConvexHull(vertices).vertices].copy()))
    return tuple(result)


def footprint_geom_order(model):
    return TOOL_COLLISION_GEOMS+tuple('visual_mesh:'+model.mesh(int(model.geom_dataid[g])).name
                                    for g, _ in _tool_mesh_hulls(model))


def tool_footprint_margin(model, data):
    """Exact support of tool collision geoms and visual meshes on table axes.

    For a box tabletop, testing the four inward edge halfplanes against each
    full projected sphere/cylinder/capsule support is the whole-footprint test,
    not a test of the TCP centre or of the path bounding box alone.
    """
    table = model.geom('tabletop').id
    basis = data.geom_xmat[table].reshape(3, 3)
    half = model.geom_size[table, :2]
    margins = []
    for name in TOOL_COLLISION_GEOMS:
        g = model.geom(name).id
        center = basis.T@(data.geom_xpos[g]-data.geom_xpos[table])
        axis = data.geom_xmat[g].reshape(3, 3)[:, 2]
        dot = basis[:, :2].T@axis
        size = model.geom_size[g]
        kind = model.geom_type[g]
        if kind == mujoco.mjtGeom.mjGEOM_SPHERE:
            support = np.full(2, size[0])
        elif kind == mujoco.mjtGeom.mjGEOM_CAPSULE:
            support = size[0]+size[1]*abs(dot)
        elif kind == mujoco.mjtGeom.mjGEOM_CYLINDER:
            support = size[0]*np.sqrt(np.maximum(0., 1-dot*dot))+size[1]*abs(dot)
        else:
            raise ValueError('unsupported physical tool footprint '+name)
        margins.append(half-abs(center[:2])-support)
    for g, vertices in _tool_mesh_hulls(model):
        center = basis.T@(data.geom_xpos[g]-data.geom_xpos[table])
        # Native compiled mesh vertices are in the geom's inertial frame;
        # geom_xpos/xmat include MuJoCo's compiled mesh centering transform.
        projected = vertices@(data.geom_xmat[g].reshape(3,3).T@basis[:, :2])+center[:2]
        margins.append(half-np.maximum(abs(projected.min(axis=0)),abs(projected.max(axis=0))))
    return np.asarray(margins)


class GeometryObserver(DualLedgerObserver):
    def post(self, sim, t_k):
        super().post(sim, t_k)
        d = sim.data
        jp = np.zeros((3, sim.model.nv))
        mujoco.mj_jacSite(sim.model, d, jp, None, sim.controller.tcp)
        c = sim.controller
        self.rows[-1].update(tcp=d.site_xpos[c.tcp].copy(), tcp_v=jp@self._velocity,
            footprint_margin_m=tool_footprint_margin(sim.model, d),
            reference=c.x_d.copy(), reference_v=c.v_d.copy(),
            reference_force_N=float(c.f_d), circle_phase=float(c.circle_phase),
            circle_rate=float(c.circle_phase_rate))


def run_lap(out, scale=1.25, *,tool_speed_m_s=.2, **entry_kwargs):
    out = Path(out); out.mkdir(parents=True, exist_ok=False)
    start = perf_counter()
    sim, _, warm = prepare_enlarged_entry(scale, **entry_kwargs)
    metadata = sim.stage8_circle_metadata
    obs = GeometryObserver(sim, LedgerConfig(20., 1., .05, None, .1),
                           predictor_normal_time_scale=1.05)
    sim.power_observer = obs
    sim.oracle = _WarmupSlew(sim)
    sim.advance(sim.steps_for(sim.controller.circle.period_s))
    a = obs.arrays()
    warm_a = warm.arrays()
    p, ref = a['tcp'][:, :2], a['reference'][:, :2]
    speed = np.linalg.norm(a['tcp_v'][:, :2], axis=1)
    requested_speed = np.linalg.norm(a['reference_v'][:, :2], axis=1)
    force = a['task_force'][:, 2]
    ci = sim.timing.control_interval
    ctl_torque = a['tau_a'][::ci]
    slew = abs(np.diff(ctl_torque, axis=0))/sim.timing.control_period
    joint_lo, joint_hi = sim.model.jnt_range[:, 0], sim.model.jnt_range[:, 1]
    limits = FastLimits(tool_speed_m_s=tool_speed_m_s)
    checks = dict(one_complete_turn=float(a['circle_phase'][-1]-a['circle_phase'][0]) >= 2*np.pi-.002,
        same_linear_reference_speed=bool(np.max(abs(requested_speed-.02*2*np.pi/6)) < 1e-12),
        same_declared_center=bool(np.max(abs(np.array(metadata['old_center_m'])[:2]+np.array(metadata['center_xy_shift_m'])-np.array(metadata['new_center_m'])[:2])) < 1e-12),
        whole_tool_footprint_inside_table=bool(a['footprint_margin_m'].min() > 0),
        force_cap=bool(force.max() <= limits.force_high_N+limits.geometry_tolerance),
        force_floor=bool(force.min() >= 6.-limits.geometry_tolerance),
        torque_magnitude=bool(np.max(abs(a['tau_a'])-sim.arm.torque_limit) <= limits.torque_tolerance_Nm),
        torque_slew=bool(np.max(slew-np.asarray(limits.slew_Nm_s)) <= limits.torque_tolerance_Nm),
        joint_position=bool(np.all(a['q'] >= joint_lo+limits.joint_margin_rad-limits.geometry_tolerance) and np.all(a['q'] <= joint_hi-limits.joint_margin_rad+limits.geometry_tolerance)),
        joint_speed=bool(abs(a['qvel']).max() <= limits.joint_speed_rad_s+limits.geometry_tolerance),
        tool_workspace=bool(np.all(a['tcp'] >= np.asarray(limits.tool_low_m)-limits.geometry_tolerance) and np.all(a['tcp'] <= np.asarray(limits.tool_high_m)+limits.geometry_tolerance)),
        tool_speed=tool_speed_satisfied(np.linalg.norm(a['tcp_v'], axis=1),limits.tool_speed_m_s,tolerance=limits.geometry_tolerance),
        no_unexpected_contacts=bool(np.all(a['n_unexpected'] == 0)),
        BH_exact_flat=bool(np.array_equal(a['B_H'], np.full(len(a['t']), .05))),
        both_floors=bool(a['b_E'].min() >= 0 and a['B_H'].min() >= 0),
        ledger_closure=bool(abs(a['ledger_error']).max() < 1e-9))
    dt = float(a['t_end'][-1]-a['t'][0])
    summary = dict(passed=all(checks.values()), checks=checks, metadata=metadata,
        tool_speed_acceptance_limit_m_s=limits.tool_speed_m_s,
        interval_s=[float(a['t'][0]), float(a['t_end'][-1])], duration_s=dt,
        commanded_radius_mm=sim.controller.circle.radius_m*1000,
        commanded_diameter_mm=sim.controller.circle.radius_m*2000,
        measured_xy_diameter_mm=(np.ptp(p, axis=0)*1000).tolist(),
        reference_xy_diameter_mm=(np.ptp(ref, axis=0)*1000).tolist(),
        actual_speed_mean_m_s=float(speed.mean()), actual_speed_RMS_error_m_s=float(np.sqrt(np.mean((speed-requested_speed)**2))),
        reference_speed_m_s=float(requested_speed.mean()),
        path_RMS_m=float(np.sqrt(np.mean(np.sum((p-ref)**2, axis=1)))),
        force_RMS_N=float(np.sqrt(np.mean((force-a['reference_force_N'])**2))),
        force_range_N=[float(force.min()), float(force.max())],
        whole_tool_edge_margin_min_m=float(a['footprint_margin_m'].min()),
        whole_tool_edge_margin_geom_order=footprint_geom_order(sim.model),
        torque_peak_ratio=float(np.max(abs(a['tau_a'])/sim.arm.torque_limit)),
        joint_slew_peak_Nm_s=slew.max(axis=0).tolist(),
        b_E_min_J=float(a['b_E'].min()), B_H_min_J=float(a['B_H'].min()),
        cycle_b_E_slope_J_s=float((a['b_E'][-1]-a['E_c_start'][0]+1.)/dt),
        actual_actuator_work_J=float(obs.ledger.work_a), upper_spill_E_J=float(obs.ledger.spill_E),
        E_c_initial_J=20., E_c_final_J=float(a['E_c'][-1]),
        ledger_error_J=float(abs(a['ledger_error']).max()), warmup_duration_s=metadata['new_entry_time_s'],
        native_dt_s=sim.timing.timestep, predictor_normal_scale=1.05,
        scope='One native no-human applied enlarged lap, no QP/supervisor claim; original controller, amplitude/slew and hard limits; zero dissipation credit.',
        wall_s=perf_counter()-start)
    warm_slew = abs(np.diff(warm_a['tau_a'][::ci], axis=0))/sim.timing.control_period
    summary['controlled_warmup'] = dict(duration_s=metadata['new_entry_time_s'],
        whole_tool_edge_margin_min_m=float(warm_a['footprint_margin_m'].min()),
        force_peak_N=float(warm_a['task_force'][:,2].max()),
        control_slew_peak_Nm_s=warm_slew.max(axis=0).tolist(),
        torque_peak_ratio=float(np.max(abs(warm_a['tau_a'])/sim.arm.torque_limit)),
        tool_speed_peak_m_s=float(np.linalg.norm(warm_a['tcp_v'], axis=1).max()),
        no_unexpected_contacts=bool(np.all(warm_a['n_unexpected']==0)),
        physical_state_resets_after_initial_home=0,
        note='Controlled startup before demonstration accounts are initialized; cap20J spill retained in this warmup log. No in-run budget assignment.')
    np.savez_compressed(out/'lap_native.npz', **a)
    np.savez_compressed(out/'controlled_warmup_native.npz', **warm_a)
    (out/'summary.json').write_text(json.dumps(summary, indent=2)+'\n')
    return summary


def plot_comparison(lap, old_run, out=None):
    """Saved old/new physical XY, same axes; kinematics only, no dynamics replay."""
    import hashlib
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    lap, old_run = Path(lap), Path(old_run)
    out = Path(out) if out else lap
    out.mkdir(parents=True, exist_ok=True)
    lap_summary = json.loads((lap/'summary.json').read_text())
    radius_mm = lap_summary['commanded_radius_mm']
    scale = lap_summary['metadata']['scale']
    old_center = np.asarray(lap_summary['metadata']['old_center_m'])[:2]
    new_center = np.asarray(lap_summary['metadata']['new_center_m'])[:2]
    center_delta_mm = (new_center-old_center)*1000
    center_label = ('Same centre' if np.max(abs(center_delta_mm)) < 1e-9 else
                    f'Centre shift ({center_delta_mm[0]:.3f}, {center_delta_mm[1]:.3f}) mm')
    new = np.load(lap/'lap_native.npz', allow_pickle=False)
    source = old_run/'physical_log.npz'
    old = np.load(source, allow_pickle=False)
    init = np.load(old_run/'initial.npz', allow_pickle=False)
    from .energy_state import controller_from_bytes
    model = load_model(); data = mujoco.MjData(model)
    ctl = controller_from_bytes(init['controller_blob'].tobytes(), model)
    mask = (old['t'] >= old['t'][0]) & (old['t'] < old['t'][0]+ctl.circle.period_s-1e-9)
    t, q = old['t'][mask], old['q'][mask]
    xyz = []
    for row in q:
        data.qpos[:] = row
        mujoco.mj_kinematics(model, data)
        xyz.append(data.site_xpos[model.site('tcp').id].copy())
    xy = np.asarray(xyz)[:, :2]
    # The circular reference is held at fast-control times, matching the logs.
    ct = old['t'][0]+np.floor((t-old['t'][0])/.001+1e-6)*.001
    phase = 2*np.pi/ctl.circle.period_s*(ct-ctl.circle_start-.5*ctl.circle.entry_ramp_s)
    old_ref = ctl.x_ref[:2]+ctl.circle.radius_m*np.column_stack((np.cos(phase)-1, np.sin(phase)))
    fig, ax = plt.subplots(figsize=(8,7), constrained_layout=True)
    ax.plot(old_ref[:,0]*1000, old_ref[:,1]*1000, '--', color='tab:blue', label='Old prescribed: r=20 mm')
    ax.plot(xy[:,0]*1000, xy[:,1]*1000, color='tab:blue', alpha=.8, label='Old measured: accepted Stage 7 prefix')
    ax.plot(new['reference'][:,0]*1000, new['reference'][:,1]*1000, '--', color='tab:orange', label=f'New prescribed: r={radius_mm:g} mm')
    ax.plot(new['tcp'][:,0]*1000, new['tcp'][:,1]*1000, color='tab:orange', alpha=.8, label='New measured: native enlarged lap')
    ax.set(xlabel='World x [mm]', ylabel='World y [mm]', title=f'Diameter {2*radius_mm:g} mm (+{(scale-1)*100:g}%); same prescribed linear speed\n{center_label}')
    ax.axis('equal'); ax.grid(alpha=.25); ax.legend(fontsize=9)
    fig.savefig(out/'old_new_xy.png', dpi=150); plt.close(fig)
    result = dict(old_run=str(old_run), old_native_source=str(source),
        old_native_sha256=hashlib.sha256(source.read_bytes()).hexdigest(),
        old_interval_s=[float(t[0]), float(t[-1]+.00025)],
        old_measured_xy_diameter_mm=(np.ptp(xy,axis=0)*1000).tolist(),
        new_measured_xy_diameter_mm=(np.ptp(new['tcp'][:,:2],axis=0)*1000).tolist(),
        old_commanded_radius_mm=ctl.circle.radius_m*1000,
        new_commanded_radius_mm=radius_mm,
        old_center_xy_m=old_center.tolist(), new_center_xy_m=new_center.tolist(),
        scope='Kinematics from saved actual native q; no rerun, interpolation, alignment scaling or dynamics modification; identical XY millimetre axes.')
    (out/'old_new_xy.json').write_text(json.dumps(result, indent=2)+'\n')
    return result


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('--out', type=Path, required=True); p.add_argument('--scale', type=float, default=1.25)
    p.add_argument('--old-run', type=Path)
    p.add_argument('--center-shift-x', type=float, default=0.)
    p.add_argument('--center-shift-y', type=float, default=0.)
    p.add_argument('--target-phase', type=float)
    p.add_argument('--entry-shift-s', type=float, default=2.)
    args = p.parse_args(); s = run_lap(args.out, args.scale,
        center_xy_shift_m=(args.center_shift_x, args.center_shift_y),
        target_phase_rad=args.target_phase, entry_shift_s=args.entry_shift_s)
    if args.old_run: plot_comparison(args.out, args.old_run)
    print(json.dumps(s, indent=2)); return 0 if s['passed'] else 2


if __name__ == '__main__': raise SystemExit(main())
