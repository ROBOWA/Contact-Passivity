"""C sphere DS (archived or proposed normal law) -> A weighted dual-account QP (or QP off) -> sphere plant.

Derived from run_sphere.py (sphere_A_live/20261203_A_s2xe15ha). Changes, all opt-in by argument:
  --law measured|reference   nominal normal law (laws.py); measured = frozen archived class
  --d 400|150                DS damping gains d_n = d_t
  --plant-k K                true sphere stiffness; the DS and the QP predictor keep the 38,000 N/m model
  --qp on|off                off: nominal torque passes through the same torque-box/slew limits,
                             Brake is never requested, accounts are still settled (audit only)
  --checkpoint PATH          established-contact state at 3.5 s (make_checkpoint.py)
With --law measured --d 400 --plant-k 38000 --qp on --checkpoint SPHERE_INITIAL.json it is the
archived experiment (checked by reproducing its records).
"""
from pathlib import Path
import sys, json, copy
import numpy as np
import mujoco
from frozen_c import HERE, ROOT, PIN, CONFIG, sw, clock, sha
import sphere_runtime as rt
from sphere_prediction import Predictor
import sphere_qp as qp
from stream_logs import StreamList
from kuka_table_sim.unified_contact_robot import MeasurementAdapter
from laws import make_ds


def pop_arg(name, cast=str, default=None):
    if name in sys.argv:
        i = sys.argv.index(name); v = cast(sys.argv[i + 1]); del sys.argv[i:i + 2]; return v
    return default


MODEL_K = 38000.
LAW = pop_arg('--law', str, 'measured'); D = pop_arg('--d', float, 400.); PLANT_K = pop_arg('--plant-k', float, MODEL_K)
SPEED = pop_arg('--speed-mm-s', float, 10.); QP_ON = pop_arg('--qp', str, 'on') == 'on'
CKPT = Path(pop_arg('--checkpoint', str, str(HERE / 'SPHERE_INITIAL.json')))
CP = json.loads(CKPT.read_text())
if 'law' in CP:
    assert (CP['law'], CP['d_N_s_m'], CP['plant_k_N_m']) == (LAW, D, PLANT_K), 'checkpoint/run condition mismatch'
else:
    assert (LAW, D, PLANT_K) == ('measured', 400., MODEL_K), 'archived checkpoint is measured/D400/k38000'
LIVE = []
rt.ROOT = ROOT; rt.build_rows = qp.build_rows; rt.solve_rows = qp.solve_rows
base_save = rt.save


def stream_save(path, value):
    if isinstance(value, StreamList):
        value.flush(); base_save(path.with_suffix('.stream.json'), dict(schema='lossless-gzip-jsonl-v1', path=value.path.name, records=len(value)))
    else:
        base_save(path, value)


rt.save = stream_save

if not QP_ON:
    def _no_rows(*a, **k):
        return dict(human_shaping=None)

    def _passthrough(rows, nominal, settings=None):
        run = LIVE[-1]; lim = run.arm.torque_limit
        slew = np.asarray(run.base['physical_limits_unchanged']['slew_Nm_s']) * 0.002
        tau = np.clip(np.clip(nominal, -lim, lim), run.previous - slew, run.previous + slew)
        return dict(accepted=True, torque=tau, cause=None, solver_called=False, mode='QP_OFF_PASSTHROUGH',
                    limited=bool(np.any(tau != nominal)))
    rt.build_rows = _no_rows; rt.solve_rows = _passthrough


class Table:
    def __init__(self, m, c):
        self.plant = sw.SpherePlant(m, c); self.tip = self.plant.tip; self.body = self.plant.body; self.radius = self.plant.ball
        self.k = c['km_N_m']; self.c = c['cm_Ns_m']; self.speed_eps = c['slip_regularization_m_s']; self.normal = np.array([0., 0., 1.]); self.plane_z = 0.
        self.sphere_centre = sw.sphere_center(c); self.sphere_radius = c['sphere_radius_m']

    def sample(self, d):
        g = self.plant.geometry(d); N, F = self.plant.sample(g)
        return dict(Fn=N, force=F, Ft=F - N * g['normal'], point=g['point'], normal=g['normal'], geometry=g)

    def apply(self, d):
        g = self.plant.geometry(d); N, F = self.plant.sample(g); self.plant.apply(d, g, F)


class Geometry:
    def __init__(self, m, table): self.model = m; self.table = table; self.tcp = m.site('tcp').id

    def read(self, d, tick):
        g = self.table.plant.geometry(d); local = d.xmat[self.table.body].reshape(3, 3).T @ (g['point'] - d.xpos[self.table.body])
        return {**g, 'tick': int(tick), 'raw_time_s': float(d.time), 'q': d.qpos.copy(), 'qvel': d.qvel.copy(), 'task_J': g['J'],
                'rotation_J': g['W'], 'contact_J': g['Jc'], 'task_rotation': g['rotation'], 'local_point': local, 's': g['gap']}


class Adapter(MeasurementAdapter):
    def completed_packet(self, data, cache, **kwargs):
        packet, audit = super().completed_packet(data, cache, **kwargs)
        packet['normal'] = cache['normal'].copy(); return packet, audit


class Noise:
    def __init__(self, c):
        full = np.random.Generator(np.random.PCG64(c['noise_seed'])).normal(size=(60000, 3)) * c['noise_sigma_N']
        self.values = full[CP['noise_next_source_index']:]
        import hashlib
        self.sha256 = hashlib.sha256(self.values.astype('<f8').tobytes()).hexdigest()

    def sample(self, k): return self.values[k].copy()


class Core:
    def __init__(self, owner, c):
        self.owner = owner; self.ds = make_ds(LAW, c); self.ds.state = copy.deepcopy(CP['core'])
        if LAW == 'reference':
            self.ds.delta_c_rate = float(CP['delta_c_rate'])
        self.measured = np.array(CP['last_measured_force']); self.measurement_time = -.001; self.availability = 0.
        self.pending = None; self.held = None; self.queries = []; self.updates = []; self.native_packets = 0

    def snapshot(self): return {'state': {**self.ds.state, 'available_tick': self.owner.tick}}

    def nominal(self, g):
        update = None
        if self.pending is not None:
            p = self.pending; assert p['tick'] == self.owner.tick - 1
            self.ds.n = np.array(p['normal']); obs = dict(tick=self.ds.state['tick'], normal=p['normal'], measured_force=p['force_world'],
                                                         valid=p['trusted'] and p['aligned'], delta=p['delta'], delta_dot=p['delta_dot'], slip=p['slip'])
            before = copy.deepcopy(self.ds.state); update = self.ds.commit(obs, self.held, intervened=p['intervened'])
            self.updates.append(dict(control_t_s=g['raw_time_s'], packet_tick=p['tick'], measurement_time_s=p['measurement_time_s'],
                                     availability_time_s=p['availability_time_s'], pre=before, post=copy.deepcopy(self.ds.state), observation=obs, event=update))
            self.pending = None
        z = dict(g, tick=self.ds.state['tick'], measured_force=self.measured.copy(), valid=True); before = copy.deepcopy(self.ds.state)
        f = self.ds.query(z); assert before == self.ds.state
        f.update(F_nom=f['Fparallel'] - g['normal'] * f['Fn_inward'], Fhat=f['Fn_hat'])
        age = g['raw_time_s'] - self.measurement_time; assert abs(age - .001) < 1e-9 and self.availability <= g['raw_time_s'] + 1e-9
        self.queries.append(dict(elapsed_s=g['raw_time_s'], tick=g['tick'], q=g['q'], v=g['qvel'], state=before, field=f,
                                 geometry={k: g[k] for k in ['normal', 'gap', 'point', 'projection', 'r_contact', 'contact_velocity', 'slip']},
                                 measured_force=self.measured.copy(), measurement_age_s=age, measurement_time_s=self.measurement_time,
                                 availability_time_s=self.availability))
        self.held = f; self.geometry = g; return f

    def commit(self, p):
        self.pending = copy.deepcopy(p); self.measured = np.array(p['force_world']); self.measurement_time = p['measurement_time_s']
        self.availability = p['availability_time_s']; self.native_packets += 1
        return {'queued': True, 'estimator_updates_only_at_control': True}


class Mapping:
    def __init__(self, owner, c): self.o = owner; self.c = c; self.home = np.array(CP['home'])

    def propose(self, d, g, F_nom, confirmed):
        f = self.o.core.held; o = sw.orientation_reference(g['rotation'], g['normal'], g['gap'], self.c)
        raw, parts = sw.torque(self.o.model, d, g, f['Fparallel'], f['Fn_inward'], o['qd'], self.c, self.home)
        self.o.core.queries[-1].update(raw_nominal=raw.copy(), orientation=o, mapping_parts=parts)
        return dict(raw=raw, parts=parts, orientation=o)

    def accept(self, p, intervened): pass


class SphereRun(rt.Run):
    def __init__(self, settings, preset, scenario='normal'):
        super().__init__(settings, preset, scenario)
        assert scenario == 'normal' and self.qs.account_alphas == (.05, .005) and self.qs.human_cbf_r2 == 0
        self.cfg = copy.deepcopy(CONFIG); self.cfg.update(speed_m_s=SPEED / 1000, d_normal_Ns_m=D, d_tangent_Ns_m=D, km_N_m=MODEL_K)
        self.plant_cfg = copy.deepcopy(self.cfg); self.plant_cfg['km_N_m'] = PLANT_K
        self.model, self.data, self.arm, home = sw.fresh_robot(self.cfg, np.array(CP['q'])); self.data.qvel[:] = CP['v']; self.data.time = 0.
        self.previous = np.array(CP['previous_actual']); self.data.ctrl[:] = self.previous; mujoco.mj_forward(self.model, self.data)
        self.col = copy.copy(self.model); self.cd = mujoco.MjData(self.col)
        self.table = Table(self.model, self.plant_cfg); self.geom = Geometry(self.model, self.table)
        self.core = Core(self, self.cfg); self.mapping = Mapping(self, self.cfg)
        self.tick = 0; self.start_tick = 0; self.epoch = 0.; self.contact_age_s = .02
        self.noise = Noise(self.cfg); self.adapter = Adapter(self.model, self.base, self.noise); self.adapter.geometry = self.geom; self.adapter.h = .001
        proxy = copy.copy(self.table); proxy.k = MODEL_K; proxy.c = self.cfg['cm_Ns_m']  # QP contact model = controller model
        self.predictor = Predictor(self.model, proxy, self.body, self.local, self.pc)
        self.prediction_builds = 0; original = self.predictor.build

        def counted(*a, **k):
            self.prediction_builds += 1; return original(*a, **k)
        self.predictor.build = counted
        if not QP_ON:
            self.eta = np.array([-np.inf, -np.inf])  # never request Brake
        out = Path(sys.argv[sys.argv.index('--out') + 1])
        self.records = StreamList(out / 'NATIVE.jsonl.gz', rt.safe); self.controls = StreamList(out / 'CONTROLS.jsonl.gz', rt.safe)
        self.core.queries = StreamList(out / 'C_QUERIES.jsonl.gz', rt.safe); self.core.updates = StreamList(out / 'C_UPDATES.jsonl.gz', rt.safe)
        tip = self.model.geom('tool_tip').id; tcp = self.model.site('tcp').id
        assert np.allclose(self.model.geom_pos[tip], self.model.site_pos[tcp], atol=1e-14) and self.model.geom_bodyid[tip] == self.model.site_bodyid[tcp]
        protocol = [dict(stage=k, kind='outward' if k == 1 else 'opposed_circle_tangent', **preset[f'push{k}']) for k in (1, 2)]
        self.script = rt.KnownScript.from_config(dict(schema='demo2-known-first-two-v1', epoch_s=0., centre_xy_m=self.cfg['centre_xy_m'],
                                                      body='link4', local_m=self.local.tolist(), protocol=protocol))
        self.inputs = copy.deepcopy(self.inputs)
        self.inputs['manifest'] = dict(schema='A-C-sphere-integration-v1+qp-reference-ds-20261204', law=LAW, d_N_s_m=D, plant_k_N_m=PLANT_K,
                                       model_k_N_m=MODEL_K, qp_enabled=QP_ON, speed_mm_s=SPEED, checkpoint=str(CKPT), checkpoint_sha256=sha(CKPT),
                                       C_source=PIN['validated_source']['commit'], C_resolved_config=self.cfg, plant_config_k=PLANT_K,
                                       nominal_noise_sha256=self.noise.sha256,
                                       own_source_hashes={n: sha(HERE / n) for n in ['run_qp.py', 'laws.py', 'sphere_prediction.py', 'sphere_qp.py', 'sphere_runtime.py']},
                                       canonical_hashes=PIN['canonical_hashes'])
        LIVE.append(self)

    def check(self, end, row, previous, dt):
        reasons = super().check(end, row, previous, dt)
        if not QP_ON and 'MEASURED_ACTUATION_ACCOUNT_FLOOR' in reasons:
            reasons.remove('MEASURED_ACTUATION_ACCOUNT_FLOOR')  # audit-only accounts without the QP
            row['C_floor_crossed_audit'] = True
        return reasons

    def physics(self, d, tau, force):
        tab = self.table.sample(d); point = tab['point']; local = d.xmat[self.table.body].reshape(3, 3).T @ (point - d.xpos[self.table.body]); normal = tab['normal']
        row, end = super().physics(d, tau, force); g1 = self.table.plant.geometry(end)
        material_end = end.xpos[self.table.body] + end.xmat[self.table.body].reshape(3, 3) @ local
        measured = self.adapter.sensor.sample(d, row['time_s']).corrected; error = float(np.max(abs(measured - tab['force']))); assert error < 1e-6, error
        row.update(sphere_normal=normal, sphere_normal_end=g1['normal'], sphere_contact_point=point, sphere_contact_point_end=g1['point'],
                   sphere_projection_end=g1['projection'], sphere_gap_end=g1['gap'], sphere_contact_velocity_end=g1['contact_velocity'],
                   sphere_material_slip_end=g1['slip'], sphere_azimuth_end=g1['azimuth'],
                   sphere_signed_contact_speed_end=float(g1['azimuth'] @ g1['contact_velocity']), table_material_point_end=material_end,
                   C_FT_truth_error_N=error, C_table_force_evaluation_only=tab['force'])
        return row, end


if __name__ == '__main__':
    rt.Run = SphereRun; code = rt.main(); out = Path(sys.argv[sys.argv.index('--out') + 1])
    if LIVE:
        x = LIVE[-1]; rt.save(out / 'C_QUERIES.json', x.core.queries); rt.save(out / 'C_UPDATES.json', x.core.updates)
        rt.save(out / 'C_FINAL.json', dict(state=x.core.ds.state, control_queries=len(x.core.queries), estimator_commits=len(x.core.updates),
                                           native_packets=x.core.native_packets, prediction_builds=x.prediction_builds, resolved_config=x.cfg,
                                           law=LAW, d_N_s_m=D, plant_k_N_m=PLANT_K, qp_enabled=QP_ON, speed_mm_s=SPEED))
    raise SystemExit(code)
