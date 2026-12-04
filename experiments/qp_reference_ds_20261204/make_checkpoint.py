"""Established-contact checkpoint at 3.5 s for any (law, D, plant stiffness), in SPHERE_INITIAL schema.

Runs the frozen C common-clock loop (sphere_common_hz.run_case, ours branch) cold from the shared
initial state for 3500 native steps, then commits the 3500th packet exactly as reconstruct.py does.
For law=measured, D=400, k=38000 the result must equal the archived SPHERE_INITIAL.json.

    python make_checkpoint.py --law reference --d 150 --plant-k 38000 --out ckpt.json
"""
import argparse, copy, json, hashlib
from pathlib import Path
import numpy as np
import mujoco
from frozen_c import HERE, CONFIG, sw, clock
from laws import make_ds

MODEL_K = 38000.


def configs(d, plant_k):
    base = copy.deepcopy(CONFIG)
    base.update(d_normal_Ns_m=float(d), d_tangent_Ns_m=float(d))
    plant = copy.deepcopy(base); plant['km_N_m'] = float(plant_k)
    ctrl = copy.deepcopy(base); ctrl['km_N_m'] = MODEL_K
    return base, plant, ctrl


def build(law, d, plant_k, ticks=3500):
    base, pc, c = configs(d, plant_k)
    common = json.loads((HERE / 'COMMON_INITIAL.json').read_text())
    h = .001; N = round(base['duration_s'] / h)
    m, dd, arm, home = sw.fresh_robot(c, np.array(common['q'])); plant = sw.SpherePlant(m, pc); sensor = sw.FTSensor(m)
    ctl = make_ds(law, c)
    noise = np.random.Generator(np.random.PCG64(c['noise_seed'])).normal(size=(N, 3)) * c['noise_sigma_N']
    previous = dd.qfrc_bias.copy(); measured = np.zeros(3); packet_g = None; held = None; amp = slew = False
    last = {}
    for k in range(ticks + 1):
        mujoco.mj_forward(m, dd); g = plant.geometry(dd); Fn, F = plant.sample(g)
        if k == ticks:
            ctl.n = packet_g['normal'].copy()
            ctl.commit({**packet_g, 'tick': ctl.state['tick'], 'measured_force': measured.copy(), 'valid': True}, held,
                       intervened=amp or slew)
            gq = dict(g); gq.update(tick=ctl.state['tick'], measured_force=measured.copy(), valid=True)
            f = ctl.query(gq); o = sw.orientation_reference(g['rotation'], g['normal'], g['gap'], c)
            tau, _ = sw.torque(m, dd, g, f['Fparallel'], f['Fn_inward'], o['qd'], c, home)
            return dict(
                schema='A-C-actual-sphere-loaded-checkpoint-v1', generator='make_checkpoint.py cold C loop',
                law=law, d_N_s_m=float(d), plant_k_N_m=float(plant_k), model_k_N_m=MODEL_K,
                source_time_s=ticks / 1000., source_native_prefix=ticks, source_estimator_commits=ticks // 2,
                q=dd.qpos.copy(), v=dd.qvel.copy(), previous_actual=last['actual'], core=copy.deepcopy(ctl.state),
                delta_c_rate=getattr(ctl, 'delta_c_rate', None), last_measured_force=measured.copy(),
                measurement_time_s=-.001, availability_time_s=0., noise_next_source_index=ticks, source_Fn_N=Fn,
                home=home, geometry=g, expected_field=f, expected_raw_nominal=tau,
                initial_account_policy='new A mission accounts assigned once; no inherited human work or inter-run resets')
        o = sw.orientation_reference(g['rotation'], g['normal'], g['gap'], c)
        if k % 2 == 0:
            if packet_g is not None:
                ctl.n = packet_g['normal'].copy()
                ctl.commit({**packet_g, 'tick': ctl.state['tick'], 'measured_force': measured.copy(), 'valid': True}, held,
                           intervened=amp or slew)
            g.update(tick=k // 2, measured_force=measured.copy(), valid=k > 0)
            held = ctl.query(g); qd = o['qd'].copy()
            raw, _ = sw.torque(m, dd, g, held['Fparallel'], held['Fn_inward'], qd, c, home)
            command, amp, slew = clock.limit_at_control(raw, previous, arm.torque_limit, c['slew_Nm_s'], .002)
            previous = command.copy()
        plant.apply(dd, g, F); dd.ctrl[:] = command
        mujoco.mj_step(m, dd)
        measured = sensor.sample(dd, k * h).corrected.copy() + noise[k]
        packet_g = g; last['actual'] = dd.qfrc_actuator.copy()


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--law', choices=['measured', 'reference'], required=True)
    ap.add_argument('--d', type=float, required=True); ap.add_argument('--plant-k', type=float, required=True)
    ap.add_argument('--out', type=Path, required=True); a = ap.parse_args()
    cp = build(a.law, a.d, a.plant_k)
    sw.rt.write(a.out, cp)
    print('CHECKPOINT', a.out.name, 'Fn', round(float(cp['source_Fn_N']), 4), 'contact', cp['core']['contact'],
          'beta', round(cp['core']['beta'], 4))


if __name__ == '__main__':
    main()
