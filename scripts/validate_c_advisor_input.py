"""Algebraic staged-hand preflight; no dynamics, controller solve or dispatch."""
import argparse
import hashlib
import json
from pathlib import Path
import numpy as np
import mujoco
from scripts import run_c_advisor_v2 as old
from scripts import run_c_advisor_v3 as new


def sha(path):
    return hashlib.sha256(Path(path).read_bytes()).hexdigest()


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--out', type=Path, required=True)
    args = parser.parse_args()
    args.out.mkdir(parents=True, exist_ok=False)
    recipe = json.loads((new.OUT/'recipes/continuous_candidate_w1g10_D30.json').read_text())
    cfg = new.configure(recipe, args.out)
    sim, _ = new.initializer(args.out)(cfg)
    checks = {}
    for spec in recipe['pushes']:
        a, _ = old.episode_factory(recipe)(sim, spec['name'], cfg)
        b, _ = new.episode_factory(recipe)(sim, spec['name'], cfg)
        checks['default_' + spec['name'] + '_exact_hand_program'] = (
            new.CompositeHand((a,)).to_dict() == new.CompositeHand((b,)).to_dict())
    pulse = dict(recipe['pushes'][-1], ramp_s=.3, hold_s=3.,
                 anchor_start_offset_s=2.5, anchor_duration_s=.1,
                 anchor_displacement_world=(np.array(recipe['pushes'][-1]['direction_world'])*.006).tolist())
    staged = dict(recipe, pushes=[pulse])
    hand, record = new.episode_factory(staged)(sim, 'strong', cfg)
    frozen = new.CompositeHand((hand,))
    restored = new.CompositeHand.from_dict(frozen.to_dict())
    data = mujoco.MjData(sim.model)
    new.restore_state(sim.model, data, new.integration_state(sim.model, sim.data))
    mujoco.mj_kinematics(sim.model, data)
    mujoco.mj_comPos(sim.model, data)
    point, velocity, *_ = new.HumanPort(sim.model,cfg.human_body,cfg.human_local).sample(data,np.zeros(3))
    start = hand.anchor_fn.start
    end = start + hand.anchor_fn.duration
    times = [hand.start-.001, hand.start, start-1e-6, start, start+1e-6,
             start+.05, end-1e-6, end, end+1e-6, hand.end, hand.end+.001]
    samples = []
    for t in times:
        expected = hand(t, point, velocity)
        force = frozen(t, point, velocity)
        assert np.array_equal(expected, force)
        assert np.array_equal(force, restored(t, point, velocity))
        samples.append(dict(time_s=t, force_world_N=force.tolist(),
                            anchor_velocity_world_m_s=hand.anchor_fn(t).velocity.tolist()))
    passive = -hand.D0 @ velocity
    checks['pulse_starts_after_hand_ramp'] = start > hand.start + hand.ramp
    checks['pulse_ends_before_hand_release'] = end < hand.end - hand.ramp
    checks['same_passive_force_before_after_pulse'] = (
        np.array_equal(frozen(start,point,velocity), passive)
        and np.array_equal(frozen(end,point,velocity), passive))
    checks['finite_window_force_zero_outside'] = (
        np.array_equal(frozen(hand.start-.001,point,velocity),np.zeros(3))
        and np.array_equal(frozen(hand.end+.001,point,velocity),np.zeros(3)))
    peak_speed = float(np.linalg.norm(hand.anchor_fn(start+.05).velocity))
    checks['quintic_peak_speed_matches_analytic'] = abs(peak_speed-1.875*.006/.1)<1e-12
    report = dict(status='PASS' if all(checks.values()) else 'FAIL', scope=__doc__, checks=checks,
        pulse_input=record, force_samples=samples, anchor_peak_speed_m_s=peak_speed,
        conceptual_force_slope_continuity='Quintic position is C2; D*anchor velocity is C1 at both pulse endpoints; original smooth hand window unchanged',
        hashes={str(p):sha(p) for p in [Path(__file__),Path(old.__file__),Path(new.__file__),new.OUT/'SOURCE.json']})
    (args.out/'VALIDATION.json').write_text(json.dumps(report,indent=2,default=new.finite)+'\n')
    assert all(checks.values()),checks
    print(json.dumps(dict(status='PASS',checks=len(checks),peak_anchor_speed_m_s=peak_speed)))


if __name__=='__main__':
    main()
