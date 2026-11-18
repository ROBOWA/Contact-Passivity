"""Recovery-boundary fixture must retain contact activity at a zero-force onset."""
import json
import numpy as np
from kuka_table_sim.stage3_supervised_study import prepare_entry
from kuka_table_sim.demo_hands import CompositeHand
from kuka_table_sim import stage5_recovery_boundary as boundary


def test_restored_seed_observes_new_contact_at_current_zero_force_onset(tmp_path,monkeypatch):
    sim,entry,*_=prepare_entry()
    seeds=tmp_path/'seeds';accepted=tmp_path/'source';seeds.mkdir();accepted.mkdir()
    now=float(sim.data.time)
    entry.save(seeds/'snapshot_probe.npz',B_H=.0042,E_min=1.,E_cap=4.,H_cap=.006)
    (seeds/'snapshot_probe.json').write_text(json.dumps(dict(E_c_J=4.,B_H_J=.0042,actual_time_s=now)))
    (seeds/'global_hand_program.json').write_text(json.dumps(CompositeHand(()).to_dict()))
    np.savez(accepted/'physical_log.npz',t=np.array([now-.001,now]))
    (accepted/'transfers.json').write_text('[]')
    monkeypatch.setattr(boundary,'SEEDS',seeds);monkeypatch.setattr(boundary,'ACCEPTED',accepted)
    restored,hand,_=boundary.load_seed('probe',extra=boundary.incoming)
    contact=restored.power_observer.sample_contact(now)
    # Smooth force is exactly zero at onset, but activity is independently true.
    assert hand.contact_active(now) and contact.contact_active
    assert not contact.dwell_ready and contact.no_contact_duration_s==0
    np.testing.assert_array_equal(restored.data.qpos,sim.data.qpos)
    np.testing.assert_array_equal(restored.data.qvel,sim.data.qvel)
    assert restored.power_observer.ledger.state.B_H==.0042
