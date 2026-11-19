"""Display uses the complete admitted known contact program, not zero power."""
import json
from types import SimpleNamespace

from kuka_table_sim.stage9_visuals import current_round_state


def fake_run(tmp_path):
    (tmp_path/'inputs.json').write_text(json.dumps([dict(name='strong',time_s=1.,end_s=2.)]))
    (tmp_path/'entry_Yield.json').write_text(json.dumps(dict(actual_program=dict(episodes=[dict(start=2.5,ramp=.15,hold=.45)]))))
    return SimpleNamespace(root=tmp_path,start=0.,tick=lambda _: {})


def test_secondary_known_contact_resets_displayed_dwell_without_force_inference(tmp_path):
    run=fake_run(tmp_path)
    assert current_round_state(run,2.6)['quiet_s']==0.
    # Inclusive scheduled window ends3.25; independent sample clears.25ms later.
    assert abs(current_round_state(run,3.35)['quiet_s']-.09975)<1e-12


def test_runtime_actual_dwell_takes_precedence_over_input_timestamp_summary(tmp_path):
    run=fake_run(tmp_path);run.tick=lambda _:dict(no_contact_duration_s=.12)
    assert current_round_state(run,3.35)['quiet_s']==.12


def test_paid_total_does_not_show_future_payments(tmp_path):
    run=fake_run(tmp_path)
    (tmp_path/'transfers.json').write_text(json.dumps([dict(time_s=2.4,delta_J=.00003),dict(time_s=4.,delta_J=.00003)]))
    s=current_round_state(run,3.35)
    assert s['payments']==1 and s['paid_J']==.00003
