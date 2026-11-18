import numpy as np
import pytest

from kuka_table_sim.stage5_reconstruct import history_computes_nominal,known_theta_schedule


def test_causal_history_freezes_compute_in_brake_yield_pending():
    assert history_computes_nominal({'mode':'Track'})
    assert history_computes_nominal({'mode':'Recover'})
    assert not history_computes_nominal({'mode':'Track','pending_command':True})
    for mode in ['Brake','Yield','TerminalYield']:
        assert not history_computes_nominal({'mode':mode})
    with pytest.raises(ValueError):history_computes_nominal({'mode':'unknown'})


def test_same_entry_theta_is_not_advanced_twice_and_missing_packet_stops_probe():
    theta=np.array([.1,.001]);raw=np.array([.2,.002]);gamma=np.array([5.,.1])
    schedule=known_theta_schedule(theta,raw,gamma,63.210,3,63.213)
    np.testing.assert_array_equal(schedule[0],theta)
    np.testing.assert_allclose(schedule[1],[.105,.0011],atol=1e-16)
    np.testing.assert_allclose(schedule[2],[.110,.0012],atol=1e-16)
    np.testing.assert_array_equal(theta,[.1,.001])
    with pytest.raises(ValueError,match='missing reserve packet'):
        known_theta_schedule(theta,raw,gamma,63.210,4,63.213)
