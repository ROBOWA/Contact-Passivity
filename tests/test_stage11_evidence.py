"""Independent signed-coordinate and same-step shadow arithmetic contracts."""
import numpy as np
import pytest
from kuka_table_sim.stage11_evidence import reaccount


def test_opposite_conservative_changes_are_signed_and_telescoping():
    r=reaccount([.1,.1],[.4,-.4],initial_J=3.,cap_J=None)
    np.testing.assert_allclose(r['bank_end_J'],[3.3,2.8],atol=1e-15)
    assert max(abs(r['closure_error_J']))<1e-15
    assert r['residual_work_J'].sum()==pytest.approx(.2)


def test_work_and_gravity_settle_together_before_cap():
    r=reaccount([.6],[.5],initial_J=1.,cap_J=1.)
    assert r['bank_end_J'][0]==pytest.approx(.9)
    assert r['spill_J'][0]==0.  # do not cap the gravity leg separately
    r=reaccount([-.6],[-.5],initial_J=1.,cap_J=1.)
    assert r['bank_end_J'][0]==1.
    assert r['spill_J'][0]==pytest.approx(.1)


def test_payment_is_atomic_before_step_and_lower_floor_is_never_clipped():
    r=reaccount([.4],[.1],initial_J=.5,cap_J=1.,paid_at_start_J=[.3])
    assert r['bank_start_J'][0]==pytest.approx(.2)
    assert r['bank_end_J'][0]==pytest.approx(-.1)
    assert r['floor_violated']
    assert r['closure_error_J'][0]==pytest.approx(0,abs=1e-15)


def test_cap_history_is_required_for_recoordinate_identity():
    wa=np.array([-2.,1.]);du=np.array([-1.5,1.5])
    old=reaccount(wa,np.zeros(2),initial_J=3.,cap_J=4.)
    new=reaccount(wa,du,initial_J=3.,cap_J=4.)
    mapped=old['bank_end_J']+np.cumsum(du)+np.cumsum(old['spill_J'])-np.cumsum(new['spill_J'])
    np.testing.assert_allclose(new['bank_end_J'],mapped,atol=1e-15)
    assert not np.array_equal(new['bank_end_J'],old['bank_end_J']+np.cumsum(du))


def test_rejects_unaligned_and_nonfinite_work():
    with pytest.raises(ValueError):reaccount([1.,2.],[0.])
    with pytest.raises(ValueError):reaccount([np.nan],[0.])
