import numpy as np

from kuka_table_sim.stage10_enhanced_audit import _force


def episode(kind='linear'):
    return dict(start=1.,ramp=.2,hold=.4,K=np.eye(3).tolist(),D=(2*np.eye(3)).tolist(),
                anchor=dict(kind=kind,initial=[1.,0.,0.],endpoint=[.3,0.,0.],start=1.,duration=.4))


def test_independent_force_exact_inactivity_and_continuous_ramp():
    e=episode();zero=np.zeros(3)
    for t in (.99,1.,1.8,2.):
        np.testing.assert_array_equal(_force([e],t,zero,zero),zero)
    assert 0.<np.linalg.norm(_force([e],1.1,zero,zero))<np.linalg.norm(_force([e],1.2,zero,zero))


def test_independent_linear_anchor_velocity_has_physical_damping_sign():
    e=episode();point=np.array([.2,0,0]);velocity=np.array([.1,0,0])
    actual=_force([e],1.3,point,velocity)
    expected=np.array([1.+.3*.3-.2+2.*(.3-.1),0.,0.])
    np.testing.assert_allclose(actual,expected,atol=1e-15,rtol=0.)


def test_independent_quintic_anchor_midpoint_position_and_velocity():
    e=episode('quintic');point=np.zeros(3);velocity=np.zeros(3)
    # midpoint: position=.65, derivative=(.3-1)*1.875/.4
    expected=np.array([.65+2.*(-.7*1.875/.4),0.,0.])
    np.testing.assert_allclose(_force([e],1.2,point,velocity),expected,atol=5e-15,rtol=0.)
