import hashlib

import numpy as np
import pytest

from kuka_table_sim.circular_reference import CircleConfig, circle_phase, circular_offset, make_circular_sim
from kuka_table_sim.scenarios import make_force_sim


def test_circular_reference_geometry_and_derivatives():
    c=CircleConfig()
    for t in [.0,.1,.5,.999,1.,2.,6.5,12.5]:
        p,v,a=circular_offset(t,c)
        assert np.linalg.norm(p+np.array([c.radius_m,0,0]))==pytest.approx(c.radius_m,abs=1e-14)
        assert p[2]==v[2]==a[2]==0
        if t>.001 and abs(t-1)>.001:
            eps=1e-5
            pm,vm,_=circular_offset(t-eps,c);pp,vp,_=circular_offset(t+eps,c)
            np.testing.assert_allclose((pp-pm)/(2*eps),v,atol=2e-10)
            np.testing.assert_allclose((vp-vm)/(2*eps),a,atol=3e-9)
    np.testing.assert_allclose(circular_offset(0,c),np.zeros((3,3)),atol=1e-15)
    left=circle_phase(1-1e-8,c);right=circle_phase(1+1e-8,c)
    np.testing.assert_allclose(left,right,atol=3e-8)
    phase,w,a=circle_phase(4,c)
    assert w==pytest.approx(2*np.pi/6);assert a==0


def test_circle_initial_point_and_force_envelope():
    s=make_circular_sim(record=False)
    c=s.controller
    assert c.circle_start is None
    p,v,a=c._tangential_reference(0)
    np.testing.assert_array_equal(p,np.zeros(3))
    assert c._force_desired(0)==0
    # Independent task envelope is safely within the actual tabletop footprint.
    for t in np.linspace(0,20,101):
        offset,*_=circular_offset(t,c.circle)
        point=c.x_ref+offset
        assert .35<point[0]<.95 and -.4<point[1]<.4


def test_circle_rejects_nonpositive_normal_reference_envelope():
    with pytest.raises(ValueError,match='positive normal target'):
        make_circular_sim(circle=CircleConfig(force_amplitude_N=10),record=False)


def test_extracted_hooks_preserve_frozen_stage1_legacy_trajectory():
    s=make_force_sim(record=False);digest=hashlib.sha256()
    for _ in range(s.steps_for(36.)):
        s.step()
        for val in (s.data.qpos,s.data.qvel,s.data.ctrl):digest.update(val.tobytes())
    assert digest.hexdigest()=='bae91549bcfdaa37d824f642d782686e959b8160d7800cbd94f7fd1dc60d6e04'
