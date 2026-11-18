import numpy as np
import pytest

from kuka_table_sim.demo_hand_calibration import INTENSITIES,LinearAnchor
from kuka_table_sim.spring_hand import SmoothHandAnchor


@pytest.mark.parametrize('intensity',list(INTENSITIES))
def test_prescribed_following_anchor_opposes_matching_point_motion(intensity):
    point=np.array([.1,.2,.3]);velocity=np.array([.01,0.,0.]);offset=.01
    anchor=LinearAnchor(point-[offset,0.,0.],velocity,2.,.6)
    K,D=INTENSITIES[intensity]
    hand=SmoothHandAnchor(anchor,K,D,start=2.,ramp=.1,hold=.4)
    t=2.2;position=point+(t-2.)*velocity
    sample=hand.sample(t,position,velocity)
    np.testing.assert_allclose(sample.force,[-K*offset,0.,0.],atol=1e-15)
    assert sample.p_H==pytest.approx(K*offset*.01)
    assert hand.sample(2.,point,velocity).activity==0.
    assert hand.sample(hand.end,position,velocity).activity==0.
    np.testing.assert_allclose(anchor.final,anchor.initial+.6*velocity)
