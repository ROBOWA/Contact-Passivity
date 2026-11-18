import copy
from dataclasses import FrozenInstanceError
import json

import numpy as np
import pytest

from kuka_table_sim.demo_hand_calibration import LinearAnchor
from kuka_table_sim.demo_hands import CompositeHand
from kuka_table_sim.spring_hand import (
    QuinticAnchor,SmoothHandAnchor,power_rate_and_torque_gradient,
)


def hand(start=1.,linear=False,body='link5',local=(0.,.04,.12)):
    anchor=(LinearAnchor(np.array([.1,.2,.3]),np.array([.01,-.02,.03]),start,.6)
        if linear else QuinticAnchor([.1,.2,.3],[.11,.18,.33],start+.1,.3))
    return SmoothHandAnchor(anchor,[40.,30.,20.],[5.,4.,3.],start=start,ramp=.1,
                            hold=.4,body=body,local=local)


@pytest.mark.parametrize('linear',[False,True])
def test_exact_supported_episode_force_and_analytic_rate_match(linear):
    original=hand(linear=linear);program=CompositeHand((original,))
    point=np.array([.09,.19,.29]);velocity=np.array([.01,.02,.03])
    for t in [.9,1.,1.04,1.1,1.3,1.53,1.6,1.7]:
        expected=original.sample(t,point,velocity);actual=program.sample(t,point,velocity)
        np.testing.assert_array_equal(actual.force,expected.force)
        for name in ('K','D','K_dot','D_dot'):
            np.testing.assert_array_equal(getattr(actual,name),getattr(expected,name))
        np.testing.assert_array_equal(program(t,point,velocity),expected.force)
        a=power_rate_and_torque_gradient(actual,velocity,np.ones(3),np.eye(3),np.ones(3))
        b=power_rate_and_torque_gradient(expected,velocity,np.ones(3),np.eye(3),np.ones(3))
        assert a['p_H']==b['p_H'] and a['dp_H_dt']==b['dp_H_dt']
        np.testing.assert_array_equal(a['gradient_tau'],b['gradient_tau'])


def test_disjoint_program_equals_sum_and_activity_is_not_force_or_power():
    first,second=hand(),hand(start=2.,linear=True)
    program=CompositeHand((second,first))
    point=np.zeros(3);velocity=np.zeros(3)
    assert program.episodes[0].start==1.
    for t in [0.,1.,1.05,1.3,first.end,1.8,2.,2.3,second.end,3.]:
        np.testing.assert_array_equal(program(t,point,velocity),first(t,point,velocity)+second(t,point,velocity))
    for t in [first.start,first.end,second.start,second.end]:
        assert program.contact_active(t) is True
        assert not np.any(program(t,point,velocity))
        assert program.sample(t,point,velocity).p_H==0.
    assert not program.contact_active(1.8)
    assert not program.contact_active(np.nextafter(second.end,np.inf))


def test_freezing_copies_inputs_and_all_parameters_and_samples_are_readonly():
    original=hand();program=CompositeHand((original,));fingerprint=program.fingerprint()
    original.K0[:]=0;original.D0[:]=0;original.local[:]=0
    original.anchor_fn.initial[:]=42
    assert program.fingerprint()==fingerprint
    e=program.episodes[0];sample=program.sample(1.2,[0,0,0],[0,0,0])
    arrays=[program.local,e.K0,e.D0,e.local,e.anchor_fn.initial,e.anchor_fn.endpoint,
        e.anchor_fn.final,sample.point,sample.point_velocity,sample.force,sample.K,sample.D,
        sample.K_dot,sample.D_dot,sample.anchor.position,sample.anchor.velocity,sample.anchor.acceleration]
    for a in arrays:
        assert not a.flags.writeable
        with pytest.raises(ValueError):a.flat[0]=0
        with pytest.raises(ValueError):a.setflags(write=True)
    with pytest.raises(FrozenInstanceError):program.body='other'
    with pytest.raises(FrozenInstanceError):e.start=0
    assert copy.deepcopy(program) is program


def test_canonical_roundtrip_and_new_revision_are_independent():
    first,second=hand(),hand(2.,True)
    a=CompositeHand((first,second));b=CompositeHand((second,first))
    assert a.fingerprint()==b.fingerprint()
    encoded=json.dumps(a.to_dict(),sort_keys=True,allow_nan=False)
    restored=CompositeHand.from_dict(json.loads(encoded))
    assert restored.to_dict()==a.to_dict() and restored.fingerprint()==a.fingerprint()
    np.testing.assert_array_equal(restored(2.3,[0,0,0],[0,0,0]),a(2.3,[0,0,0],[0,0,0]))
    revision=a.with_episode(hand(3.))
    assert len(a.episodes)==2 and len(revision.episodes)==3
    assert revision.fingerprint()!=a.fingerprint()
    record=a.to_dict();record['episodes'][0]['K'][0][0]=42
    assert CompositeHand.from_dict(record).fingerprint()!=a.fingerprint()


def test_overlap_mixed_points_and_arbitrary_callbacks_are_rejected():
    with pytest.raises(ValueError,match='overlapping'):
        CompositeHand((hand(),hand(1.5)))
    with pytest.raises(ValueError,match='same body'):
        CompositeHand((hand(),hand(2.,body='link4')))
    with pytest.raises(ValueError,match='same body'):
        CompositeHand((hand(),hand(2.,local=(0.,.04,.13))))
    bad=SmoothHandAnchor(lambda t:([0,0,0],[0,0,0],[0,0,0]))
    with pytest.raises(TypeError,match='exact QuinticAnchor'):
        CompositeHand((bad,))
    class Unsupported(QuinticAnchor):pass
    bad=SmoothHandAnchor(Unsupported([0,0,0],[1,0,0]))
    with pytest.raises(TypeError):CompositeHand((bad,))


def test_touching_zero_force_endpoints_are_unambiguous():
    first=hand();second=hand(first.end)
    p=CompositeHand((first,second))
    assert p.contact_active(first.end)
    assert not np.any(p(first.end,np.zeros(3),np.zeros(3)))


@pytest.mark.parametrize('change',[
    lambda d:d.update(schema='unknown'),
    lambda d:d.update(callback='forbidden'),
    lambda d:d['episodes'][0]['anchor'].update(kind='callback'),
    lambda d:d['episodes'][0].update(unknown=True),
    lambda d:d['episodes'][0]['anchor'].update(initial=[float('nan'),0.,0.]),
])
def test_structured_reconstruction_rejects_unknown_or_nonfinite_payloads(change):
    d=CompositeHand((hand(),)).to_dict();change(d)
    with pytest.raises((ValueError,TypeError)):CompositeHand.from_dict(d)


def test_empty_program_is_an_explicit_inactive_known_point():
    p=CompositeHand(())
    assert p.body=='link5' and not p.contact_active(0.)
    sample=p.sample(0.,[1,2,3],[.1,.2,.3])
    assert sample.branch=='inactive' and sample.p_H==0
    assert not np.any(sample.K) and not np.any(sample.D) and not np.any(sample.force)
    assert CompositeHand.from_dict(p.to_dict()).fingerprint()==p.fingerprint()
