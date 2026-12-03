"""Pure checks of the user-corrected baseline. No model/integration calls."""
import copy
import json
import numpy as np
import pytest
from kuka_table_sim import contact_gated_comparison as m

C=json.loads(m.BASE_CONFIG.read_text());SPEC=json.loads(m.SPEC_PATH.read_text())


@pytest.fixture(autouse=True)
def forbid_robot_and_other_controllers(monkeypatch):
    def forbidden(*a,**k):raise AssertionError('pure test entered other controller/model')
    monkeypatch.setattr(m,'BASE_INITIAL',forbidden)
    monkeypatch.setattr(m.runtime,'initial',forbidden)
    monkeypatch.setattr(m.previous.LegacyOpenLoop,'query',forbidden)
    monkeypatch.setattr(m.previous.GainDS,'query',forbidden)


def g(s=0.,vz=0.):
    return dict(tick=0,x=np.array([.63,0.,.159+s]),v=np.array([0.,.008,vz]),
                delta=-s,delta_dot=-vz,measured_force=np.array([0.,0.,10.]),valid=True)


@pytest.mark.parametrize('s,expected',[(-.001,1.),(-0.,1.),(0.,1.),(1e-20,0.),(.008,0.)])
def test_exact_geometric_predicate_bias_and_zero_in_air(s,expected):
    f=m.ContactGatedDS(C,SPEC).query(g(s))
    assert f['a_c']==expected and f['normal_bias_in_m_s']==expected*.025
    if expected:
        assert f['normal_geo_in_m_s']==0. and f['v_delta']==.025
    else:assert f['normal_bias_in_m_s']==0.


def test_no_depth_spring_or_double_injection():
    d=m.ContactGatedDS(C,SPEC)
    for s in [-1e-8,-.0001,-.001]:
        f=d.query(g(s));assert f['Fn_inward']==10.
        assert f['preload_ff']==f['model_ff']==0. and np.array_equal(f['Fff'],np.zeros(3))


def test_normal_damping_and_complete_velocity_torque_wrench_equivalence():
    d=m.ContactGatedDS(C,SPEC);z=g(-.0002,.002);f=d.query(z)
    assert f['Fn_inward']==pytest.approx(10.-400.*z['delta_dot'])
    np.testing.assert_allclose(400.*(f['v_cmd']-z['v']),f['Fparallel']-d.n*f['Fn_inward'],atol=2e-14)


def test_bias_not_clipped_by_normal_geometry_speed_limit():
    spec=copy.deepcopy(SPEC);spec['geometry_normal_limit_m_s']=.001
    d=m.ContactGatedDS(C,spec)
    assert d.query(g(.008))['v_delta']<=.001
    assert d.query(g(-.0002))['v_delta']==.025


def test_query_pure_idempotent_and_does_not_read_force_or_model():
    d=m.ContactGatedDS(C,SPEC);state=copy.deepcopy(d.state);z=g(-.0002);a=d.query(z)
    z.update(Fn_true=1e9,measured_force=np.array([np.nan,np.inf,-np.inf]))
    b=d.query(z);assert d.state==state
    for key in ['v_cmd','Fn_inward','Fparallel','a_c','normal_bias_in_m_s']:
        np.testing.assert_array_equal(a[key],b[key])
    d.cfg.update(km_N_m=1e30,cm_Ns_m=1e30)
    for key in ['v_cmd','Fn_inward','Fparallel']:
        np.testing.assert_array_equal(a[key],d.query(z)[key])


def test_no_numeric_cos_pi_over_two_floor_and_asymptotic_rate():
    psi,v,ac,bias,_=m.geometric_terms(0.,SPEC)
    assert (psi,v,ac,bias)==(1.,0.,1.,.025)
    expected=.003*np.pi/(2*.004)
    _,v,ac,bias,_=m.geometric_terms(1e-15,SPEC)
    assert v/1e-15==pytest.approx(expected,rel=1e-12) and ac==0 and bias==0
