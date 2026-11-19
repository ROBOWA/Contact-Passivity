"""Native kinematics/surface provenance and immutable known-link input tests."""
from dataclasses import asdict
from types import SimpleNamespace
import mujoco
import numpy as np
import pytest
from kuka_table_sim.scene import load_model,TimingConfig
from kuka_table_sim.oracle_physics import integration_state,HumanPort
from kuka_table_sim.stage10_enhanced import EnhancedConfig
from kuka_table_sim.stage11_proximal import audit_geometry,make_episode,point_kinematics,task_nullspace
from kuka_table_sim.demo_hands import CompositeHand

@pytest.fixture(scope='module')
def mechanical():
    m=load_model();d=mujoco.MjData(m)
    d.qpos[:]=[-.05,.39,.12,-2.0,-.068,.75,.11]
    d.qvel[:]=[.01,-.02,.015,.01,.02,-.01,.005]
    mujoco.mj_kinematics(m,d);mujoco.mj_comPos(m,d)
    report=audit_geometry(m,d,2.92587)
    return m,d,report

def test_immediate_parent_and_real_full_task_nullspace(mechanical):
    m,d,r=mechanical
    assert m.body(m.body_parentid[m.body('link5').id]).name=='link4'
    J,N,info=task_nullspace(m,d)
    assert info['rank']==6 and info['nullity']==1
    assert np.max(abs(J@N))<1e-12
    assert all(x['JH_N_norm_m_per_rad']>r['original']['JH_N_norm_m_per_rad'] for x in r['candidates'])

def test_selected_points_are_exposed_triangle_centroids_not_arbitrary_offsets(mechanical):
    m,d,r=mechanical
    assert len(r['candidates'])==4
    for c in r['candidates']:
        assert c['body']=='link4' and c['visual_surface_ray_check']['passed']
        np.testing.assert_allclose(c['local_m'],np.mean(c['triangle_local_m'],axis=0),atol=1e-14)
        assert -.008<=c['signed_union_distance_m']<=0
        assert c['point_to_native_table_box_signed_distance_m']>0
        mobility=np.array(c['ideal_null_mobility_world_m_s2_per_N'])
        assert np.linalg.eigvalsh(mobility).min()>-1e-12

def test_same_material_point_world_velocity_matches_finite_kinematics(mechanical):
    m,d,r=mechanical;c=r['candidates'][0];p=np.array(c['local_m']);eps=1e-6
    positions=[]
    for sign in (-1,1):
        dd=mujoco.MjData(m);dd.qpos[:]=d.qpos+sign*eps*d.qvel
        mujoco.mj_kinematics(m,dd);mujoco.mj_comPos(m,dd)
        positions.append(HumanPort(m,'link4',p).sample(dd,np.zeros(3))[0])
    np.testing.assert_allclose((positions[1]-positions[0])/(2*eps),c['velocity_world_m_s'],rtol=1e-6,atol=1e-9)

def test_episode_factory_is_transactional_inward_and_point_bound(mechanical):
    m,d,r=mechanical;c=r['candidates'][0]
    sim=SimpleNamespace(model=m,data=d,timing=TimingConfig(),controller=SimpleNamespace(circle_phase=2.92587,circle=SimpleNamespace(orientation_rad=0.)))
    cfg=SimpleNamespace(**(asdict(EnhancedConfig())|dict(human_body='link4',human_local=tuple(c['local_m']),human_surface_normal_local=tuple(c['normal_local']),medium_direction_policy='null_inward',medium_opposition_fraction=.1)))
    old=integration_state(m,d).copy();hand,record=make_episode(sim,'medium',cfg)
    np.testing.assert_array_equal(old,integration_state(m,d))
    assert hand.body=='link4';np.testing.assert_array_equal(hand.local,c['local_m'])
    assert np.dot(record['initial_offset_direction_world'],c['outward_normal_world'])<0
    assert record['time_s']>record['installed_s']
    program=CompositeHand((),body='link4',local=tuple(c['local_m'])).with_episode(hand)
    assert program.contact_active(hand.start)
    np.testing.assert_array_equal(program(hand.start,record['point'],record['velocity']),0.)

@pytest.mark.parametrize('name',['weak','strong'])
def test_all_rounds_remap_to_identical_declared_material_point(mechanical,name):
    m,d,r=mechanical;c=r['candidates'][1]
    sim=SimpleNamespace(model=m,data=d,timing=TimingConfig(),controller=SimpleNamespace(circle_phase=2.92587,circle=SimpleNamespace(orientation_rad=0.)))
    cfg=SimpleNamespace(**(asdict(EnhancedConfig())|dict(human_body='link4',human_local=tuple(c['local_m']),human_surface_normal_local=tuple(c['normal_local']))))
    hand,record=make_episode(sim,name,cfg)
    assert hand.body=='link4';np.testing.assert_array_equal(hand.local,c['local_m'])
    assert record['name']==name

def test_fixed_world_direction_option_supports_cross_link_input_comparison(mechanical):
    m,d,r=mechanical;c=r['candidates'][0];world=np.array([.2,.9,.1]);world/=np.linalg.norm(world)
    sim=SimpleNamespace(model=m,data=d,timing=TimingConfig(),controller=SimpleNamespace(circle_phase=2.92587,circle=SimpleNamespace(orientation_rad=0.)))
    cfg=SimpleNamespace(**(asdict(EnhancedConfig())|dict(human_body='link4',human_local=tuple(c['local_m']),human_surface_normal_local=tuple(c['normal_local']),medium_direction_policy='world',medium_direction_world=tuple(world))))
    hand,record=make_episode(sim,'medium',cfg)
    np.testing.assert_allclose(record['initial_offset_direction_world'],world,atol=1e-14)
    np.testing.assert_allclose(record['anchor_offset_world_m']/np.linalg.norm(record['anchor_offset_world_m']),world,atol=1e-14)

def test_optional_retreat_uses_supported_exact_quintic_without_modifying_plant(mechanical):
    m,d,r=mechanical;c=r['candidates'][0]
    sim=SimpleNamespace(model=m,data=d,timing=TimingConfig(),controller=SimpleNamespace(circle_phase=2.92587,circle=SimpleNamespace(orientation_rad=0.)))
    cfg=SimpleNamespace(**(asdict(EnhancedConfig())|dict(human_body='link4',human_local=tuple(c['local_m']),human_surface_normal_local=tuple(c['normal_local']),medium_direction_policy='null_inward',medium_anchor_retreat_m=.008)))
    before=integration_state(m,d).copy();hand,record=make_episode(sim,'medium',cfg)
    expected=np.array(record['anchor'])+record['anchor_follow_fraction']*np.array(record['velocity'])*record['anchor_duration_s']-.008*np.array(record['initial_offset_direction_world'])
    np.testing.assert_allclose(hand.anchor_fn.final,expected,atol=1e-14)
    assert record['anchor_kind']=='quintic' and record['anchor_retreat_m']==.008
    for time in (hand.start,hand.end):
        state=hand.anchor_fn(time)
        np.testing.assert_allclose(state.velocity,0.,atol=1e-14)
        np.testing.assert_allclose(state.acceleration,0.,atol=1e-14)
        # The accepted window's differently grouped endpoint arithmetic can
        # leave ~1e-45N at its inclusive end; no force/ledger is edited.
        np.testing.assert_allclose(hand(time,record['point'],record['velocity']),0.,atol=1e-40)
    np.testing.assert_array_equal(before,integration_state(m,d))
