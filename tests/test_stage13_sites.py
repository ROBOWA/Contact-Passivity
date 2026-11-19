"""Geometry/FK/wrench-map checks only; no simulation or artificial pose input."""
from pathlib import Path

import mujoco
import numpy as np
import pytest

from kuka_table_sim.energy_state import HybridSnapshot
from kuka_table_sim.oracle_physics import HumanPort,integration_state,restore_state
from kuka_table_sim.stage13_sites import audit_catalog,BASELINE_LOCAL,BASELINE_NORMAL


@pytest.fixture(scope='module')
def saved():
    model=mujoco.MjModel.from_binary_path('results/stage11_gravity_proximal_20261119/continuous_gravity_link4/native_model.mjb')
    data=mujoco.MjData(model)
    snapshot=HybridSnapshot.load('results/stage12_planar_no_force_floor_20261119/anchor_prethird/anchor.npz')
    restore_state(model,data,snapshot.plant);mujoco.mj_kinematics(model,data);mujoco.mj_comPos(model,data)
    before=integration_state(model,data).copy();catalog=audit_catalog(model,data)
    np.testing.assert_array_equal(integration_state(model,data),before)
    return model,data,catalog


def test_baseline_exact_and_three_exposed_fixed_physical_sites(saved):
    _,_,catalog=saved;sites=catalog['sites']
    assert list(sites)==['S3','S4','S5']
    assert [s['body'] for s in sites.values()]==['link3','link4','link5']
    np.testing.assert_array_equal(sites['S4']['local_m'],BASELINE_LOCAL)
    np.testing.assert_array_equal(sites['S4']['normal_local'],BASELINE_NORMAL)
    for site in sites.values():
        assert site['visual_surface_ray_check']['passed']
        assert site['vertical_table_clearance_m']>.1
        np.testing.assert_allclose(np.mean(site['triangle_local_m'],axis=0),site['local_m'],atol=1e-12,rtol=0)
        assert site['native_collision_normal_probe']['outward_increases_signed_distance']
    for pair in catalog['pairwise_distinctness']:
        assert pair['world_distance_m']>.08 and pair['JH_frobenius_difference']>.02


def test_actual_generalized_wrench_and_power_differ_by_material_site(saved):
    model,data,catalog=saved;force=np.array([-.7,.6,0.]);torques=[]
    for site in catalog['sites'].values():
        d=mujoco.MjData(model);restore_state(model,d,integration_state(model,data))
        mujoco.mj_kinematics(model,d);mujoco.mj_comPos(model,d)
        port=HumanPort(model,site['body'],site['local_m']);point,velocity,*_=port.sample(d,force)
        np.testing.assert_array_equal(point,site['world_m'])
        port.apply(d,force,np.zeros(model.nv));torques.append(d.qfrc_applied.copy())
        np.testing.assert_allclose(d.qfrc_applied,np.asarray(site['generalized_wrench_map'])@force,atol=1e-15,rtol=0)
        assert abs(float(d.qfrc_applied@d.qvel-force@velocity))<1e-15
    for i in range(3):
        for j in range(i+1,3):assert np.linalg.norm(torques[i]-torques[j])>.02


def test_visual_and_native_collision_surfaces_are_not_conflated(saved):
    _,_,catalog=saved;s=catalog['sites']
    assert s['S3']['signed_union_distance_m']<0 and s['S4']['signed_union_distance_m']<0
    assert s['S5']['signed_union_distance_m']>0
    assert 'outside' in catalog['physical_scope']
