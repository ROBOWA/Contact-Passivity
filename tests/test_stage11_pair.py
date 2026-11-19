"""Reject unpaired state/site/mode/manager provenance before pose comparison."""
from dataclasses import asdict
from pathlib import Path
import json
import mujoco
import numpy as np
import pytest
from kuka_table_sim.scene import load_model
from kuka_table_sim.stage11_study import GravityProximalConfig
from kuka_table_sim.stage11_pair import validate_start,longest,sha,kinematics

def write(path,value):path.write_text(json.dumps(value))

@pytest.fixture
def pair(tmp_path):
    model=load_model();paths=[];cfg=asdict(GravityProximalConfig())
    first=dict(t_s=1.,mode='Track',raw_theta_J=[.02,.00115],theta_qp_J=[.02,.00115],
        reserves_J=[.005,0.],reserve_order=0,reserve_age_s=0.,actual_balances_J=[3.,.008],
        qp_activation=True,shaping_update='activation_init',pending_command=False)
    for name in ('actual','shadow'):
        p=tmp_path/name;p.mkdir();paths.append(p)
        np.savez_compressed(p/'initial.npz',plant=np.arange(12.),controller_blob=np.array([1,2,3],np.uint8),
            energy=4.,previous=np.zeros(7),base_qfrc=np.zeros(7),n_steps=0,n_updates=0,B_H=.008)
        mujoco.mj_saveModel(model,str(p/'native_model.mjb'),None)
        write(p/'native_model.json',dict(sha256=sha(p/'native_model.mjb')))
        write(p/'config.json',dict(config=cfg,circle=dict(radius_m=.1,period_s=30.,orientation_rad=0.),reference_origin_m=[.6,0,.3]))
        write(p/'human_contact_site.json',dict(body='link4',local_m=cfg['human_local'],surface_normal_local=cfg['human_surface_normal_local']))
        write(p/'ticks.json',[first]);write(p/'controlled_entry.json',dict(scope='fresh component manager/contact timer',metadata=dict(anchor='same actual source',new_declared_available_E_J=3.)))
    return paths

def mutate(path,fn):
    r=json.loads(path.read_text());fn(r);write(path,r)

def test_all_initial_arrays_and_fresh_manager_are_identical(pair):
    proof=validate_start(*pair)
    assert proof['same_augmented_start'] and all(proof['initial_array_byte_equal'].values())
    assert all(proof['initial_manager_equal'].values())

def test_different_initial_controller_or_bank_cannot_get_shadow_proof(pair):
    p=pair[1]/'initial.npz'
    with np.load(p) as z:values={k:z[k] for k in z.files}
    values['energy']=float(values['energy'])+1e-12;np.savez_compressed(p,**values)
    with pytest.raises(ValueError,match='bytes differ'):validate_start(*pair)

def test_same_world_pose_but_different_material_point_is_rejected(pair):
    mutate(pair[1]/'human_contact_site.json',lambda r:r.update(body='link5'))
    with pytest.raises(ValueError,match='identical body/local'):validate_start(*pair)

def test_same_physical_model_but_other_ledger_mode_is_rejected(pair):
    mutate(pair[1]/'config.json',lambda r:r['config'].update(controller_accounting='actuator_work'))
    with pytest.raises(ValueError,match='gravity-settled'):validate_start(*pair)

def test_raw_guard_difference_rejected_even_when_shaped_threshold_equal(pair):
    mutate(pair[1]/'ticks.json',lambda r:r[0].update(raw_theta_J=[.021,.00115]))
    with pytest.raises(ValueError,match='manager'):validate_start(*pair)

def test_missing_initial_dwell_or_coefficients_not_treated_as_equal(pair):
    mutate(pair[1]/'config.json',lambda r:r['config'].pop('no_contact_dwell_s'))
    with pytest.raises(ValueError,match='provenance is missing'):validate_start(*pair)

def test_contact_timer_reinitialization_difference_is_rejected(pair):
    mutate(pair[1]/'controlled_entry.json',lambda r:r['metadata'].update(quiet_dwell_already_elapsed=.3))
    with pytest.raises(ValueError,match='contact timer'):validate_start(*pair)

def test_native_contiguous_time_and_not_total_samples():
    t=np.arange(8)*.00025;mask=np.array([1,1,0,1,1,1,0,1],bool)
    assert longest(mask,t,.00025)==dict(duration_s=.00075,start_s=.00075,end_s=.0015,samples=3)
    assert longest([True,True],[0,.001],.00025)['duration_s']==.00025

def test_archived_model_TCP_and_body_velocity_are_kinematic_not_interpolated():
    m=load_model();q=np.array([[-.05,.39,.12,-2.,-.068,.75,.11]]);v=np.array([[.01,-.02,.015,.01,.02,-.01,.005]])
    local=np.array([.0035663,.0366603,.1121583]);normal=np.array([0.,0.,1.]);eps=1e-6
    x,vt,point,vh,n=kinematics(m,q,v,'link4',local,normal)
    minus=kinematics(m,q-eps*v,v,'link4',local,normal);plus=kinematics(m,q+eps*v,v,'link4',local,normal)
    np.testing.assert_allclose((plus[0]-minus[0])/(2*eps),vt,atol=1e-9,rtol=1e-6)
    np.testing.assert_allclose((plus[2]-minus[2])/(2*eps),vh,atol=1e-9,rtol=1e-6)
    np.testing.assert_allclose(np.linalg.norm(n,axis=1),1.)
