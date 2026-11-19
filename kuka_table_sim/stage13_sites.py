"""Actual exposed surface ports for the opt-in Stage13 matched grid.

Only saved-state FK, mesh/ray geometry and Jacobians are evaluated here.
Force execution and admission remain the independent native runner's job.
"""
from __future__ import annotations

import argparse
import hashlib
import json
from pathlib import Path

import mujoco
import numpy as np

from .oracle_physics import restore_state
from .stage11_proximal import mesh_triangles,collision_surface_distance,point_kinematics,task_nullspace


BASELINE_LOCAL=(.0035663333701911916,.036660331846798816,.11215833317286493)
BASELINE_NORMAL=(.040201133628837815,.16956727681715078,.9846983332410856)


def sha(path):
    return hashlib.sha256(Path(path).read_bytes()).hexdigest()


def exposed_ray(model,data,geom_id,point,normal,offset=.01):
    """The 10mm outward ray must first hit the declared visual triangle shell."""
    hit=np.array([-1],np.int32);group=np.array([0,0,1,0,0,0],np.uint8)
    distance=float(mujoco.mj_ray(model,data,point+offset*normal,-normal,group,1,-1,hit))
    return dict(offset_m=offset,first_geom_id=int(hit[0]),distance_m=distance,
        expected_geom_id=int(geom_id),passed=bool(hit[0]==geom_id and abs(distance-offset)<1e-8))


def material_record(model,data,body,face,N):
    gid,mid,fid,triangle,local,normal=face
    kin=point_kinematics(model,data,body,local,N);bid=model.body(body).id
    world=np.asarray(kin['world_m']);normal_world=data.xmat[bid].reshape(3,3)@normal
    collision=collision_surface_distance(model,body,local)
    outward_probe=collision_surface_distance(model,body,local+.01*normal)['signed_union_distance_m']
    inward_probe=collision_surface_distance(model,body,local-.01*normal)['signed_union_distance_m']
    table=model.geom('tabletop').id;tableR=data.geom_xmat[table].reshape(3,3)
    rel=tableR.T@(world-data.geom_xpos[table]);box=abs(rel)-model.geom_size[table]
    box_gap=float(np.linalg.norm(np.maximum(box,0.))+min(float(box.max()),0.))
    ray=exposed_ray(model,data,gid,world,normal_world)
    J=np.asarray(kin['JH']);sv=np.linalg.svd(J,compute_uv=False)
    return dict(**kin,normal_local=normal.tolist(),outward_normal_world=normal_world.tolist(),
        mesh_name=model.mesh(mid).name,mesh_id=int(mid),geom_id=int(gid),face_index=int(fid),
        triangle_local_m=triangle.tolist(),barycentric=[1/3]*3,
        vertical_table_clearance_m=float(world[2]-(data.geom_xpos[table,2]+model.geom_size[table,2])),
        point_to_table_box_signed_distance_m=box_gap,visual_surface_ray_check=ray,
        native_collision_normal_probe=dict(offset_m=.01,outward_signed_union_distance_m=outward_probe,
            inward_signed_union_distance_m=inward_probe,
            outward_increases_signed_distance=bool(outward_probe>collision['signed_union_distance_m']>inward_probe)),
        generalized_wrench_map=J.T.tolist(),JH_rank=int(np.sum(sv>1e-10)),
        JH_singular_values=sv.tolist(),**collision)


def choose_midspan(model,data,body,N):
    """One deterministic common-facing patch, independent of direction/case."""
    desired=np.array([.1,-1.,0.]);desired/=np.linalg.norm(desired)
    bid=model.body(body).id;R=data.xmat[bid].reshape(3,3);ranked=[]
    for face in mesh_triangles(model,data,body):
        gid,_,_,_,local,normal=face
        if model.geom_group[gid]!=2 or not .07<=local[2]<=.20:continue
        if abs(local[1])>.09:continue
        nw=R@normal;alignment=float(nw@desired)
        if alignment<.7:continue
        collision=collision_surface_distance(model,body,local)
        if abs(collision['signed_union_distance_m'])>.010:continue
        # Favor midspan and a common-facing shell; no selection by run outcome.
        score=alignment-.8*abs(float(local[2])-.135)
        ranked.append((score,face))
    for _,face in sorted(ranked,key=lambda x:x[0],reverse=True):
        record=material_record(model,data,body,face,N)
        if record['visual_surface_ray_check']['passed'] and record['vertical_table_clearance_m']>.10:
            return record
    raise ValueError(f'no exposed midspan surface patch found on {body}')


def baseline_face(model,data):
    target=np.asarray(BASELINE_LOCAL);best=None
    for face in mesh_triangles(model,data,'link4'):
        distance=float(np.linalg.norm(face[4]-target))
        if best is None or distance<best[0]:best=(distance,face)
    if best is None or best[0]>1e-12:raise ValueError('original link4 point is not the expected exact mesh centroid')
    if np.linalg.norm(best[1][5]-BASELINE_NORMAL)>1e-10:raise ValueError('baseline surface normal differs')
    # Preserve the accepted port's exact floating representation. The compiled
    # mesh centroid's FK roundtrip differs at ~1e-17m, not a new material site.
    gid,mid,fid,triangle,_,_=best[1]
    return gid,mid,fid,triangle,np.array(BASELINE_LOCAL),np.array(BASELINE_NORMAL)


def audit_catalog(model,data):
    """Return three distinct fixed physical ports; no caller simulation mutation."""
    _,N,task=task_nullspace(model,data)
    sites={
        'S3':choose_midspan(model,data,'link3',N),
        'S4':material_record(model,data,'link4',baseline_face(model,data),N),
        'S5':choose_midspan(model,data,'link5',N),
    }
    for name,site in sites.items():
        site['site_id']=name
        if not site['visual_surface_ray_check']['passed']:raise ValueError('not exposed: '+name)
        if not site['native_collision_normal_probe']['outward_increases_signed_distance']:
            raise ValueError('surface normal disagrees with native collision approximation: '+name)
    values=list(sites.values());pairs=[]
    for i,a in enumerate(values):
        for b in values[i+1:]:
            distance=float(np.linalg.norm(np.asarray(a['world_m'])-b['world_m']))
            mapping=float(np.linalg.norm(np.asarray(a['JH'])-b['JH']))
            if distance<.08 or mapping<.02:raise ValueError('ports are not materially distinct')
            pairs.append(dict(a=a['site_id'],b=b['site_id'],world_distance_m=distance,
                JH_frobenius_difference=mapping))
    return dict(schema='stage13-actual-surface-catalog-v1',time_s=float(data.time),sites=sites,
        pairwise_distinctness=pairs,task_Jacobian=task,
        selection_rule='link3/link5 exposed visual-mesh midspan, common-facing outwardworld(+.1,-1,0); link4 exact Stage12 baseline; selection uses geometry only, not simulated outcomes',
        physical_scope='fixed body-local centroids of actual compiled visual mesh triangles; actual known wrench uses the corresponding body/material-point Jacobian; native collision-sphere union is a separate approximation (selected S5 visual patch lies2.932mm outside it, S3/S4 inside); no native human collision contact is claimed',
        force_scope='same world-direction grid can be outward during later motion; virtual bilateral Kelvin-Voigt actual inward/outward fractions must be measured, not assumed from initial face')


def main(argv=None):
    from .energy_state import HybridSnapshot
    p=argparse.ArgumentParser();p.add_argument('--model',type=Path,default=Path('results/stage11_gravity_proximal_20261119/continuous_gravity_link4/native_model.mjb'))
    p.add_argument('--anchor',type=Path,default=Path('results/stage12_planar_no_force_floor_20261119/anchor_prethird/anchor.npz'))
    p.add_argument('--out',type=Path,required=True);args=p.parse_args(argv)
    model=mujoco.MjModel.from_binary_path(str(args.model));data=mujoco.MjData(model)
    snapshot=HybridSnapshot.load(args.anchor);restore_state(model,data,snapshot.plant)
    mujoco.mj_kinematics(model,data);mujoco.mj_comPos(model,data)
    result=audit_catalog(model,data)
    result.update(model_path=str(args.model.resolve()),model_sha256=sha(args.model),
        anchor_path=str(args.anchor.resolve()),anchor_sha256=sha(args.anchor))
    args.out.parent.mkdir(parents=True,exist_ok=True)
    with args.out.open('x') as stream:stream.write(json.dumps(result,indent=2)+'\n')
    print(json.dumps({k:dict(body=v['body'],local_m=v['local_m'],normal_local=v['normal_local'],world_m=v['world_m'],ray=v['visual_surface_ray_check']['passed']) for k,v in result['sites'].items()}))


if __name__=='__main__':main()
