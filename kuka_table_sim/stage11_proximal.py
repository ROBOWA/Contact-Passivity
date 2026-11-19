"""Opt-in physical link4 point audit and known-hand input construction.

Geometry inspection is kinematics/inertia only. It does not step the plant or
certify a proposed disturbance. Main callers must install a body-bound input
program before their independent original-model prefix/backup admission.
"""
from __future__ import annotations
import argparse,json,hashlib
from pathlib import Path
import numpy as np
import mujoco
from .oracle_physics import HumanPort,restore_state
from .spring_hand import QuinticAnchor,SmoothHandAnchor
from .demo_hand_calibration import LinearAnchor
from .holding import full_mass_matrix


def _unit(x):
    x=np.asarray(x,float);norm=float(np.linalg.norm(x))
    if not np.isfinite(norm) or norm<1e-12:raise ValueError('nonzero finite direction required')
    return x/norm


def task_nullspace(model,data):
    """Full 6D TCP task; unit Euclidean joint-velocity null basis [rad/s]."""
    jp=np.zeros((3,model.nv));jr=jp.copy()
    mujoco.mj_jacSite(model,data,jp,jr,model.site('tcp').id)
    J=np.vstack((jp,jr));_,singular,vh=np.linalg.svd(J,full_matrices=True)
    rank=int(np.sum(singular>max(singular[0],1.)*1e-10));N=vh[rank:].T
    # Exact nullspace is unchanged by nonzero angular-row unit scaling; the
    # singular numbers mix m/rad and rad/rad and are not a condition guarantee.
    return J,N,dict(rank=rank,nullity=N.shape[1],singular_values=singular.tolist(),
        null_residual_max=float(abs(J@N).max(initial=0.)),
        scope='full 6D position+orientation TCP Jacobian, Euclidean joint-velocity basis; no contact-constraint or finite-motion guarantee')


def point_kinematics(model,data,body,local,N=None):
    port=HumanPort(model,body,local);point,velocity,*_=port.sample(data,np.zeros(3));J=port.jac.copy()
    if N is None:_,N,_=task_nullspace(model,data)
    B=J@N;U,s,_=np.linalg.svd(B,full_matrices=False)
    return dict(body=body,local_m=np.asarray(local,float).tolist(),world_m=point.tolist(),
        velocity_world_m_s=velocity.tolist(),JH=J.tolist(),JH_N=B.tolist(),
        JH_N_norm_m_per_rad=float(np.linalg.norm(B)),
        JH_N_max_singular_m_per_rad=float(s[0]) if len(s) else 0.,
        null_velocity_direction_world=U[:,0].tolist() if len(s) else [0.,0.,0.])


def collision_surface_distance(model,body,local):
    """Signed distance to union of this body's native spherical envelopes."""
    bid=model.body(body).id;ids=np.flatnonzero(model.geom_bodyid==bid)
    sphere=[i for i in ids if model.geom_type[i]==mujoco.mjtGeom.mjGEOM_SPHERE and model.geom_contype[i]]
    if not sphere:raise ValueError('named body has no supported spherical collision envelope')
    values=[float(np.linalg.norm(np.asarray(local)-model.geom_pos[g])-model.geom_size[g,0]) for g in sphere]
    i=int(np.argmin(values));return dict(signed_union_distance_m=values[i],nearest_collision_geom_id=int(sphere[i]),
        scope='native union-of-spheres envelope; negative is inside its conservative collision approximation')


def mesh_triangles(model,data,body):
    bid=model.body(body).id;R=data.xmat[bid].reshape(3,3)
    for gid in np.flatnonzero(model.geom_bodyid==bid):
        if model.geom_type[gid]!=mujoco.mjtGeom.mjGEOM_MESH:continue
        mid=int(model.geom_dataid[gid]);va=int(model.mesh_vertadr[mid]);vn=int(model.mesh_vertnum[mid])
        fa=int(model.mesh_faceadr[mid]);fn=int(model.mesh_facenum[mid]);faces=model.mesh_face[fa:fa+fn]
        vertices=model.mesh_vert[va:va+vn]
        world=data.geom_xpos[gid]+vertices@data.geom_xmat[gid].reshape(3,3).T
        local=(world-data.xpos[bid])@R
        for face_index,face in enumerate(faces):
            triangle=local[face];normal=np.cross(triangle[1]-triangle[0],triangle[2]-triangle[0])
            if np.linalg.norm(normal)<1e-12:continue
            yield int(gid),mid,face_index,triangle,triangle.mean(0),_unit(normal)


def audit_geometry(model,data,reference_phase_rad,*,count=4):
    """Pick actual triangle centroids, preferring mid-link outer surface."""
    J,N,task=task_nullspace(model,data);bid=model.body('link4').id
    assert model.body(model.body_parentid[model.body('link5').id]).name=='link4'
    R=data.xmat[bid].reshape(3,3);radial=np.array([np.cos(reference_phase_rad),np.sin(reference_phase_rad),0.])
    table=model.geom('tabletop').id;table_top=float(data.geom_xpos[table,2]+model.geom_size[table,2])
    mujoco.mj_crb(model,data);mass=full_mass_matrix(model,data)
    null_mass=N.T@mass@N;null_inverse=np.linalg.pinv(null_mass)
    records=[]
    for gid,mid,fid,triangle,local,normal in mesh_triangles(model,data,'link4'):
        # Avoid the upper/lower joint rims; this is a declared anatomical patch.
        if not .035<=local[1]<=.14:continue
        if not .015<=local[2]<=.115:continue
        collision=collision_surface_distance(model,'link4',local)
        if abs(collision['signed_union_distance_m'])>.008:continue
        kin=point_kinematics(model,data,'link4',local,N);B=np.asarray(kin['JH_N']);normal_world=R@normal
        inward=-normal_world;authority=float(np.linalg.norm(B.T@inward));world=np.asarray(kin['world_m'])
        # Neighbor faces are preserved only as an exact barycentric provenance;
        # final choices below are separated spatially, not many duplicate tips.
        relative=data.geom_xmat[table].reshape(3,3).T@(world-data.geom_xpos[table])
        box_delta=abs(relative)-model.geom_size[table]
        point_box_distance=float(np.linalg.norm(np.maximum(box_delta,0.))+min(float(box_delta.max()),0.))
        mobility=B@null_inverse@B.T
        records.append(dict(**kin,mesh_name=model.mesh(mid).name,mesh_id=mid,geom_id=gid,face_index=fid,
            triangle_local_m=triangle.tolist(),barycentric=[1/3]*3,normal_local=normal.tolist(),
            outward_normal_world=normal_world.tolist(),inward_direction_world=inward.tolist(),
            inward_null_velocity_leverage_m_per_rad=authority,
            radial_alignment=float(abs(normal_world@radial)),
            initial_incoming_power_per_N_W=float(inward@np.asarray(kin['velocity_world_m_s'])),
            vertical_table_clearance_m=float(world[2]-table_top),point_to_native_table_box_signed_distance_m=point_box_distance,
            horizontal_table_footprint_signed_margin_m=float(np.min(model.geom_size[table,:2]-abs(relative[:2]))),
            ideal_inward_null_acceleration_m_s2_per_N=float(inward@mobility@inward),
            ideal_null_mobility_world_m_s2_per_N=mobility.tolist(),**collision))
    if not records:raise ValueError('no physical mesh points close to the native collision envelope')
    # Different surface patches matter more than sorting adjacent triangles.
    ordered=sorted(records,key=lambda r:r['inward_null_velocity_leverage_m_per_rad'],reverse=True)
    selected=[]
    for r in ordered:
        if all(np.linalg.norm(np.asarray(r['local_m'])-np.asarray(a['local_m']))>.025 for a in selected):
            selected.append(r)
        if len(selected)==count:break
    for r in selected:
        # A 10mm outward offset must see this exact exposed visual triangle
        # first. This rejects a point hidden inside overlapping mesh shells.
        point=np.asarray(r['world_m']);normal=np.asarray(r['outward_normal_world'])
        hit=np.array([-1],dtype=np.int32);group=np.array([0,0,1,0,0,0],dtype=np.uint8)
        distance=float(mujoco.mj_ray(model,data,point+.01*normal,-normal,group,1,-1,hit))
        r['visual_surface_ray_check']=dict(offset_m=.01,first_geom_id=int(hit[0]),distance_m=distance,
            expected_geom_id=r['geom_id'],passed=bool(hit[0]==r['geom_id'] and abs(distance-.01)<1e-8))
        if not r['visual_surface_ray_check']['passed']:raise ValueError('selected point is not an exposed visual surface')
    baseline=point_kinematics(model,data,'link5',(0.,.04,.12),N)
    return dict(schema='stage11-proximal-geometry-v1',time_s=float(data.time),reference_phase_rad=float(reference_phase_rad),
        original=baseline,proximal_body='link4',actual_parent_of_link5='link4',task=task,
        null_joint_effective_inertia_kg_m2=null_mass.tolist(),
        table_top_z_m=table_top,valid_midlink_triangle_centroids=len(records),candidates=selected,
        physical_surface_scope='exact centroid of a compiled visual mesh triangle, within8mm inside the conservative native collision union surface; visual and collision envelopes are not identical; fixed body-local material point, never retargeted by pose',
        authority_scope='instantaneous kinematic null-velocity leverage plus ideal full-task-constrained inertial mobility JH*N*(N^T*M*N)^-1*N^T*JH^T; native contact/controller/damped projector omitted; not measured deflection or guaranteed control authority, actual original-model tests remain required')


def make_episode(sim,name,config):
    """Known smooth hand at one explicitly configured body-fixed surface point.

    For weak/strong, retain existing intensity/window semantics but reanchor on
    this same body. Medium can follow local null motion or radial directions.
    No force program is installed or any command dispatched by this function.
    """
    body=getattr(config,'human_body','link4');local=tuple(config.human_local)
    data=mujoco.MjData(sim.model)
    # Read actual state; no forward dynamics, altered acceleration or stepping.
    from .oracle_physics import integration_state
    restore_state(sim.model,data,integration_state(sim.model,sim.data))
    mujoco.mj_kinematics(sim.model,data);mujoco.mj_comPos(sim.model,data)
    port=HumanPort(sim.model,body,local);point,velocity,*_=port.sample(data,np.zeros(3))
    speed=float(np.linalg.norm(velocity));phase=float(sim.controller.circle_phase)+sim.controller.circle.orientation_rad
    tangent=np.array([-np.sin(phase),np.cos(phase),0.]);radial=np.array([np.cos(phase),np.sin(phase),0.])
    vhat=_unit(velocity) if speed>1e-9 else tangent
    start=float(data.time)+sim.timing.control_period
    if name=='medium':
        _,N,task=task_nullspace(sim.model,data);kin=point_kinematics(sim.model,data,body,local,N)
        B=np.asarray(kin['JH_N']);direction=_unit(B[:,0])
        normal=np.asarray(getattr(config,'human_surface_normal_local',(1.,0.,0.)),float)
        outward=data.xmat[sim.model.body(body).id].reshape(3,3)@_unit(normal)
        if direction@outward>0:direction=-direction
        policy=getattr(config,'medium_direction_policy','null_inward')
        if policy=='radial':
            direction=radial.copy()
            if direction@outward>0:direction=-direction
        elif policy=='opposition':direction=-vhat
        elif policy=='world':direction=_unit(config.medium_direction_world)
        elif policy!='null_inward':raise ValueError('unknown proximal direction policy')
        direction=_unit(direction-getattr(config,'medium_opposition_fraction',0.)*vhat)
        offset=float(getattr(config,'medium_cross_offset_m',.02))*direction
        K=float(getattr(config,'medium_K_N_m',400.));D=float(getattr(config,'medium_D_Ns_m',5.))
        ramp=float(getattr(config,'medium_ramp_s',.15));hold=float(getattr(config,'medium_hold_s',.1))
        follow=float(getattr(config,'medium_anchor_follow_fraction',1.));anchor_kind=getattr(config,'medium_anchor_kind','linear')
        retreat=float(getattr(config,'medium_anchor_retreat_m',0.))
        if not np.isfinite(retreat) or retreat<0:raise ValueError('anchor retreat must be finite and nonnegative')
    else:
        K,D={'weak':(4.,.5),'strong':(40.,5.)}[name]
        scale=float(getattr(config,'strong_strength_scale',1.)) if name=='strong' else 1.;K*=scale;D*=scale
        distance=float(config.strong_offset_m if name=='strong' else config.weak_medium_offset_m)
        direction=-vhat;offset=distance*direction;follow=0.;anchor_kind='quintic'
        ramp=float(config.strong_ramp_s) if name=='strong' else .1;hold=.8 if name=='strong' else .4
        kin=point_kinematics(sim.model,data,body,local);task=None;policy='opposing_actual_point_velocity';retreat=0.
    duration=2*ramp+hold;initial=point+offset
    if retreat>0:
        anchor_kind='quintic'
        anchor=QuinticAnchor(initial,initial+follow*velocity*duration-retreat*direction,start,duration)
    else:
        anchor=LinearAnchor(initial,follow*velocity,start,duration) if anchor_kind=='linear' else QuinticAnchor(initial,initial+follow*velocity*duration,start,duration)
    hand=SmoothHandAnchor(anchor,K,D,start=start,ramp=ramp,hold=hold,body=body,local=local)
    return hand,dict(name=name,time_s=start,end_s=hand.end,installed_s=float(data.time),pending_install_delay_s=sim.timing.control_period,
        body=body,local=local,point=point,velocity=velocity,K=hand.K0,D=hand.D0,ramp_s=ramp,hold_s=hold,
        anchor=initial,anchor_final=anchor.final,anchor_kind=anchor_kind,anchor_duration_s=duration,
        anchor_follow_fraction=follow,anchor_offset_world_m=offset,initial_offset_direction_world=direction,
        anchor_retreat_m=retreat,
        direction_policy=policy,reference_phase_rad=phase,reference_tangent_world=tangent,reference_radial_world=radial,
        material_point_kinematics=kin,task_nullspace=task,collision_surface=collision_surface_distance(sim.model,body,local),
        direction_scope='known smooth spring-damper anchor; actual force direction changes with actual point/velocity; input settings are not measured strength')


def main():
    p=argparse.ArgumentParser(description=__doc__);p.add_argument('--anchor',type=Path,default=Path('results/stage10_enhanced_20261119/anchor_medium/anchor.npz'));p.add_argument('--out',type=Path,required=True);a=p.parse_args()
    from .energy_state import HybridSnapshot,controller_from_bytes
    record=json.loads(Path('results/stage10_stress_20261119/force_axes/sources/sources.json').read_text())['sources'][0]
    model_path=Path(record['model_path']);assert hashlib.sha256(model_path.read_bytes()).hexdigest()==record['model_file_sha256']
    model=mujoco.MjModel.from_binary_path(str(model_path));data=mujoco.MjData(model);snapshot=HybridSnapshot.load(a.anchor)
    restore_state(model,data,snapshot.plant);mujoco.mj_kinematics(model,data);mujoco.mj_comPos(model,data)
    controller=controller_from_bytes(snapshot.controller,model);report=audit_geometry(model,data,float(controller.circle_phase)+controller.circle.orientation_rad)
    report.update(anchor_path=str(a.anchor.resolve()),anchor_sha256=hashlib.sha256(a.anchor.read_bytes()).hexdigest(),model_path=str(model_path.resolve()),model_sha256=record['model_file_sha256'])
    a.out.parent.mkdir(parents=True,exist_ok=True)
    with a.out.open('x') as f:f.write(json.dumps(report,indent=2)+'\n')
    print(json.dumps({k:report[k] for k in ('actual_parent_of_link5','task','table_top_z_m','valid_midlink_triangle_centroids')}))
    print(json.dumps([dict(mesh=x['mesh_name'],face=x['face_index'],local=x['local_m'],world=x['world_m'],norm=x['JH_N_norm_m_per_rad'],inward_leverage=x['inward_null_velocity_leverage_m_per_rad'],table_clearance=x['vertical_table_clearance_m']) for x in report['candidates']]))
if __name__=='__main__':main()
