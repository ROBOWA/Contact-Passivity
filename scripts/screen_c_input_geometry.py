"""Readonly static input-axis screen at an actual native row; no integration."""
import argparse,hashlib,json
from pathlib import Path
import mujoco,numpy as np

def sha(p):return hashlib.sha256(p.read_bytes()).hexdigest()
def main():
 p=argparse.ArgumentParser();p.add_argument('--run',type=Path,required=True);p.add_argument('--time',type=float,required=True);p.add_argument('--out',type=Path,required=True);x=p.parse_args();r=x.run;a=np.load(r/'run/physical_log.npz');c=json.loads((r/'run/config.json').read_text())['config'];i=int(np.argmin(abs(a['t']-x.time)));m=mujoco.MjModel.from_binary_path(str(r/'native_model.mjb'));d=mujoco.MjData(m);d.qpos[:]=a['q'][i];d.qvel[:]=a['qvel'][i];mujoco.mj_forward(m,d)
 M=np.empty((m.nv,m.nv));mujoco.mj_fullM(m,d,M);jh=np.zeros((3,m.nv));jr=np.zeros_like(jh);mujoco.mj_jac(m,d,jh,jr,a['human_point'][i],m.body(c['human_body']).id)
 pid=m.pair('tip_tabletop').id;g1,g2=int(m.pair_geom1[pid]),int(m.pair_geom2[pid]);gtable=g1 if 'table' in m.geom(g1).name else g2;gtool=g2 if gtable==g1 else g1
 normal=d.geom_xmat[gtable].reshape(3,3)[:,2].copy()
 if normal[2]<0:normal=-normal
 jc=np.zeros_like(jh);mujoco.mj_jac(m,d,jc,jr,a['task_point'][i],int(m.geom_bodyid[gtool]));h=jh@np.linalg.solve(M,jc.T@normal);v=a['human_velocity'][i]
 out=dict(status='STATIC_SCREEN_ONLY',source_time_s=float(a['t'][i]),q=a['q'][i].tolist(),material_velocity_world_mm_s=(v*1000).tolist(),human_point_world_m=a['human_point'][i].tolist(),contact_centroid_world_m=a['task_point'][i].tolist(),contact_body=m.body(int(m.geom_bodyid[gtool])).name,table_normal_world=normal.tolist(),point_acceleration_normal_force_coupling=h.tolist(),definition='J_H M^-1 J_contact^T n_table at actual geometry; actual contact centroid Jacobian, not TCP substitution; ignores contact/friction feedback and future state; not a native or backup guarantee',choices=[],hashes={str(p):sha(p) for p in [r/'run/physical_log.npz',r/'run/config.json',r/'native_model.mjb',Path(__file__)]})
 for beta in [0,.25,.5,.65,.75,1]:
  u=np.array([1.,0.,-beta*h[0]/h[2]]);u/=np.linalg.norm(u);one=dict(cancellation_fraction=beta,opposition_axis_world=u.tolist(),normal_coupling=float(h@u),passive_D_choices=[])
  for D in [20,40,120,150]:one['passive_D_choices'].append(dict(D_Ns_m=D,force_world_N=(-D*u*(u@v)).tolist(),outgoing_power_mW=float(D*(u@v)**2*1000)))
  out['choices'].append(one)
 x.out.write_text(json.dumps(out,indent=2)+'\n');print(json.dumps({k:v for k,v in out.items() if k!='choices'},indent=2))
if __name__=='__main__':main()
