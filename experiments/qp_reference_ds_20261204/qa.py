"""Offline sensitivity/geometry checks; no physical trajectory generation."""
import json,tomllib,copy
from pathlib import Path
import numpy as np
import mujoco
from run_sphere import SphereRun,CP,HERE,rt,sw,PIN
for key in ['mj_step','mj_step1','mj_step2']:
    def blocked(*a,**k):raise RuntimeError('offline QA cannot integrate physics')
    setattr(mujoco,key,blocked)
settings=tomllib.loads((HERE/'settings.toml').read_text());inputs=rt.load_inputs();preset=tomllib.loads((Path(PIN['root'])/'docs/v5_inputs/H18p95.toml').read_text())
settings['qp']['alpha_H']=.005;settings['qp']['human_cbf_r2']=0.
# The resolved preset is already bound by the previous exact A execution.
preset=json.loads((Path(PIN['base_flat_job'])/'supplement_H18/run/BOOT.json').read_text())['preset']
x=SphereRun(settings,preset);p=x.predictor
z=np.load(CP['source_chunk']);result=[]
for k in [3200,3500,3800]:
    q=z['q'][k].copy();v=z['v'][k].copy();u=z['raw_tau'][k].copy();f=np.array([1.2,-3.8,.1]);beta=float(z['beta'][k]);mu=float(z['mu'][k])
    F,A,B,e,c=p.dynamics(q,v,u,f,beta,mu);assert c['branch']=='active'
    fd=np.empty_like(A);fn=np.empty(14);h=2e-7;state=np.r_[q,v]
    for j in range(14):
        d=np.zeros(14);d[j]=h;a=state+d;b=state-d
        fp=p.dynamics(a[:7],a[7:],u,f,beta,mu);fm=p.dynamics(b[:7],b[7:],u,f,beta,mu)
        fd[:,j]=(fp[0]-fm[0])/(2*h);fn[j]=(fp[4]['N']-fm[4]['N'])/(2*h)
    Cnerr=float(np.max(abs(fn-c['Cn'])));Aerr=float(np.max(abs(fd-A)));Ascaled=float(np.max(abs(fd-A)/np.maximum(1,abs(fd))))
    ufd=np.column_stack([(p.dynamics(q,v,u+np.eye(7)[j]*h,f,beta,mu)[0]-p.dynamics(q,v,u-np.eye(7)[j]*h,f,beta,mu)[0])/(2*h) for j in range(7)])
    pred=p.build(q,v,u,f,1.,.018,np.array(CP['previous_actual']),beta,mu)
    one=np.column_stack([np.linalg.solve(np.eye(14)-.002*A,.002*p.dynamics(q,v,u+np.eye(7)[j]*h,f,beta,mu)[0])-np.linalg.solve(np.eye(14)-.002*A,.002*p.dynamics(q,v,u-np.eye(7)[j]*h,f,beta,mu)[0]) for j in range(7)])/(2*h)
    Serr=float(np.max(abs(one-pred.S)))
    x.data.qpos[:]=q;x.data.qvel[:]=v;mujoco.mj_forward(x.model,x.data);g=x.table.plant.geometry(x.data);N,force=x.table.plant.sample(g)
    cp=p._contact(e,0.,x.cfg['mu_plant']);geomerr=max(abs(c['delta']+g['gap']),float(max(abs(c['normal']-g['normal']))),float(max(abs(c['point']-g['point']))));forceerr=float(max(abs(cp['force']-force)))
    result.append(dict(source_time_s=k*.001,branch=c['branch'],normal_force_N=c['N'],A_max_abs_error=Aerr,A_max_scaled_error=Ascaled,Cn_max_abs_error=Cnerr,B_max_abs_error=float(np.max(abs(ufd-B))),fixed_center_implicit_torque_S_max_error=Serr,sphere_geometry_error=geomerr,C_plant_force_error_N=forceerr))
    assert Ascaled<2e-5 and Cnerr<2e-4 and Serr<1e-7 and geomerr<1e-10 and forceerr<1e-7,result[-1]
x.data.qpos[:]=CP['q'];x.data.qvel[:]=CP['v'];mujoco.mj_forward(x.model,x.data);g=x.geom.read(x.data,0);field=x.core.nominal(g);proposal=x.mapping.propose(x.data,g,field['F_nom'],True)
nomerr=float(max(abs(proposal['raw']-CP['expected_raw_nominal'])));assert nomerr<1e-10
value={'schema':'A-sphere-offline-QA-v1','finite_difference_step':2e-7,'production_finite_differences':False,'physical_steps_in_QA':0,'states':result,'exact_C_initial_nominal_error_Nm':nomerr,'geometry_jacobian':'includes local-normal q derivative, contact material Jacobian derivative, surface tangent projection derivative, force-dependent normal rotation','S_scope':'torque derivative of same one-step mapping with its linearization center frozen; not relinearize-A finite difference'}
rt.save(HERE/'QA.json',value);print('SPHERE_QA',json.dumps(value,separators=(',',':')))
