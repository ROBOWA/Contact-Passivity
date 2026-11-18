from pathlib import Path
import json,time,itertools
import numpy as np
from scipy.optimize import linprog,minimize,LinearConstraint,nnls
from scipy import sparse
import osqp
from kuka_table_sim.stage5_feasibility import load_problem
OUT=Path(__file__).parent
BASE=Path('results/stage5_boundaries_20261118/late_level2_reconstruction')
rows=[]
for name in ['problem_00','problem_01','problem_02']:
 p,d,rec=load_problem(BASE/name);n=len(p.nominal);m=len(d['soft_upper']);H=d['H'];c=d['slack_weights']/d['normalizers'];scale_obj=H.diagonal().max();B=np.sqrt(scale_obj)*np.linalg.solve(np.linalg.cholesky(H).T,np.eye(n));lo=np.maximum(-p.magnitude_limits,p.previous-p.slew_limits_Nm_s*p.dt)-p.nominal;hi=np.minimum(p.magnitude_limits,p.previous+p.slew_limits_Nm_s*p.dt)-p.nominal; hf=np.isfinite(p.hard_upper)
 A0=np.vstack([p.hard_A[hf]@B,B,-B]);b0=np.r_[p.hard_upper[hf],hi,-lo]
 Alp=np.vstack([np.c_[A0,np.zeros((len(A0),m))],np.c_[d['soft_A']@B,-np.diag(d['normalizers'])]]);blp=np.r_[b0,d['soft_upper']];s=np.maximum.reduce([np.linalg.norm(Alp,axis=1),abs(blp),np.full(len(blp),1e-12)])
 lp=linprog(np.r_[np.zeros(n),d['slack_weights']],A_ub=Alp/s[:,None],b_ub=blp/s,bounds=[(None,None)]*n+[(0,None)]*m,method='highs',options={'primal_feasibility_tolerance':1e-9,'dual_feasibility_tolerance':1e-9})
 zstar=d['slack_weights']@lp.x[n:];budget=zstar+rec['solver_options'].get('lex_tolerance',1e-8)
 subsets=[]
 for size in range(1,m+1):
  for ix in itertools.combinations(range(m),size):subsets.append((c[list(ix)]@d['soft_A'][list(ix)]@B,budget+c[list(ix)]@d['soft_upper'][list(ix)]))
 A=np.vstack([A0]+[row[0][None,:] for row in subsets]);b=np.r_[b0,[row[1] for row in subsets]];s=np.maximum(np.linalg.norm(A,axis=1),1e-12);An=A/s[:,None];bn=b/s
 trials=[]
 for rho in [0.1,1.,10.,100.]:
  q=osqp.OSQP();t=time.perf_counter();q.setup(P=sparse.eye(n,format='csc'),q=np.zeros(n),A=sparse.csc_matrix(An),l=np.full(len(b),-np.inf),u=bn,eps_abs=1e-9,eps_rel=1e-9,max_iter=30000,polishing=True,warm_starting=True,verbose=False,rho=rho);q.warm_start(x=lp.x[:n]);r=q.solve(raise_error=False);elapsed=time.perf_counter()-t
  delta=B@r.x;slack=np.maximum(d['soft_A']@delta-d['soft_upper'],0);cost=c@slack;hardmax=(p.hard_A@delta-p.hard_upper).max();boxmax=np.maximum(lo-delta,delta-hi).max();KKT=np.max(abs(r.x+An.T@r.y))
  trials.append(dict(rho=rho,status=r.info.status,iterations=r.info.iter,seconds=elapsed,J=.5*delta@H@delta,slack_cost=cost,lex_error=cost-budget,max_hard_violation=hardmax,max_box_violation=boxmax,stationarity_z=KKT,dual_min=r.y.min(),complementarity_max=np.max(abs(r.y*(An@r.x-bn)))))
 # independent SLSQP reference, scaled exact same halfspaces
 t=time.perf_counter();sls=minimize(lambda x:.5*x@x,lp.x[:n],jac=lambda x:x,constraints=[LinearConstraint(An,-np.inf,bn)],method='SLSQP',options={'ftol':1e-13,'maxiter':5000,'disp':False});elapsed=time.perf_counter()-t
 dz=B@sls.x;ss=np.maximum(d['soft_A']@dz-d['soft_upper'],0);active=An@sls.x-bn>=-1e-7;dual,_=nnls(An[active].T,-sls.x,maxiter=10000)
 reference=dict(success=sls.success,message=sls.message,iterations=sls.nit,seconds=elapsed,J=.5*dz@H@dz,slack_cost=c@ss,lex_error=c@ss-budget,max_hard_violation=float((p.hard_A@dz-p.hard_upper).max()),max_box_violation=float(np.maximum(lo-dz,dz-hi).max()),max_normalized_violation=float((An@sls.x-bn).max()),stationarity_z_nnls=float(np.max(abs(sls.x+An[active].T@dual))),delta=dz.tolist(),sigma=ss.tolist())
 lpdelta=B@lp.x[:n]
 row=dict(case=name,H_eigenvalues=np.linalg.eigvalsh(H).tolist(),H_condition=np.linalg.cond(H),old_augmented_H_rank=n,old_augmented_H_variables=n+m,original_soft_row_norms=np.linalg.norm(d['soft_A'],axis=1).tolist(),original_hard_row_norm_range=[float(np.linalg.norm(p.hard_A,axis=1).min()),float(np.linalg.norm(p.hard_A,axis=1).max())],level1_optimum=zstar,slack_budget=budget,LP_vertex_J=.5*lpdelta@H@lpdelta,LP_vertex_slacks=(d['normalizers']*lp.x[n:]).tolist(),reference=reference,osqp_torque_only=trials)
 rows.append(row)
 np.savez_compressed(OUT/(name+'_reference.npz'),A=An,b=bn,B=B,level1_witness=lp.x,delta=dz,sigma=ss,H=H)
(OUT/'summary.json').write_text(json.dumps(rows,indent=2)+'\n')
print(json.dumps([{k:r[k] for k in ['case','H_condition','level1_optimum','LP_vertex_J','reference','osqp_torque_only']} for r in rows]))
