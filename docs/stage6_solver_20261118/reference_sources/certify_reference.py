"""Independent convex-QP reference certificates in unchanged physical units."""
from pathlib import Path
import json,itertools,time
import numpy as np
from scipy.optimize import linprog,minimize,LinearConstraint,nnls
from kuka_table_sim.stage5_feasibility import load_problem
OUT=Path(__file__).parent
records=[]
for name in ['problem_00','problem_01','problem_02','multioptimum_split']:
 if name.startswith('problem'):
  p,d,rec=load_problem(Path('results/stage5_boundaries_20261118/late_level2_reconstruction')/name)
  n=len(p.nominal);H=d['H'];limits=p.magnitude_limits;lo=np.maximum(-limits,p.previous-p.slew_limits_Nm_s*p.dt)-p.nominal;hi=np.minimum(limits,p.previous+p.slew_limits_Nm_s*p.dt)-p.nominal
  ha=p.hard_A;hu=p.hard_upper;sa=d['soft_A'];su=d['soft_upper'];norms=d['normalizers'];weights=d['slack_weights'];tol=rec['solver_options'].get('lex_tolerance',1e-8)
 else:
  n=1;H=np.eye(1);lo=np.array([-1.]);hi=np.array([1.]);ha=np.empty((0,n));hu=np.empty(0);sa=np.array([[1.],[-1.]]);su=np.array([-1.,-1.]);norms=np.ones(2);weights=np.ones(2);tol=1e-8
 m=len(su);objective_scale=H.diagonal().max();B=np.sqrt(objective_scale)*np.linalg.solve(np.linalg.cholesky(H).T,np.eye(n));c=weights/norms;fin=np.isfinite(hu)
 A0=np.vstack([ha[fin]@B,B,-B]);b0=np.r_[hu[fin],hi,-lo]
 Alp=np.vstack([np.c_[A0,np.zeros((len(A0),m))],np.c_[sa@B,-np.diag(norms)]]);blp=np.r_[b0,su];ls=np.maximum.reduce([np.linalg.norm(Alp,axis=1),abs(blp),np.full(len(blp),1e-12)]);Ln=Alp/ls[:,None];lb=blp/ls;oc=np.r_[np.zeros(n),weights]
 lp=linprog(oc,A_ub=Ln,b_ub=lb,bounds=[(None,None)]*n+[(0,None)]*m,method='highs',options={'primal_feasibility_tolerance':1e-9,'dual_feasibility_tolerance':1e-9})
 zstar=weights@lp.x[n:];budget=zstar+tol;lower=float(lb@lp.ineqlin.marginals)
 sub=[]
 for size in range(1,m+1):
  for ix in itertools.combinations(range(m),size):sub.append((c[list(ix)]@sa[list(ix)]@B,budget+c[list(ix)]@su[list(ix)]))
 A=np.vstack([A0]+[a[None,:] for a,b in sub]);b=np.r_[b0,[b for a,b in sub]];rs=np.maximum(np.linalg.norm(A,axis=1),1e-12);An=A/rs[:,None];bn=b/rs
 t=time.perf_counter();fit=minimize(lambda x:.5*x@x,lp.x[:n],jac=lambda x:x,constraints=[LinearConstraint(An,-np.inf,bn)],method='SLSQP',options={'ftol':1e-13,'maxiter':5000,'disp':False});wall=time.perf_counter()-t;x=fit.x;active=(An@x-bn>=-1e-7);dual,_=nnls(An[active].T,-x,maxiter=10000);stationary=x+An[active].T@dual;dual_low=objective_scale*(-.5*np.sum((An[active].T@dual)**2)-bn[active]@dual);delta=B@x;rawslacks=np.maximum(sa@delta-su,0);J=.5*delta@H@delta;delta_lp=B@lp.x[:n]
 record=dict(case=name,reference_method='independent scipy SLSQP on exact whitened torque-only subset halfspaces; nonnegative least-squares dual certificate',level1_lower_bound=lower,level1_primal_upper_bound=float(zstar),level1_dual_gap=float(zstar-lower),level1_dual_stationarity_max=float(abs(oc-Ln.T@lp.ineqlin.marginals-lp.lower.marginals-lp.upper.marginals).max()),weighted_slack_budget=float(budget),weighted_slack_result=float(c@rawslacks),budget_error=float(c@rawslacks-budget),J=float(J),dual_lower_bound_J=float(dual_low),optimality_gap_J=float(J-dual_low),stationarity_z_inf=float(abs(stationary).max()),complementarity_scaled_inf=float(abs(dual*(An[active]@x-bn[active])).max(initial=0.)),primal_scaled_violation=float(max(0,(An@x-bn).max())),hard_original_violation=float(max(0,(ha@delta-hu).max(initial=-np.inf))),box_original_violation_Nm=float(max(0,np.maximum(lo-delta,delta-hi).max())),sigma=rawslacks.tolist(),delta=delta.tolist(),LP_vertex_delta=delta_lp.tolist(),LP_vertex_slack=(norms*lp.x[n:]).tolist(),LP_vertex_J=float(.5*delta_lp@H@delta_lp),seconds=wall,iterations=fit.nit,success=bool(fit.success),message=fit.message)
 records.append(record)
 np.savez_compressed(OUT/(name+'_certificate.npz'),A=An,b=bn,B=B,H=H,delta=delta,sigma=rawslacks,active=active,dual=dual,level1_witness=lp.x,soft_A=sa,soft_upper=su,normalizers=norms,slack_weights=weights,hard_A=ha,hard_upper=hu,lo=lo,hi=hi)
(OUT/'certificates.json').write_text(json.dumps(records,indent=2)+'\n')
print(json.dumps([{k:r[k] for k in ('case','J','dual_lower_bound_J','optimality_gap_J','level1_lower_bound','level1_primal_upper_bound','level1_dual_stationarity_max','LP_vertex_J','success')} for r in records]))
