"""Independent original-coordinate LP/QP reference for saved candidate data.

This analytical diagnostic never calls the production torque-only solver or
changes a controller decision. It independently builds the positive-part lex
face in physical delta-torque coordinates (no Hessian whitening), optimizes
there, and reports a convex dual lower bound in original tracking-cost units.
No hard row or lex budget is relaxed. Physical replay remains a separate gate.
"""
import argparse
import hashlib
from itertools import combinations
import json
from pathlib import Path
from time import perf_counter

import numpy as np
from scipy.optimize import Bounds,LinearConstraint,linprog,minimize,nnls

from .stage5_feasibility import load_problem


def reference(folder):
    started=perf_counter();folder=Path(folder);p,q,meta=load_problem(folder)
    n=len(p.nominal);enabled=q.get('soft_enabled',np.ones(len(q['soft_upper']),bool))
    soft=q['soft_A'][enabled];upper=q['soft_upper'][enabled]
    norms=q['normalizers'][enabled];weights=q['slack_weights'][enabled];m=len(upper)
    H=q['H'];lo=np.maximum(-p.magnitude_limits,p.previous-p.slew_limits_Nm_s*p.dt)-p.nominal
    hi=np.minimum(p.magnitude_limits,p.previous+p.slew_limits_Nm_s*p.dt)-p.nominal
    finite=np.isfinite(p.hard_upper);A=p.hard_A[finite];b=p.hard_upper[finite]
    scale=np.maximum(np.maximum(np.linalg.norm(A,axis=1),abs(b)),1e-12)
    options={'primal_feasibility_tolerance':1e-9,'dual_feasibility_tolerance':1e-9}
    hard=linprog(np.zeros(n),A_ub=A/scale[:,None],b_ub=b/scale,
        bounds=list(zip(lo,hi)),method='highs',options=options)
    out=dict(schema='stage8-original-coordinate-reference-v1',source_problem=str(folder),
        problem_npz_sha256=hashlib.sha256((folder/'problem.npz').read_bytes()).hexdigest(),
        source_metadata=meta['metadata'],hard_LP_status=int(hard.status),
        hard_LP_message=str(hard.message),hard_affine_feasible=bool(hard.success),
        physical_replay_performed=False,controller_behavior_changed=False,
        enabled_soft_rows=enabled.tolist(),inactive_slack_policy='inactive rows/variables omitted; reconstructed reported slack exactly zero',
        objective_coordinates='original delta torque Nm; scalar objective normalization only, no production whitening or recovery call')
    if not hard.success:return dict(out,seconds=perf_counter()-started)
    aug=np.block([[A,np.zeros((len(A),m))],[soft,-np.diag(norms)]])
    rhs=np.r_[b,upper]
    rowscale=np.maximum(np.maximum(np.linalg.norm(aug,axis=1),abs(rhs)),1e-12)
    lp=linprog(np.r_[np.zeros(n),weights],A_ub=aug/rowscale[:,None],
        b_ub=rhs/rowscale,bounds=list(zip(lo,hi))+[(0,None)]*m,
        method='highs',options=options)
    out.update(level1_status=int(lp.status),level1_message=str(lp.message))
    if not lp.success:return dict(out,seconds=perf_counter()-started)
    optimum=max(0.,float(lp.fun));lex=float(meta['solver_options'].get('lex_tolerance',1e-8))
    lower=float((rhs/rowscale)@lp.ineqlin.marginals+
        lo@lp.lower.marginals[:n]+hi@lp.upper.marginals[:n])
    budget=optimum+lex;c=weights/norms
    subsetA=[];subsetb=[]
    for size in range(1,m+1):
        for indices in combinations(range(m),size):
            ix=np.asarray(indices);subsetA.append(c[ix]@soft[ix]);subsetb.append(budget+c[ix]@upper[ix])
    rows=np.vstack((A,np.asarray(subsetA).reshape(-1,n),np.eye(n),-np.eye(n)))
    bounds=np.r_[b,subsetb,hi,-lo]
    rscale=np.maximum(np.linalg.norm(rows,axis=1),1e-12)
    An=rows/rscale[:,None];bn=bounds/rscale
    objective_scale=float(np.max(np.diag(H)))
    qp=minimize(lambda d:.5*d@H@d/objective_scale,lp.x[:n],
        jac=lambda d:H@d/objective_scale,method='SLSQP',
        bounds=Bounds(lo,hi),constraints=[LinearConstraint(An,-np.inf,bn)],
        options=dict(ftol=1e-14,maxiter=5000,disp=False))
    out.update(level1_primal_upper=optimum,level1_dual_lower=lower,
        level1_primal_dual_gap=optimum-lower,lex_budget=budget,
        reference_solver_success=bool(qp.success),reference_solver_status=int(qp.status),
        reference_solver_message=str(qp.message),reference_iterations=int(qp.nit),
        H_eigenvalues=np.linalg.eigvalsh(H).tolist(),
        level1_witness_tracking_cost=float(.5*lp.x[:n]@H@lp.x[:n]))
    if not qp.success:return dict(out,seconds=perf_counter()-started)
    d=qp.x;residual=An@d-bn;active=residual>=-1e-7
    # Nonnegative multipliers give an independently valid global convex dual
    # lower bound, even when their active-set witness is not unique.
    lam,_=nnls(An[active].T,-H@d,maxiter=10000)
    dual_gradient=An[active].T@lam
    stationarity=H@d+dual_gradient
    dual=-.5*dual_gradient@np.linalg.solve(H,dual_gradient)-bn[active]@lam
    J=float(.5*d@H@d);gap=float(J-dual)
    sigma=np.maximum(soft@d-upper,0.);fullsigma=np.zeros(len(enabled));fullsigma[enabled]=sigma
    slackcost=float(weights@(sigma/norms));hardviolation=p.hard_A@d-p.hard_upper
    boxviolation=np.maximum(lo-d,d-hi)
    out.update(delta_Nm=d.tolist(),torque_Nm=(p.nominal+d).tolist(),reported_sigma=fullsigma.tolist(),
        tracking_cost=J,dual_tracking_lower_bound=float(dual),tracking_primal_dual_gap=gap,
        weighted_slack_cost=slackcost,weighted_slack_budget_excess=slackcost-budget,
        hard_violation_max=float(hardviolation.max(initial=0.)),
        box_violation_max_Nm=float(max(0.,boxviolation.max())),
        KKT_stationarity_inf_original_H=float(abs(stationarity).max()),
        KKT_complementarity_max=float(np.max(abs(lam*residual[active]),initial=0.)),
        active_dual_rows=int(active.sum()),
        passed=bool(np.all(hardviolation<=p.hard_tolerances) and
            np.all(boxviolation<=p.torque_tolerance_Nm) and slackcost<=budget+1e-9 and
            abs(stationarity).max()<1e-9 and abs(gap)<1e-10 and
            abs(optimum-lower)<1e-9),seconds=perf_counter()-started,
        scope='saved affine matrices only; successful reference is neither a physical impossibility proof nor original-plant successor admission')
    return out


def main(argv=None):
    p=argparse.ArgumentParser(description=__doc__);p.add_argument('folder',type=Path)
    p.add_argument('--out',type=Path,required=True);a=p.parse_args(argv)
    if a.out.exists():raise FileExistsError(a.out)
    r=reference(a.folder);a.out.write_text(json.dumps(r,indent=2,allow_nan=False)+'\n')
    print(json.dumps({k:r.get(k) for k in ('passed','hard_affine_feasible','level1_primal_upper',
        'level1_dual_lower','tracking_cost','dual_tracking_lower_bound','tracking_primal_dual_gap',
        'KKT_stationarity_inf_original_H','weighted_slack_budget_excess','reference_iterations','seconds')}))


if __name__=='__main__':main()
