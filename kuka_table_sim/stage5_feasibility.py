"""Analytical hard-row diagnostics only; never changes a controller decision.

The Phase-I objective is dimensionless, using declared positive row scales.
Dropping a coarse group changes the affine problem. Neither a conflict nor a
feasible witness proves physical impossibility or nonlinear admissibility.
"""
from dataclasses import dataclass
from itertools import combinations
import argparse
import json
from pathlib import Path

import numpy as np
from scipy.optimize import linprog

GROUPS=('actuator_slew','physical_geometry','account_prefix','artificial_injection')


def _copy(value):
    a=np.asarray(value,dtype=float)
    return np.frombuffer(a.tobytes(),dtype=float).reshape(a.shape)


def row_group(name):
    name=name.lower()
    if name.startswith('injected') or 'artificial' in name:return 'artificial_injection'
    return 'account_prefix' if any(x in name for x in ('energy','account','budget','debit','floor')) else 'physical_geometry'


@dataclass(frozen=True)
class HardProblem:
    nominal: np.ndarray
    previous: np.ndarray
    magnitude_limits: np.ndarray
    slew_limits_Nm_s: np.ndarray
    dt: float
    hard_A: np.ndarray
    hard_upper: np.ndarray
    hard_names: tuple
    hard_tolerances: np.ndarray | None = None
    hard_groups: tuple | None = None
    torque_tolerance_Nm: float = 1e-7

    def __post_init__(self):
        for name in ('nominal','previous','magnitude_limits','slew_limits_Nm_s','hard_A','hard_upper'):
            object.__setattr__(self,name,_copy(getattr(self,name)))
        n=len(self.nominal);m=len(self.hard_upper)
        if not n or any(getattr(self,k).shape!=(n,) for k in ('nominal','previous','magnitude_limits','slew_limits_Nm_s')):
            raise ValueError('matching nonempty actuator vectors required')
        if self.hard_A.shape!=(m,n) or not np.all(np.isfinite(self.hard_A)) or np.any(np.isnan(self.hard_upper)):
            raise ValueError('finite hard matrix/NaN-free upper bounds required')
        if not all(np.all(np.isfinite(getattr(self,k))) for k in ('nominal','previous','magnitude_limits','slew_limits_Nm_s')):
            raise ValueError('finite actuator vectors required')
        if np.any(self.magnitude_limits<=0) or np.any(self.slew_limits_Nm_s<0) or not np.isfinite(self.dt) or self.dt<=0:
            raise ValueError('positive limits/period and nonnegative slew required')
        names=tuple(self.hard_names)
        if len(names)!=m or not all(isinstance(x,str) and x for x in names):raise ValueError('named hard rows required')
        tol=np.zeros(m) if self.hard_tolerances is None else np.asarray(self.hard_tolerances,float)
        if tol.shape!=(m,) or np.any(tol<0) or not np.all(np.isfinite(tol)):raise ValueError('nonnegative finite row tolerances required')
        groups=tuple(map(row_group,names)) if self.hard_groups is None else tuple(self.hard_groups)
        if len(groups)!=m or any(g not in GROUPS for g in groups):raise ValueError('known hard-row groups required')
        if not np.isfinite(self.torque_tolerance_Nm) or self.torque_tolerance_Nm<0:raise ValueError('nonnegative torque tolerance required')
        object.__setattr__(self,'hard_names',names);object.__setattr__(self,'hard_tolerances',_copy(tol));object.__setattr__(self,'hard_groups',groups)


def expanded_rows(problem):
    n=len(problem.nominal);I=np.eye(n);step=problem.slew_limits_Nm_s*problem.dt
    A=np.vstack((I,-I,I,-I,problem.hard_A))
    upper=np.r_[problem.magnitude_limits-problem.nominal,problem.magnitude_limits+problem.nominal,
                problem.previous+step-problem.nominal,step+problem.nominal-problem.previous,problem.hard_upper]
    names=tuple(f'{kind}_Nm:{j}' for kind in ('actuator_upper','actuator_lower','slew_plus','slew_minus') for j in range(n))+problem.hard_names
    groups=('actuator_slew',)*(4*n)+problem.hard_groups
    tol=np.r_[np.full(4*n,problem.torque_tolerance_Nm),problem.hard_tolerances]
    # Units remain those of each original row. Scaling affects diagnosis only.
    scale=np.maximum(np.linalg.norm(A,axis=1)*float(np.median(problem.magnitude_limits)),
                     np.maximum(np.where(np.isfinite(upper),abs(upper),0.),1e-12))
    return A,upper,names,groups,tol,scale


def _feasible(A,b,tol,scale,mask):
    indices=np.flatnonzero(mask);n=A.shape[1]
    if np.any(np.isneginf(b[indices])):
        return dict(feasible=False,status='hard_affine_infeasible',LP_status=2,reason='negative infinite upper row')
    indices=indices[np.isfinite(b[indices])]
    if not len(indices):return dict(feasible=True,status='hard_affine_feasible',LP_status=0,delta=np.zeros(n).tolist(),max_original_violation=0.)
    result=linprog(np.zeros(n),A_ub=A[indices]/scale[indices,None],b_ub=b[indices]/scale[indices],
        bounds=[(None,None)]*n,method='highs',options={'primal_feasibility_tolerance':1e-9,'dual_feasibility_tolerance':1e-9})
    if result.status==2:return dict(feasible=False,status='hard_affine_infeasible',LP_status=2,reason=str(result.message))
    if not result.success:return dict(feasible=None,status='diagnostic_solver_failure',LP_status=int(result.status),reason=str(result.message))
    residual=A[indices]@result.x-b[indices];checked=bool(np.all(residual<=tol[indices]+1e-12))
    return dict(feasible=True if checked else None,status='hard_affine_feasible' if checked else 'numerically_ambiguous',
        LP_status=int(result.status),delta=result.x.tolist(),max_original_violation=float(max(0.,residual.max())),
        max_violation_beyond_declared_tolerance=float(max(0.,(residual-tol[indices]).max())))


def diagnose_hard_rows(problem):
    A,b,names,groups,tol,scale=expanded_rows(problem);group=np.asarray(groups)
    included_groups=GROUPS[:3]+(('artificial_injection',) if 'artificial_injection' in groups else ())
    subsets=[]
    for size in range(1,len(included_groups)+1):
        for included in combinations(included_groups,size):
            verdict=_feasible(A,b,tol,scale,np.isin(group,included));subsets.append(dict(groups=list(included),**verdict))
    full=subsets[-1];phase={}
    finite=np.isfinite(b)
    if np.any(np.isneginf(b)):
        phase=dict(status='unbounded_required_relaxation',objective_normalized=None)
    else:
        raw=np.column_stack((A[finite]/scale[finite,None],-np.ones(np.count_nonzero(finite))))
        result=linprog(np.r_[np.zeros(A.shape[1]),1.],A_ub=raw,b_ub=b[finite]/scale[finite],
            bounds=[(None,None)]*A.shape[1]+[(0,None)],method='highs',
            options={'primal_feasibility_tolerance':1e-9,'dual_feasibility_tolerance':1e-9})
        phase=dict(status=str(result.message),LP_status=int(result.status),objective_normalized=None)
        if result.success:
            residual=A[finite]@result.x[:-1]-b[finite];ids=np.flatnonzero(finite)
            worst=sorted(zip(ids,residual),key=lambda x:x[1]/scale[x[0]],reverse=True)[:12]
            phase.update(objective_normalized=float(result.x[-1]),delta=result.x[:-1].tolist(),
                largest_original_row_violations=[dict(name=names[i],group=groups[i],violation=float(max(0.,v)),
                    tolerance=float(tol[i]),scale_in_original_units=float(scale[i]),normalized_violation=float(max(0.,v/scale[i])))
                    for i,v in worst if v>tol[i]])
    infeasible=[set(s['groups']) for s in subsets if s['feasible'] is False]
    minimal=[sorted(s) for s in infeasible if not any(t<s for t in infeasible)]
    constant=[dict(name=names[i],group=groups[i],original_upper=float(b[i]) if np.isfinite(b[i]) else None,
        tolerance=float(tol[i]),coefficient_max_abs=0.) for i in range(len(b))
        if not np.any(A[i]) and b[i]<-tol[i]]
    return dict(schema='stage5-hard-diagnostic-v1',scope='affine analytical diagnostics only; not a physical impossibility or nonlinear-admission certificate',
        original_hard_problem=full,phase_one=phase,group_subsets=subsets,
        coarse_minimal_infeasible_group_sets=minimal,rows=len(b),variables=A.shape[1],
        constant_inconsistent_rows=constant,
        scaling='max(row norm times median torque limit, abs original upper, 1e-12); does not change exact feasible set',
        tolerances='original rows are unrelaxed in LP; declared original-unit tolerances only classify numeric witnesses',
        phase_one_witness_nonunique=True,
        interpretation='relaxed witness violations are not an IIS; use coarse subset feasibility to locate group conflicts',
        soft_slacks_included=False,controller_behavior_changed=False)


def save_problem(folder,problem,*,qp_data=None,metadata=None,solver_options=None):
    folder=Path(folder)
    arrays={k:getattr(problem,k) for k in ('nominal','previous','magnitude_limits','slew_limits_Nm_s','hard_A','hard_upper','hard_tolerances')}
    allowed={'soft_A','soft_upper','normalizers','slack_weights','H','g','soft_tolerances','soft_enabled'}
    extra={}
    if qp_data is not None:
        if set(qp_data)-allowed:raise ValueError('unsupported saved QP data')
        for k,v in qp_data.items():
            if k in ('soft_tolerances','soft_enabled') and v is None:continue
            if k=='soft_enabled':
                a=np.asarray(v)
                if a.dtype.kind!='b' or a.shape!=np.asarray(qp_data['soft_upper']).shape:
                    raise ValueError('saved soft activity requires matching Boolean flags')
            else:a=np.asarray(v,dtype=float)
            if not np.all(np.isfinite(a)):raise ValueError('finite saved QP arrays required')
            extra[k]=a
        arrays.update(extra)
    record=dict(schema='stage5-hard-problem-v1',dt=problem.dt,hard_names=problem.hard_names,
        hard_groups=problem.hard_groups,torque_tolerance_Nm=problem.torque_tolerance_Nm,
        qp_keys=list(extra),solver_options=solver_options or {},metadata=metadata or {})
    encoded=json.dumps(record,indent=2,allow_nan=False)+'\n'
    folder.mkdir(parents=True,exist_ok=False)
    np.savez_compressed(folder/'problem.npz',**arrays)
    (folder/'problem.json').write_text(encoded)
    return folder


def load_problem(folder):
    folder=Path(folder);record=json.loads((folder/'problem.json').read_text())
    if record['schema']!='stage5-hard-problem-v1':raise ValueError('unsupported saved problem schema')
    with np.load(folder/'problem.npz',allow_pickle=False) as z:
        p=HardProblem(**{k:z[k].copy() for k in ('nominal','previous','magnitude_limits','slew_limits_Nm_s','hard_A','hard_upper','hard_tolerances')},
            dt=record['dt'],hard_names=tuple(record['hard_names']),hard_groups=tuple(record['hard_groups']),
            torque_tolerance_Nm=record['torque_tolerance_Nm'])
        qp={k:z[k].copy() for k in record['qp_keys']}
    return p,qp,record


def replay_saved_qp(folder,*,max_iter=30000):
    from .dual_candidate_qp import solve_candidate
    p,qp,record=load_problem(folder)
    needed={'soft_A','soft_upper','normalizers','slack_weights','H'}
    if not needed<=set(qp):raise ValueError('complete original soft/objective data were not saved')
    options=dict(record['solver_options']);options.update(max_iter=max_iter,
        hard_tolerances=p.hard_tolerances,torque_tolerance=p.torque_tolerance_Nm)
    if 'soft_tolerances' in qp:options['soft_tolerances']=qp.pop('soft_tolerances')
    if 'soft_enabled' in qp:options['soft_enabled']=qp.pop('soft_enabled')
    if 'g' in qp:options['g']=qp.pop('g')
    return solve_candidate(p.nominal,p.previous,p.magnitude_limits,p.slew_limits_Nm_s,p.dt,
        p.hard_A,p.hard_upper,qp['soft_A'],qp['soft_upper'],qp['normalizers'],qp['slack_weights'],qp['H'],**options)


def main(argv=None):
    p=argparse.ArgumentParser();p.add_argument('folder');p.add_argument('--out');a=p.parse_args(argv)
    problem,_,_=load_problem(a.folder);result=diagnose_hard_rows(problem);encoded=json.dumps(result,indent=2,allow_nan=False)+'\n'
    if a.out:Path(a.out).write_text(encoded)
    else:print(encoded,end='')


if __name__=='__main__':main()
