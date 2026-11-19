"""Bounded from-admission closure runs, current policy and branch capture.

No controller/solver/physical limits are edited here. Capture wraps the actual
chronological runner; failed prospective prefixes remain separate from native
execution. Every output directory must be new.
"""
from __future__ import annotations

import argparse
from contextlib import contextmanager
import csv
import hashlib
import json
from pathlib import Path

import numpy as np

from . import stage10_stress_core as core
from .energy_state import controller_bytes
from .qp_audit_experiments import run_one
from .stage5_wrench import DirectFastReplay
from .continuous_demo import write


BASE=Path('results/stage10_stress_20261119/force_axes')
JOBS={
    'A_tool':BASE/'grid_v1/applied/same_world_tool_tcp_plusY_2N',
    'A_middle':BASE/'grid_v1/applied/same_world_intermediate_plusY_2N',
    'A_tangent':BASE/'direction_supplement/applied/actual_tangent_plus_2N',
    'native_rejection':BASE/'grid_v1/applied/opposing_forearm_2N',
    'watchdog':Path('results/stage10_stress_20261119/model_axes/speed_repro_v1/speed_1.5x_p0'),
}


def digest(path):return hashlib.sha256(Path(path).read_bytes()).hexdigest()


class BranchCapture:
    """Observe existing return values, storing evidence outside measured run."""
    def __init__(self):self.roots=[];self.active=None;self.candidate=None

    def __enter__(self):
        self.old_plan=core.plan_prefix;self.old_candidate=core.realized_candidate
        self.old_native=DirectFastReplay.replay
        def plan(sim,hand,count,thetas,case,config,**kwargs):
            root=dict(snapshot=core.state(sim),controller_blob=controller_bytes(sim.controller),
                requested_steps=count,hand=hand.to_dict(),decisions=[],result=None)
            self.roots.append(root);previous=self.active;self.active=root
            try:
                value,error=self.old_plan(sim,hand,count,thetas,case,config,**kwargs)
                root['result']=error;return value,error
            finally:self.active=previous
        def candidate(sim,snapshot,nominal,hand,theta,predictor,truth,**kwargs):
            item=dict(snapshot=snapshot,nominal=np.asarray(nominal).copy(),theta=np.asarray(theta).copy(),native=[])
            previous=self.candidate;self.candidate=item
            try:
                result,row,reason=self.old_candidate(sim,snapshot,nominal,hand,theta,predictor,truth,**kwargs)
                item.update(row=row,reason=reason)
                if self.active is not None:self.active['decisions'].append(item)
                return result,row,reason
            finally:self.candidate=previous
        def native(obj,snapshot,torque,**kwargs):
            result=self.old_native(obj,snapshot,torque,**kwargs)
            if self.candidate is not None and obj.sim_truth:
                self.candidate['native'].append(result)
            return result
        core.plan_prefix=plan;core.realized_candidate=candidate;DirectFastReplay.replay=native
        return self

    def __exit__(self,*exc):
        core.plan_prefix=self.old_plan;core.realized_candidate=self.old_candidate
        DirectFastReplay.replay=self.old_native

    def save(self,out,archive):
        out=Path(out);out.mkdir(exist_ok=False)
        root=next((x for x in self.roots if x['result'] and x['result'].get('stage')=='candidate'),None)
        if root is None:
            value=dict(candidate_rejection_observed=False,roots=len(self.roots))
            write(out/'summary.json',value);return value
        decisions=root['decisions'];failed=next(x for x in decisions if x['reason'])
        actual=root['snapshot'];s=failed['snapshot']
        arrays=dict(actual_root_state=actual.state,actual_root_previous=actual.previous,
            actual_root_balances=actual.balances,actual_root_controller_blob=np.frombuffer(root['controller_blob'],dtype=np.uint8),
            failed_state=s.state,failed_previous=s.previous,failed_balances=s.balances,
            failed_nominal=failed['nominal'],theta_schedule=np.asarray([x['theta'] for x in decisions]),
            all_prospective_states=np.asarray([x['snapshot'].state for x in decisions]),
            all_prospective_previous=np.asarray([x['snapshot'].previous for x in decisions]),
            accepted_uncommitted_torques=np.asarray([x['row']['torque_Nm'] for x in decisions if x['reason'] is None]).reshape(-1,7))
        for i,native in enumerate(failed['native']):
            for k,v in native.trace.items():arrays[f'failed_native_{i}__{k}']=v
        np.savez_compressed(out/'first_branch.npz',**arrays)
        table=[]
        for item in decisions:
            snap=item['snapshot'];row=item['row']
            table.append(dict(branch='uncommitted_future',simulation_time_s=float(snap.state[0]),
                root_actual_time_s=float(actual.state[0]),qdot7_rad_s=None,
                previous_tau7_Nm=float(snap.previous[6]),nominal_tau7_Nm=float(item['nominal'][6]),
                candidate_tau7_Nm=None if row.get('torque_Nm') is None else float(row['torque_Nm'][6]),
                status=row['status'],reason=item['reason'],native_validation_calls=len(item['native']),
                active_soft_rows=row.get('active_soft_rows',[])))
        # Full qvel comes independently from restoration below, not assumed
        # offsets in MuJoCo's augmented integration-state vector.
        sim=core.load_source(json.loads((Path(archive)/'summary.json').read_text())['source_record'])
        from .oracle_physics import restore_state
        for item,row in zip(decisions,table):
            restore_state(sim.model,sim.data,item['snapshot'].state);row['qdot7_rad_s']=float(sim.data.qvel[6])
        with (out/'branch_timeline.csv').open('w',newline='') as f:
            writer=csv.DictWriter(f,fieldnames=list(table[0]));writer.writeheader();writer.writerows(table)
        attempts=json.loads((Path(archive)/'attempts.json').read_text())
        historical=next((a for a in attempts if a.get('stage')=='candidate'),None)
        comparison=dict(historical_first=historical,current_first=root['result'])
        if historical and historical.get('diagnostic_path'):
            old=Path(historical['diagnostic_path'])/'state.npz'
            if old.exists():
                with np.load(old,allow_pickle=False) as z:
                    comparison.update(exact_failed_state_byte_parity=s.state.tobytes()==z['state'].tobytes(),
                        failed_state_max_abs_error=float(abs(s.state-z['state']).max()),
                        previous_max_abs_error=float(abs(s.previous-z['previous']).max()))
        native_info=[dict(accepted=n.accepted,reasons=n.reasons,seconds=n.seconds,
            Fn_range_N=None if not n.trace else [float(n.trace['Fn'].min()),float(n.trace['Fn'].max())],
            Fn_endpoint_max_N=None if not n.trace else float(n.trace['Fn_end'].max())) for n in failed['native']]
        value=dict(schema='current-from-admission-first-rejection-v1',candidate_rejection_observed=True,
            actual_admission_time_s=float(actual.state[0]),failed_prospective_time_s=float(s.state[0]),
            accepted_uncommitted_steps=len(decisions)-1,reason=failed['reason'],status=failed['row']['status'],
            failed_QP=failed['row'],native_validation=native_info,historical_comparison=comparison,
            input=root['hand'],scope='Current no-positive-floor/no-TCP-gate legacy-accounting fixture from original archived admission; discarded proposals never executed',
            hashes={p.name:digest(p) for p in out.iterdir() if p.is_file()})
        write(out/'summary.json',value);return value


def run(job,out):
    archive=JOBS[job];out=Path(out)
    changes=(dict(fault='qp_timeout',case_id='closure_explicit_virtual_watchdog')
        if job=='watchdog' else None)
    with BranchCapture() as capture:
        result=run_one(archive,out,speed_enabled=False,track_s=.24,profile=True,case_changes=changes)
    branch=capture.save(out/'first_rejection',archive)
    task_completed=bool(result.get('Track_duration_s',0)>=.24-1e-10 and result.get('final_mode')=='Track')
    result.update(job=job,verified_protection=bool(result['outcome']=='pass'),task_Track_completed=task_completed,
        first_branch=str((out/'first_rejection/summary.json').resolve()),
        actual_admission_s=branch.get('actual_admission_time_s'),rejected_forecast_s=branch.get('failed_prospective_time_s'),
        rejection_reason=branch.get('reason'),fault_injection=job=='watchdog',
        failure_frequency_scope=('single explicitly injected virtual watchdog dispatch, not natural timing failure'
            if job=='watchdog' else 'single deterministic natural fixture; no statistical failure frequency'))
    write(out/'closure_summary.json',result)
    write(out/'closure_manifest.json',dict(files=[dict(path=str(p.resolve()),bytes=p.stat().st_size,sha256=digest(p))
        for p in out.rglob('*') if p.is_file() and p.name not in ('closure_manifest.json',)]))
    print(json.dumps({k:result.get(k) for k in ('job','verified_protection','task_Track_completed','Track_duration_s','actual_admission_s','rejected_forecast_s','rejection_reason','min_bE_J','min_BH_J')}))
    return result


if __name__=='__main__':
    p=argparse.ArgumentParser(description=__doc__);p.add_argument('--job',choices=tuple(JOBS),required=True)
    p.add_argument('--out',type=Path,required=True);a=p.parse_args();run(a.job,a.out)
