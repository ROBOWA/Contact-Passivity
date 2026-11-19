"""Causal human-force-estimate sensitivity at ONE audited actual Track state.

Candidate-only paired study, not another applied closed-loop trajectory and
not an installed robust estimator.  Current/past force samples are corrupted;
the QP predictor uses their causal 1ms finite-difference FOH. The original
native force program is used only by the independent physical/account gate.
"""
from dataclasses import replace
from pathlib import Path
from time import perf_counter
import argparse,hashlib,json,shutil,subprocess

import mujoco
import numpy as np

from .common_brake import BrakeConfig
from .compliant_yield import apply_torque_limits
from .dual_fast_step import FastLimits,snapshot_signature,model_signature
from .dual_ledger import LedgerConfig
from .oracle_physics import integration_state
from .stage5_wrench import DirectSmoothWrench,DirectWrenchSample,DirectFastReplay,DirectCommonBrakeRollout
from .stage9_candidate import realized_candidate
from .stage10_sensing import tick_noise,normal_sensor_adapter
from .stage10_stress_inputs import StressCase
from . import stage10_stress_core as core


class CausalHumanFOHPredictor(DirectFastReplay):
    """Single current estimate + past-sample derivative, no future observations."""
    def __init__(self,sim,hand,epoch,force_estimate,force_rate_estimate,*,limits=FastLimits()):
        super().__init__(sim,hand=hand,normal_time_scale=1.05,limits=limits)
        self.epoch=float(epoch);self.estimate=np.asarray(force_estimate,float).copy()
        self.rate=np.asarray(force_rate_estimate,float).copy()
        if (self.estimate.shape!=(3,) or self.rate.shape!=(3,) or
                not np.isfinite(self.estimate).all() or not np.isfinite(self.rate).all()):
            raise ValueError('finite current force/rate vectors required')
        self.estimate.setflags(write=False);self.rate.setflags(write=False)

    def _sample(self,data,t,point,velocity):
        if float(t)<self.epoch-1e-10:raise ValueError('FOH predictor queried before its causal estimate epoch')
        force=self.estimate+(float(t)-self.epoch)*self.rate
        return DirectWrenchSample(float(t),np.asarray(point).copy(),np.asarray(velocity).copy(),
            force.copy(),self.rate.copy(),1.,0.,'current_active_causal_FOH','world')

    def local_power_rows(self,snapshot,nominal,theta_qp,*args,**kw):
        return super().local_power_rows(snapshot,nominal,theta_qp,(4.,4.),200.)


def _write(path,obj):
    def convert(v):
        if isinstance(v,np.ndarray):return v.tolist()
        if isinstance(v,np.generic):return v.item()
        if isinstance(v,Path):return str(v)
        raise TypeError(type(v).__name__)
    Path(path).write_text(json.dumps(obj,default=convert,indent=2,allow_nan=False)+'\n')


def reconstruct_actual(folder,tick_index=57):
    """Reproduce accepted native commands/controller memory, no new QP solve."""
    folder=Path(folder);report=json.loads((folder/'summary.json').read_text())
    ticks=json.loads((folder/'ticks.json').read_text());case=StressCase(**report['case'])
    if not(0<=tick_index<len(ticks)):raise ValueError('selected actual logged Track tick required')
    sim=core.load_source(report['source_record']);hand=DirectSmoothWrench.from_dict(report['force_profile'])
    core.observer(sim,LedgerConfig(**report['ledger_initial']),hand)
    common=DirectCommonBrakeRollout(sim,hand=hand,config=BrakeConfig(strategy='yield_damping'))
    with np.load(folder/'physical_log.npz') as native:
        for k in range(tick_index):
            r=ticks[k]
            if r['mode']!='Track':raise ValueError('source prefix must actually remain Track')
            requested,ctrl=core.nominal(sim,core.state(sim),common,case,normal_sensor_adapter)
            if not np.array_equal(requested,np.asarray(r['requested_Nm'])):
                raise RuntimeError('reconstructed actual nominal/controller state differs')
            tau=np.asarray(r['qp']['torque_Nm']);ctrl.filter_intervened=bool(np.max(abs(tau-requested))>1e-10)
            core.held_advance(sim,tau,ctrl)
            observed=sim.power_observer.rows[-4:]
            for j,a in enumerate(observed):
                i=4*k+j
                for key in ('q','qvel','tau_a','human_force','human_point','P_a','p_H','b_E','B_H','task_force'):
                    if not np.array_equal(np.asarray(a[key]),native[key][i]):
                        raise RuntimeError('actual-source replay mismatch '+key+' at native '+str(i))
    current=core.state(sim);r=ticks[tick_index]
    requested,ctrl=core.nominal(sim,current,common,case,normal_sensor_adapter)
    if not np.array_equal(requested,np.asarray(r['requested_Nm'])):raise RuntimeError('selected actual nominal mismatch')
    nominal=apply_torque_limits(requested,current.previous,sim.arm.torque_limit,
        np.asarray(FastLimits().slew_Nm_s),.001)
    return sim,hand,current,nominal,np.asarray(r['theta_qp_J']),dict(source=report['artifact_dir'],
        source_summary_sha256=core.sha(folder/'summary.json'),selected_tick_index=tick_index,
        actual_time_s=float(sim.data.time),actual_phase_rad=r['phase'],
        actual_snapshot_sha256=snapshot_signature(current),exact_replayed_native_rows=4*tick_index,
        all_selected_physical_and_full_controller_nominal_replay_equal=True)


def run(out,pilot,tick_index=57):
    out=Path(out);out.mkdir(parents=True,exist_ok=False);began=perf_counter()
    frozen=out/'sources_at_start';frozen.mkdir()
    hashes={}
    for p in sorted(Path(__file__).parent.glob('*.py')):
        shutil.copyfile(p,frozen/p.name);hashes[p.name]=dict(bytes=p.stat().st_size,sha256=core.sha(frozen/p.name))
    _write(out/'source_manifest.json',hashes)
    sim,hand,snapshot,nominal,theta,source=reconstruct_actual(pilot,tick_index)
    limits=replace(FastLimits(),force_low_N=6.)
    truth=DirectFastReplay(sim,hand=hand,sim_truth=True,limits=limits)
    d,point,velocity,true_force=truth.evaluate(snapshot);epoch=float(d.time)
    true_sample=hand.sample(epoch,point,velocity);prev_sample=hand.sample(epoch-.001,point,velocity)
    if true_sample.branch!='plateau' or prev_sample.branch!='plateau':
        raise ValueError('selected current and previous samples must be actual plateau, no derivative-confound')
    config=core.stress_config();rows=[]
    for sigma in (0.,.1,.3,.6):
        for seed in (17,29):
            epsilon=tick_noise(epoch,sigma,seed);previous_epsilon=tick_noise(epoch-.001,sigma,seed)
            direction=np.asarray(hand.direction)
            measured=true_force+epsilon*direction
            past_measured=prev_sample.force+previous_epsilon*direction
            rate=(measured-past_measured)/.001
            predictor=CausalHumanFOHPredictor(sim,hand,epoch,measured,rate,limits=limits)
            force_row_A,force_row_upper,soft=predictor.local_power_rows(snapshot,nominal,theta)
            verified,qp,reason=realized_candidate(sim,snapshot,nominal,hand,theta,predictor,truth)
            cert=None;native=None;prediction=None
            if qp.get('torque_Nm') is not None:
                torque=np.asarray(qp['torque_Nm']);native=truth.replay(snapshot,torque);prediction=predictor.replay(snapshot,torque)
                if reason is None:cert=core.certificate(sim,hand,[torque],config)
            decision=(('hard_infeasible_pending_independent_LP' if qp['status'] in ('hard_affine_infeasible','hard_actuator_bounds_infeasible') else 'numerical_solver_failure') if qp.get('torque_Nm') is None else
                'native_prefix_rejected' if reason else 'successor_rejected' if cert is not None and not cert.feasible else
                'candidate_admissible_not_applied')
            row=dict(case_id=f'human_estimate_{sigma:g}N_seed{seed}',sigma_N=sigma,seed=seed,
                evidence_kind='SAME_STATE_CANDIDATE_ONLY',applied=False,current_measurement_time_s=epoch,
                past_measurement_time_s=epoch-.001,maximum_measurement_time_s=epoch,
                true_force_N=true_force,estimated_force_N=measured,force_error_N=measured-true_force,
                true_force_rate_N_s=true_sample.force_rate,estimated_force_rate_N_s=rate,
                scalar_current_error_N=epsilon,scalar_past_error_N=previous_epsilon,
                true_pH_W=-float(true_force@velocity),estimated_pH_W=-float(measured@velocity),
                velocity_m_s=velocity,theta_qp_J=theta,balances_J=snapshot.balances,
                status=qp['status'],candidate_reason=reason,decision=decision,
                delta_peak_Nm=qp.get('delta_peak_Nm'),slack=qp.get('slack'),
                soft_intercepts=force_row_upper,soft_model=soft,active_hard_rows=qp.get('active_rows'),
                active_soft_rows=qp.get('active_soft_rows'),native_reasons=None if native is None else native.reasons,
                native_limiting_row=qp.get('verifier_limiting_row'),
                successor_feasible=None if cert is None else cert.feasible,
                successor_first_failure=None if cert is None else cert.first_failure,
                numerical_attempt_statuses=[a['status'] for a in qp.get('solver_attempts',[])],
                solve_s=qp.get('solve_s'),verification_s=qp.get('verification_s'))
            if native is not None and prediction is not None:
                row.update(actual_counterfactual_prefix_debit_J=native.trace['debit'],
                    estimated_prefix_debit_J=prediction.trace['debit'],
                    prefix_debit_error_max_J=float(abs(native.trace['debit']-prediction.trace['debit']).max()),
                    native_counterfactual_force_range_N=[float(native.trace['Fn'].min()),float(native.trace['Fn_end'].max())],
                    native_counterfactual_min_banks_J=native.trace['balances'].min(axis=0))
            if qp.get('status') in ('hard_affine_infeasible','hard_actuator_bounds_infeasible','level1_solver_failure'):
                linear=predictor.linearize(snapshot,nominal)
                from .stage5_feasibility import HardProblem,diagnose_hard_rows
                problem=HardProblem(nominal,snapshot.previous,sim.arm.torque_limit,np.asarray(limits.slew_Nm_s),.001,
                    linear['hard_A'],linear['hard_upper'],tuple(linear['hard_names']),linear['hard_tolerances'])
                row['independent_hard_diagnostic']=diagnose_hard_rows(problem)
                feasible=row['independent_hard_diagnostic']['original_hard_problem']['feasible']
                if qp['status'] in ('hard_affine_infeasible','hard_actuator_bounds_infeasible'):
                    row['decision']=('confirmed_hard_polyhedron_empty' if feasible is False else
                        'numerical_misclassification_hard_feasible' if feasible is True else 'hard_status_numerically_ambiguous')
            caseout=out/row['case_id'];caseout.mkdir();_write(caseout/'qp.json',qp);_write(caseout/'summary.json',row)
            rows.append(row)
            _write(out/'progress.json',dict(rows=rows,completed=len(rows),total=8))
            print(json.dumps(dict(case_id=row['case_id'],decision=row['decision'],status=qp['status'])),flush=True)
    result=dict(source=source,source_git_head=subprocess.check_output(['git','rev-parse','HEAD'],text=True).strip(),
        model_sha256=model_signature(sim.model),rows=rows,wall_seconds=perf_counter()-began,
        known_contact=dict(body=hand.body,local_m=hand.local,activity='independent inclusive scheduled active plateau; not inferred from measured force or power',
            point_uncertainty_tested=False),
        no_physical_state_or_bank_mutation=bool(snapshot_signature(core.state(sim))==snapshot_signature(snapshot)),
        scope='causal current/past synthetic human-force FOH estimates; same-state candidate-only native prefix+joint successor; NOT applied controller or robust uncertainty bound')
    _write(out/'results.json',result);return result


def main(argv=None):
    p=argparse.ArgumentParser(description=__doc__);p.add_argument('--out',type=Path,required=True)
    p.add_argument('--pilot',type=Path,required=True);p.add_argument('--tick-index',type=int,default=57)
    a=p.parse_args(argv);run(a.out,a.pilot,a.tick_index)


if __name__=='__main__':main()
