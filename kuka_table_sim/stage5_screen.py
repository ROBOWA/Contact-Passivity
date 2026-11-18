"""Finite direct-wrench envelope SCREENING, not an applied supervisor study.

python -m kuka_table_sim.stage5_screen --out results/stage5-PROBE --probe
python -m kuka_table_sim.stage5_screen --out results/stage5-GRID --workers 2

Each row executes unfiltered nominal physical dynamics until 200 ms or the
FIRST violating native prefix. A separate original-model common backup starts
at 100 ms (or the last earlier valid full-fast boundary). It is a hypothetical
backup screen, never a claim that a supervisor applied it or saved the open
trajectory. Initial fixture budgets are explicit at each saved source sample.
"""
import argparse
from concurrent.futures import ProcessPoolExecutor,as_completed
from dataclasses import asdict,dataclass,replace
import hashlib,json
from pathlib import Path
import subprocess
from time import perf_counter

import mujoco
import numpy as np

from .circular_reference import make_circle_sim
from .common_brake import AugmentedBrakeState,BrakeConfig
from .compliant_yield import apply_torque_limits
from .continuous_demo import DemoConfig
from .dual_fast_step import FastSnapshot,FastLimits,model_signature,snapshot_signature
from .dual_ledger import DualLedger,LedgerConfig
from .energy_state import controller_bytes,controller_from_bytes
from .oracle_physics import integration_state,restore_state
from .stage5_wrench import DirectSmoothWrench,DirectFastReplay,DirectCommonBrakeRollout


SITES=dict(tool_tcp=('sphere_tool',(0.,0.,.137)),forearm=('link5',(0.,.04,.12)),
           intermediate=('link3',(0.,.045,.2155)))
WORLD_DIRECTIONS=dict(plusY=(0.,1.,0.),minusY=(0.,-1.,0.),plusX=(1.,0.,0.))


def _jsonable(value):
    if isinstance(value,np.ndarray):return value.tolist()
    if isinstance(value,np.generic):return value.item()
    if isinstance(value,dict):return {k:_jsonable(v) for k,v in value.items()}
    if isinstance(value,(list,tuple)):return [_jsonable(v) for v in value]
    return value


def _write(path,value):
    path.write_text(json.dumps(_jsonable(value),indent=2,allow_nan=False)+'\n')


def _sha(path):return hashlib.sha256(Path(path).read_bytes()).hexdigest()


@dataclass(frozen=True)
class ScreenCase:
    case_id: str
    phase_index: int
    site: str
    direction_name: str
    direction: tuple
    magnitude_N: float
    frame: str='world'
    massive: bool=False


def default_cases():
    rows=[]
    for phase in range(2):
        for site in SITES:
            for name,direction in WORLD_DIRECTIONS.items():
                for magnitude in [.02,.2,2.]:
                    rows.append(ScreenCase(f'p{phase}_{site}_{name}_world_{magnitude:g}N',
                        phase,site,name,direction,magnitude))
    for phase in range(2):
        for name,direction in WORLD_DIRECTIONS.items():
            rows.append(ScreenCase(f'p{phase}_forearm_{name}_body_0.2N',phase,
                'forearm',name,direction,.2,'body'))
    # Actual physical overloads, not merely hypothetical piY failures.
    for magnitude in [100.,500.]:
        rows.append(ScreenCase(f'p0_tool_tcp_minusZ_massive_{magnitude:g}N',0,
            'tool_tcp','minusZ',(0.,0.,-1.),magnitude,'world',True))
    return rows


def prepare_sources(folder,config=DemoConfig()):
    """Capture complete native/controller on-cycle samples once, at 12/15 s."""
    folder=Path(folder);folder.mkdir(parents=True,exist_ok=False)
    sim=make_circle_sim(record=False);records=[]
    for i,time_s in enumerate([12.,15.]):
        sim.advance(sim.steps_for(time_s-float(sim.data.time)))
        path=folder/f'phase{i}.npz'
        np.savez_compressed(path,state=integration_state(sim.model,sim.data),
            previous=sim.data.qfrc_actuator.copy(),controller=np.frombuffer(controller_bytes(sim.controller),np.uint8),
            n_steps=sim.n_steps,n_updates=sim.n_control_updates,q_home=sim.q_home)
        records.append(dict(phase_index=i,path=str(path.resolve()),sha256=_sha(path),
            actual_time_s=float(sim.data.time),circle_phase_rad=float(sim.controller.circle_phase),
            model_sha256=model_signature(sim.model)))
    _write(folder/'sources.json',dict(source='native unchanged circular task; complete integration/controller snapshots',
        input='no human during source capture',independent_initial_budget_per_case=True,
        stage4b_config=asdict(config),sources=records))
    return records


def _source(record):
    sim=make_circle_sim(record=False)
    if model_signature(sim.model)!=record['model_sha256'] or _sha(record['path'])!=record['sha256']:
        raise ValueError('source model or snapshot hash mismatch')
    with np.load(record['path'],allow_pickle=False) as z:
        restore_state(sim.model,sim.data,z['state']);sim.data.qfrc_actuator[:]=z['previous']
        sim.controller=controller_from_bytes(z['controller'].tobytes(),sim.model)
        sim.n_steps=int(z['n_steps']);sim.n_control_updates=int(z['n_updates']);sim.q_home=z['q_home'].copy()
    return sim


def _first_fast_failure(result):
    return (getattr(result,'first_violation',None) or
            dict(kind=result.reasons[0] if result.reasons else 'incomplete_native_step'))


def run_screen_case(case,source_record,out,config=DemoConfig(),*,open_s=.2,backup_at_s=.1):
    started=perf_counter();out=Path(out);out.mkdir(parents=True,exist_ok=False)
    sim=_source(source_record);t0=float(sim.data.time)
    body,local=SITES[case.site]
    wrench=DirectSmoothWrench(body,local,case.direction,case.magnitude_N,t0,.05,.10,case.frame)
    limits=replace(FastLimits(),force_low_N=config.Track_force_low_N)
    truth=DirectFastReplay(sim,hand=wrench,sim_truth=True,limits=limits)
    ledger_config=LedgerConfig(1.+config.b_E0_J,1.,config.B_H0_J,1.+config.b_E0_J,config.H_cap_J)
    state=FastSnapshot(integration_state(sim.model,sim.data),ledger_config.E_c0,ledger_config.B_H0,
        ledger_config.E_min,ledger_config.E_cap,ledger_config.H_cap,sim.data.qfrc_actuator.copy())
    initial=state;controller=sim.controller;parts=[];requests=[];commands=[];first=None
    checkpoints=[state];phase_values=[float(controller.circle_phase)]
    d,p0,v0,_=truth.evaluate(initial)
    world_direction=(wrench.direction if wrench.frame=='world' else
                     d.xmat[sim.model.body(body).id].reshape(3,3)@wrench.direction)
    dot=float(world_direction@v0);speed=float(np.linalg.norm(v0))
    cosine=dot/speed if speed else 0.
    orientation=('near_transverse' if abs(cosine)<=.25 else 'assisting' if dot>0 else 'opposing')
    for k in range(round(open_s/sim.timing.control_period)):
        data,*_=truth.evaluate(state)
        ctrl=controller_from_bytes(controller_bytes(controller),truth.model)
        try:request=ctrl.compute(data)
        except RuntimeError as exc:
            first=dict(kind='nominal_reference_exception',time_s=float(data.time),detail=str(exc));break
        actual=apply_torque_limits(request,state.previous,truth.arm.torque_limit,
            np.asarray(limits.slew_Nm_s),sim.timing.control_period)
        ctrl.filter_intervened=bool(np.max(abs(actual-request))>1e-10)
        result=truth.replay(state,actual,stop_on_first_violation=True)
        if not result.trace:
            first=_first_fast_failure(result);break
        parts.append(result.trace);commands.append(actual.copy());requests.append(request.copy())
        if not result.accepted or len(result.trace['t'])!=sim.timing.control_interval:
            first=_first_fast_failure(result);break
        ctrl.observe(truth.model,truth.data,float(result.trace['t'][-1]))
        controller=ctrl
        state=FastSnapshot(result.final_state.copy(),float(result.trace['E_c'][-1]),float(result.trace['balances'][-1,1]),
            state.E_min,state.E_cap,state.H_cap,result.trace['tau_a'][-1].copy())
        checkpoints.append(state);phase_values.append(float(ctrl.circle_phase))
    if not parts:
        raise RuntimeError('screen has no actual native prefix: '+repr(first))
    trace={key:np.concatenate([part[key] for part in parts]) for key in parts[0]}
    trace['debit']=initial.balances-trace['balances']
    # Independent same-quadrature settlement audit over ALL actual open samples.
    audit=DualLedger(ledger_config);settlement_error=0.
    for j in range(len(trace['t'])):
        audit.settle(sim.model.opt.timestep,P_a=float(trace['Pa'][j]),p_H=float(trace['pH'][j]))
        settlement_error=max(settlement_error,float(abs(np.array([audit.state.b_E,audit.state.B_H])-trace['balances'][j]).max()))
    backup_index=min(round(backup_at_s/sim.timing.control_period),len(checkpoints)-1)
    backup_source=checkpoints[backup_index]
    backup=DirectCommonBrakeRollout(sim,hand=wrench,config=BrakeConfig(yield_duration_s=config.yield_s))
    bd,*_=backup._evaluate(backup_source)
    plan=backup.plan(AugmentedBrakeState(backup_source,float(bd.time),task_mode='unfiltered-screen',
                                       task_phase_rad=phase_values[backup_index]))
    np.savez_compressed(out/'open_trace.npz',**trace,requested_torque_Nm=np.asarray(requests),
                        actual_fast_torque_Nm=np.asarray(commands))
    np.savez_compressed(out/'backup_source.npz',state=backup_source.state,previous=backup_source.previous,
        E_c=backup_source.E_c,B_H=backup_source.B_H,E_min=backup_source.E_min,
        E_cap=backup_source.E_cap,H_cap=backup_source.H_cap)
    if plan.trace:
        keys=['t','t_end','Pa','pH','balances','debit','spill','human_force','human_v','Fn','phase']
        np.savez_compressed(out/'backup_accounts.npz',**{key:plan.trace[key] for key in keys})
    dt=sim.model.opt.timestep;end=float(trace['t_end'][-1])
    metadata=dict(case_id=case.case_id,case=asdict(case),wrench=wrench.to_dict(),
        source=source_record,scope='original native unfiltered nominal + independent hypothetical common backup SCREEN',
        applied_supervisor=False,known_force_prescribed=True,start_g_zero=wrench.window(t0)[0]==0.,
        initial_fixture_balances_J=initial.balances,initial_E_c_J=initial.E_c,
        initial_human_point_m=p0,initial_human_velocity_m_s=v0,initial_world_direction=world_direction,
        initial_unit_force_dot_velocity_m_s=dot,initial_direction_cosine=cosine,
        orientation_class=orientation,near_transverse_cosine_tolerance=.25,
        initial_power_sign=('input_recharge' if dot>0 else 'outgoing_drain' if dot<0 else 'zero'),
        open_complete=first is None,actual_native_prefix_s=end-t0,actual_native_samples=len(trace['t']),
        first_violation=first,minimum_balances_J=trace['balances'].min(axis=0),
        maximum_prefix_debits_J=np.maximum(0.,trace['debit'].max(axis=0)),
        final_balances_J=trace['balances'][-1],human_outgoing_work_J=audit.work_h,
        human_positive_outgoing_work_J=float(np.maximum(trace['pH'],0).sum()*dt),
        motor_work_J=audit.work_a,spill_J=trace['spill'].sum(axis=0),
        force_impulse_world_Ns=trace['human_force'].sum(axis=0)*dt,
        magnitude_impulse_Ns=float(np.linalg.norm(trace['human_force'],axis=1).sum()*dt),
        analytic_magnitude_impulse_Ns=wrench.magnitude_impulse(t0,end),
        maximum_human_force_N=float(np.linalg.norm(trace['human_force'],axis=1).max()),
        maximum_human_speed_m_s=float(np.linalg.norm(trace['human_v'],axis=1).max()),
        maximum_joint_speed_rad_s=float(abs(trace['v']).max()),
        task_force_range_N=[float(min(trace['Fn'].min(),trace['Fn_end'].min())),float(max(trace['Fn'].max(),trace['Fn_end'].max()))],
        max_power_crosscheck_error_W=float(abs(trace['power_identity_error']).max()),
        max_settlement_replay_error_J=settlement_error,ledger_closure_J=audit.closure(),
        predictor_solref_s=.021,plant_solref_s=.020,predictor_not_used_for_this_screen=True,
        zero_dissipation_credit=True,no_in_run_resets=True,
        backup=dict(scope='hypothetical independent paired trajectory, NOT applied to open run',
            checkpoint_fast_index=backup_index,time_s=float(bd.time),feasible=plan.feasible,
            first_failure=plan.first_failure,reserves_J=plan.reserves_J,metadata=plan.metadata,
            wall_seconds=plan.seconds),wall_seconds=perf_counter()-started)
    metadata['magnitude_impulse_error_Ns']=metadata['magnitude_impulse_Ns']-metadata['analytic_magnitude_impulse_Ns']
    _write(out/'summary.json',metadata)
    _write(out/'artifacts.json',{p.name:dict(bytes=p.stat().st_size,sha256=_sha(p)) for p in sorted(out.iterdir()) if p.is_file()})
    return metadata


def _job(payload):return run_screen_case(*payload[:4],**payload[4])


def _csv(path,rows):
    import csv
    names=['case_id','phase_index','site','frame','magnitude_N','direction_name','open_complete','actual_native_prefix_s',
        'first_violation','backup_feasible','R_E_J','R_H_J','minimum_b_E_J','minimum_B_H_J',
        'pH_positive_work_J','max_power_crosscheck_error_W','ledger_error_J','magnitude_impulse_Ns','wall_seconds']
    with path.open('w',newline='') as file:
        writer=csv.DictWriter(file,fieldnames=names);writer.writeheader()
        for r in rows:
            writer.writerow(dict(case_id=r['case_id'],phase_index=r['case']['phase_index'],site=r['case']['site'],
                frame=r['case']['frame'],magnitude_N=r['case']['magnitude_N'],direction_name=r['case']['direction_name'],
                open_complete=r['open_complete'],actual_native_prefix_s=r['actual_native_prefix_s'],
                first_violation=json.dumps(r['first_violation'],sort_keys=True),backup_feasible=r['backup']['feasible'],
                R_E_J=r['backup']['reserves_J'][0],R_H_J=r['backup']['reserves_J'][1],
                minimum_b_E_J=r['minimum_balances_J'][0],minimum_B_H_J=r['minimum_balances_J'][1],
                pH_positive_work_J=r['human_positive_outgoing_work_J'],max_power_crosscheck_error_W=r['max_power_crosscheck_error_W'],
                ledger_error_J=max(abs(x) for x in r['ledger_closure_J']),
                magnitude_impulse_Ns=r['magnitude_impulse_Ns'],wall_seconds=r['wall_seconds']))


def main(argv=None):
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--out',required=True,type=Path);parser.add_argument('--workers',type=int,default=1)
    parser.add_argument('--source-cache',type=Path);parser.add_argument('--probe',action='store_true')
    parser.add_argument('--case-ids',help='comma-separated stable case IDs')
    args=parser.parse_args(argv);args.out.mkdir(parents=True,exist_ok=False);started=perf_counter()
    config=DemoConfig()
    sources=(json.loads((args.source_cache/'sources.json').read_text())['sources'] if args.source_cache else
             prepare_sources(args.out/'sources',config))
    cases=default_cases()
    if args.probe:
        ids={'p0_forearm_plusY_world_0.2N','p1_forearm_plusY_body_0.2N',
             'p0_tool_tcp_minusZ_massive_100N','p0_tool_tcp_minusZ_massive_500N'}
        cases=[case for case in cases if case.case_id in ids]
    if args.case_ids:
        ids=set(args.case_ids.split(','));cases=[case for case in cases if case.case_id in ids]
        if {case.case_id for case in cases}!=ids:raise ValueError('unknown case ID requested')
    if not cases or args.workers<1:raise ValueError('nonempty cases and positive worker count required')
    _write(args.out/'configuration.json',dict(stage4b_config=asdict(config),sites=SITES,
        cases=[asdict(c) for c in cases],source_head=subprocess.check_output(['git','rev-parse','HEAD'],text=True).strip(),
        scope='SCREEN ONLY, no applied supervisor',workers=args.workers))
    payloads=[(case,sources[case.phase_index],args.out/case.case_id,config,{}) for case in cases]
    rows=[]
    if args.workers==1:
        for payload in payloads:
            row=_job(payload);rows.append(row)
            print(json.dumps(dict(case=row['case_id'],open_complete=row['open_complete'],first=row['first_violation'],
                                  backup_feasible=row['backup']['feasible'])),flush=True)
            _write(args.out/'checkpoint.json',dict(completed=len(rows),total=len(cases),last=row['case_id']))
    else:
        with ProcessPoolExecutor(max_workers=args.workers) as pool:
            futures=[pool.submit(_job,payload) for payload in payloads]
            for future in as_completed(futures):
                row=future.result();rows.append(row)
                print(json.dumps(dict(case=row['case_id'],open_complete=row['open_complete'],first=row['first_violation'],
                                      backup_feasible=row['backup']['feasible'])),flush=True)
                _write(args.out/'checkpoint.json',dict(completed=len(rows),total=len(cases),last=row['case_id']))
    rows.sort(key=lambda row:row['case_id']);_csv(args.out/'screen.csv',rows)
    failures=[row for row in rows if row['first_violation'] and row['first_violation']['kind'] in
              ('physical_prefix','controller_floor','human_floor','unexpected_contact')]
    summary=dict(scope='deterministic original-native SCREEN; not applied supervisor acceptance',rows=len(rows),
        open_complete=sum(r['open_complete'] for r in rows),actual_open_first_violations=len(failures),
        actual_massive_open_failures=sum(r['case']['massive'] for r in failures),
        feasible_hypothetical_backups=sum(r['backup']['feasible'] for r in rows),
        max_power_crosscheck_error_W=max(r['max_power_crosscheck_error_W'] for r in rows),
        wall_seconds=perf_counter()-started,cases=[r['case_id'] for r in rows])
    _write(args.out/'summary.json',summary);print(json.dumps(summary),flush=True)
    return 0


if __name__=='__main__':raise SystemExit(main())
