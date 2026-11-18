"""Isolated old/new contact-onset history, retaining the native rejected prefix.

The archived actual endpoint is never inserted into a continuous demonstration.
The failed legacy step is replay evidence, not an actually dispatched command.
"""
from dataclasses import asdict,replace
import argparse,json
from pathlib import Path
from time import perf_counter
import numpy as np


def diagnose(source,anchor,out):
    from .stage8_recovery_anchor import reconstruct_anchor,transaction_fingerprint
    from .continuous_demo import (private_clone,state,physical_nominal,advance_private,
        Predictor,write)
    from .common_brake import CommonBrakeRollout,BrakeConfig
    from .compliant_yield import requested_yield_torque,apply_torque_limits
    from .dual_fast_step import FastReplay,snapshot_signature
    from .recover_reference import RecoverCircularForceController,RecoveryConfig,tcp_kinematics
    from .demo_recovery import refill_wait_steps,prepare_recovery
    out=Path(out);out.mkdir(parents=True,exist_ok=False);began=perf_counter()
    (out/'executed_source.py').write_bytes(Path(__file__).read_bytes())
    a=reconstruct_anchor(source,anchor,output=out/'anchor_reconstruction.json')
    sim,base,manager,config,cache=(a[k] for k in ('sim','program','manager','config','cache'))
    records={}
    for name,rc in (('legacy',RecoveryConfig(connector_duration_s=1.2,force_ramp_s=1.2)),
                    ('capture',RecoveryConfig(connector_duration_s=1.2,force_ramp_s=1.2,
                        pose_capture_s=.6,approach_speed_scale=.4))):
        before=transaction_fingerprint(sim,manager)
        branch=private_clone(sim,base)
        common=CommonBrakeRollout(branch,hand=base,config=BrakeConfig(yield_duration_s=config.yield_s))
        truth=FastReplay(branch,hand=base,sim_truth=True,limits=common.config.limits)
        predictor=Predictor(branch,hand=base,normal_time_scale=1.05,limits=common.config.limits,config=config)
        wait=refill_wait_steps(config.B_target_J-state(sim).B_H,config.transfer_rate_J_s)+config.first_payment_delay_steps
        rows=[];native=[];creation=None;first_touch=None;failure=None
        for k in range(wait+4500):
            s=state(branch);t=float(branch.data.time);ctrl=None
            d,*_=common._evaluate(s)
            if k<wait:
                request=requested_yield_torque(branch.model,d,branch.arm);status='RefillWait'
            else:
                if creation is None:
                    branch.controller=RecoverCircularForceController.from_controller(branch.controller,d,config=rc)
                    creation=t
                request,ctrl=physical_nominal(branch,s,common);status=ctrl.recovery_status
            tau=apply_torque_limits(request,s.previous,branch.arm.torque_limit,
                                   np.asarray(common.config.limits.slew_Nm_s),.001)
            tip=branch.model.geom('tool_tip').id;table=branch.model.geom('tabletop').id
            normal=d.geom_xmat[table].reshape(3,3)[:,2]
            top=d.geom_xpos[table]+normal*branch.model.geom_size[table,2]
            gap=float((d.geom_xpos[tip]-top)@normal-branch.model.geom_size[tip,0])
            kin=tcp_kinematics(branch.model,d,branch.controller.tcp)
            tr=truth.replay(s,tau);pr=predictor.replay(s,tau)
            row=dict(t_s=t,status=status,clearance_m=gap,actual_x=kin[0],actual_v=kin[1],actual_a=kin[2],
                native_force_N=tr.trace['Fn'],endpoint_force_N=tr.trace['Fn_end'],
                native_valid=tr.accepted,predictor_valid=pr.accepted,
                actual_previous_torque_Nm=s.previous,requested_torque_Nm=request,realized_torque_Nm=tau,
                requested_change_Nm=request-s.previous,realized_change_Nm=tau-s.previous,
                processing_gap_Nm=tau-request,sample_snapshot_sha256=snapshot_signature(s))
            if ctrl is not None:
                row.update(reference_x=ctrl.x_d,reference_v=ctrl.v_d,reference_a=ctrl.a_d,
                    force_state=dict(f_n=ctrl.f_n,f_d=ctrl.f_d,f_cmd=ctrl.f_cmd,f_int=ctrl.f_int,
                        w_pos=ctrl.w_pos,w_blend=ctrl.w_blend),orientation_error=ctrl.e_o,
                    q_home_reference=ctrl.q_home,quat_reference=ctrl.quat_d,
                    normal_reference=np.asarray(ctrl.normal_traj(t)))
            rows.append(row);native.append(tr.trace)
            nonzero=np.flatnonzero(tr.trace['Fn']>0)
            if first_touch is None and len(nonzero):
                j=int(nonzero[0]);first_touch=dict(fast_time_s=t,native_time_s=float(tr.trace['t'][j]),
                    native_index=j,normal_velocity_m_s=float(tr.trace['tool_v'][j,2]),
                    measured_contact_force_N=float(tr.trace['Fn'][j]),
                    endpoint_force_N=float(tr.trace['Fn_end'][j]),
                    pre_fast_clearance_m=gap,pre_fast_normal_velocity_m_s=float(kin[1][2]),
                    normal_reference=None if ctrl is None else np.asarray(ctrl.normal_traj(t)))
            if not tr.accepted or not pr.accepted:
                failure=dict(time_s=t,truth_reasons=tr.reasons,predictor_reasons=pr.reasons,
                    snapshot_sha256=snapshot_signature(s),force_peak_N=float(tr.trace['Fn'].max()),
                    native_endpoint_force_peak_N=float(tr.trace['Fn_end'].max()))
                break
            if ctrl is not None:ctrl.filter_intervened=bool(np.max(abs(tau-request))>1e-10)
            advance_private(branch,tau,tr,ctrl)
            if name=='capture' and first_touch is not None and t-first_touch['fast_time_s']>=.2-1e-9:break
        after=transaction_fingerprint(sim,manager)
        directory=out/name;directory.mkdir()
        write(directory/'fast_history.json',rows)
        trace={key:np.concatenate([part[key] for part in native]) for key in native[0]}
        np.savez_compressed(directory/'native_trace.npz',**trace)
        rrows=[r for r in rows if r['status']!='RefillWait'];initial=rrows[0]
        records[name]=dict(reference_config=asdict(rc),creation_s=creation,
            first_recovery_step=initial,first_touch=first_touch,first_failure=failure,
            peak_force_N=float(trace['Fn'].max()),peak_endpoint_force_N=float(trace['Fn_end'].max()),
            max_processing_gap_Nm=float(max(abs(r['processing_gap_Nm']).max() for r in rrows)),
            controller_source_unchanged=before==after,transaction_sha256_before=before,
            transaction_sha256_after=after,native_steps=len(trace['t']),
            scope='private proposal with original native plant/queue/slew; rejected legacy step not dispatched')
        write(directory/'summary.json',records[name])
    before=transaction_fingerprint(sim,manager)
    config=replace(config,recovery_policy='verified_capture')
    prepared,error=prepare_recovery(sim,base,manager,config,cache)
    after=transaction_fingerprint(sim,manager)
    records['full_candidate_transaction']=dict(prepared=prepared is not None,first_failure=error,
        before_sha256=before,after_sha256=after,unchanged=before==after,
        selected_config=None if prepared is None else prepared['detail']['reference_config'])
    records['seconds']=perf_counter()-began
    write(out/'summary.json',records)
    return records


def main(argv=None):
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('--source',default='results/stage7_conformance_20261118/continuous_guard_ordered')
    p.add_argument('--anchor',default='results/stage8_recovery_circle_20261118/recovery_baseline/actual_end_anchor.npz')
    p.add_argument('--out',required=True);a=p.parse_args(argv)
    r=diagnose(a.source,a.anchor,a.out)
    print(json.dumps({k:dict(first_failure=v.get('first_failure'),first_touch=v.get('first_touch'),
        peak_force_N=v.get('peak_force_N'),unchanged=v.get('controller_source_unchanged',v.get('unchanged')))
        for k,v in r.items() if isinstance(v,dict)},default=lambda v:v.tolist() if hasattr(v,'tolist') else str(v)))
if __name__=='__main__':main()
