"""Same-source, same-state saved-route S3 recontact diagnosis only.

Reconstruct the original certificate using its logged actual Track queue,
verify the original source/configuration/action identities and every executed
native row, then instrument replay of the SAME stored commands. Never dispatch
new commands, alter a policy/model/controller, or overwrite frozen study data.
"""
from dataclasses import asdict, replace
import copy
import csv
import hashlib
import json
import os
from pathlib import Path
import subprocess
import time

import mujoco
import numpy as np

from scripts.audit_c_behavior_pairs import OUT as STUDY, sha, write
from scripts.diagnose_c_behavior_pairs import restore_actual
from kuka_table_sim.continuous_demo import ContinuationCache
from kuka_table_sim.dual_fast_step import snapshot_signature, model_signature
from kuka_table_sim.energy_state import HybridSnapshot
from kuka_table_sim.oracle_physics import restore_state, TaskMeter

ROOT = Path(__file__).resolve().parents[1]
DEST = STUDY.parent/'s3_recontact_diagnosis'
SOURCE = 'ee50a5c0c86e44f20886e9a541b4cbd2cf964bf3'
KEY = 'S3_normal_ON'


def geometry(model, data):
    tip, table = model.geom('tool_tip').id, model.geom('tabletop').id
    center = data.geom_xpos[tip].copy()
    normal = data.geom_xmat[table].reshape(3,3)[:,2].copy()
    top = data.geom_xpos[table]+normal*model.geom_size[table,2]
    gap = float((center-top)@normal-model.geom_size[tip,0])
    jp = np.zeros((3,model.nv))
    mujoco.mj_jacGeom(model,data,jp,None,tip)
    velocity = jp@data.qvel
    closing = -float(normal@velocity)
    distance = float(mujoco.mj_geomDistance(model,data,tip,table,1.,None))
    assert abs(distance-gap)<1e-12
    local = data.geom_xmat[table].reshape(3,3).T@(center-top)
    assert np.all(abs(local[:2])<model.geom_size[table,:2])
    return dict(gap_m=gap,geom_distance_m=distance,closing_m_s=closing,
                tip_center_world_m=center.tolist(),table_outward_normal_world=normal.tolist())


def geometric_rows(model, q, v):
    data = mujoco.MjData(model);rows=[]
    for qi,vi in zip(q,v):
        data.qpos[:]=qi;data.qvel[:]=vi
        mujoco.mj_kinematics(model,data);mujoco.mj_comPos(model,data)
        rows.append(geometry(model,data))
    return rows


def main():
    start=time.monotonic();DEST.mkdir(exist_ok=True)
    plan=json.loads((STUDY/'PLAN.json').read_text())
    assert plan['source_commit']==SOURCE
    assert subprocess.check_output(['git','branch','--show-current'],text=True).strip()=='track/compliance'
    for name,expected in plan['sources'].items():
        assert sha(ROOT/name)==expected
        blob=subprocess.check_output(['git','show',f'{SOURCE}:{name}'],cwd=ROOT)
        assert hashlib.sha256(blob).hexdigest()==expected
    prior=json.loads((STUDY/'MANIFEST.json').read_text())
    for name,record in prior['files'].items():assert sha(STUDY/name)==record['sha256']
    p=STUDY/'runs'/KEY;ticks=json.loads((p/'ticks.json').read_text())
    with np.load(p/'physical_log.npz',allow_pickle=False) as z:raw={k:z[k].copy() for k in z.files}
    with np.load(STUDY/'runs/S3_normal_OFF/physical_log.npz',allow_pickle=False) as z:off={k:z[k].copy() for k in z.files}
    producer=next(i for i,r in enumerate(ticks) if abs(r['t_s']-62.519000000207505)<1e-10)
    sim,s,hand,cfg,limits,_,_,errors,parent=restore_actual(KEY,producer)
    search=next(r for r in json.loads((p/'brake_search.json').read_text()) if r['time_s']==ticks[producer]['t_s'])
    assert snapshot_signature(s)==search['snapshot_sha256']
    commands=np.array([r['qp']['torque_Nm'] for r in ticks[producer:producer+10]])
    assert np.array_equal(commands,raw['tau_a'][4*producer:4*(producer+10):4])
    HybridSnapshot.capture(sim,s.E_c,s.previous,sim.power_observer.human.base).save(DEST/'producer_62_519.npz',
        B_H=s.B_H,E_min=s.E_min,E_cap=s.E_cap,H_cap=s.H_cap,q_home=sim.q_home)
    cache=ContinuationCache()
    built,error=cache.build(sim,hand,commands,cfg,candidate_rows=ticks[producer:producer+10])
    assert error is None,error
    assert cache.history==[search], 'original search snapshot/config/trials must reproduce exactly'
    cert=built['cert'];assert cert.feasible and cert.prefix_steps==10
    archive=mujoco.MjModel.from_binary_path(str(p/'native_model.mjb'))
    assert model_signature(archive)==cert.identity.model_sha256
    initial=4*producer
    # Ownership ends at the new paid-recovery plan's first RefillWait tick,
    # while supervisory mode is still Yield (before the Recover transition).
    blocks=json.loads((p/'blocks.json').read_text())
    replacement=next(b['start_s'] for b in blocks if b.get('kind')=='paid_recovery')
    stop=next(i for i,r in enumerate(ticks) if r['t_s']==replacement)
    count=4*(stop-producer);trace=cert.trace
    comparisons={'time':(trace['t'][:count],raw['t'][initial:initial+count]),
        'q_end':(trace['q'][:count],raw['q_end'][initial:initial+count]),
        'v_end':(trace['v'][:count],raw['qvel'][initial+1:initial+count+1]),
        'tau':(trace['tau_a'][:count],raw['tau_a'][initial:initial+count]),
        'Fn':(trace['Fn'][:count],raw['task_force'][initial:initial+count,2]),
        'ORIGINAL_LOGGED_native_Fn_end_N':(trace['Fn_end'][:count],raw['native_Fn_end_N'][initial:initial+count]),
        'human_force':(trace['human_force'][:count],raw['human_force'][initial:initial+count]),
        'human_point':(trace['human_point'][:count],raw['human_point'][initial:initial+count]),
        'human_velocity':(trace['human_v'][:count],raw['human_velocity'][initial:initial+count]),
        'E_H':(trace['balances'][:count],np.c_[raw['b_E'],raw['B_H']][initial:initial+count])}
    maximum_errors={name:float(abs(a-b).max()) for name,(a,b) in comparisons.items()}
    assert max(maximum_errors.values())==0,maximum_errors
    transfers=json.loads((p/'transfers.json').read_text())
    assert not any(s.state[0]<=r['time_s']<replacement for r in transfers)
    yield_index=cert.phases.index('Yield')
    original_yield=json.loads((p/'entry_Yield.json').read_text())
    assert snapshot_signature(cert.snapshots[yield_index])==original_yield['snapshot_sha256']
    root=producer+10;assert ticks[root]['scheduled_phase']=='Delay'
    for j in range(stop-producer):
        row=ticks[producer+j]
        assert row['index']==j and row['scheduled_phase']==cert.phases[j]
        assert np.array_equal(cert.commands[j],raw['tau_a'][4*(producer+j)])
        if row.get('qp',{}).get('objective'):
            assert snapshot_signature(cert.snapshots[j])==row['qp']['objective']['snapshot_sha256']
    write(DEST/'ORIGINAL_RECORDS.json',dict(
        source_file='runs/S3_normal_ON/{brake_search,ticks,blocks,events}.json',
        original_search=search,
        original_blocks=[dict(original_index=i,record=r) for i,r in enumerate(blocks)
                         if ticks[producer]['t_s']<=r['start_s']<=replacement],
        original_prefix_ticks=[dict(original_index=producer+j,record=ticks[producer+j]) for j in range(10)],
        original_transition_ticks=[dict(original_index=root+j,record=ticks[root+j]) for j in range(4)],
        original_events=[r for r in json.loads((p/'events.json').read_text())
                         if ticks[producer]['t_s']<=r['time']<=62.532000001
                         and r['kind'] in ['continuation_installed','candidate_fault','verified_suffix_dispatch','reserve_scheduled']]))
    # Instrument the same terminal native replay. Extra work is observational:
    # capture geometry/contact before/after the exact original mj_step2 call.
    instrumented=[];native_step2=mujoco.mj_step2;replayer=cert._common.replay
    target_model=replayer.model;meter=TaskMeter(target_model)
    def step2(model,data):
        target=data is replayer.data
        if target:
            t=float(data.time);before=geometry(model,data)
            contacts=[]
            tip,table=model.geom('tool_tip').id,model.geom('tabletop').id
            for k in range(data.ncon):
                c=data.contact[k]
                if {c.geom1,c.geom2}=={tip,table}:
                    contacts.append(dict(contact_index=k,distance_m=float(c.dist),
                        include_margin_m=float(c.includemargin),efc_address=int(c.efc_address),
                        frame=c.frame.copy().tolist()))
        native_step2(model,data)
        if target:
            for c in contacts:
                force=np.zeros(6);mujoco.mj_contactForce(model,data,c['contact_index'],force)
                c['contact_frame_force_N_Nm']=force.tolist()
            instrumented.append(dict(t_s=t,t_end_s=float(data.time),geometry=before,
                native_contacts=contacts,Fn_N=float(meter.sample(data)['F'][2])))
    mujoco.mj_step2=step2
    try:
        for k in range(10,stop-producer):
            result=replayer.replay(cert.snapshots[k],cert.commands[k])
            assert result.accepted
            for name in ['q','v','Fn','Fn_end','tau_a','human_force','human_point','human_v','balances']:
                assert np.array_equal(result.trace[name],trace[name][4*k:4*k+4]),name
    finally:mujoco.mj_step2=native_step2
    # Pure geometry re-read for both actual and certificate pre-integration q/v.
    actual_geo=geometric_rows(archive,raw['q'][initial:initial+count],raw['qvel'][initial:initial+count])
    pred_q=np.vstack((raw['q'][initial],trace['q'][:count-1]))
    pred_v=np.vstack((raw['qvel'][initial],trace['v'][:count-1]))
    pred_geo=geometric_rows(archive,pred_q,pred_v)
    assert actual_geo==pred_geo
    off_geo=geometric_rows(archive,off['q'][initial:initial+count],off['qvel'][initial:initial+count])
    assert np.array_equal(raw['t'][initial:initial+count],off['t'][initial:initial+count])
    instrumentation={r['t_s']:r for r in instrumented}
    rows=[]
    for j in range(count):
        i=initial+j;t=float(raw['t'][i]);tick=ticks[i//4];r=instrumentation.get(t)
        if r:
            assert r['geometry']==actual_geo[j] and r['Fn_N']==raw['task_force'][i,2]
        a,b=actual_geo[j],pred_geo[j]
        item=dict(actual_native_index=i,certificate_native_index=j,control_tick=i//4,
            cert_command_index=j//4,substep=j%4,t_s=t,t_end_s=float(raw['t_end'][i]),
            actual_mode=tick['mode'],certificate_phase=cert.phases[j//4],
            actual_gap_mm=a['gap_m']*1000,certificate_gap_mm=b['gap_m']*1000,
            actual_closing_mm_s=a['closing_m_s']*1000,certificate_closing_mm_s=b['closing_m_s']*1000,
            actual_Fn_N=float(raw['task_force'][i,2]),certificate_Fn_N=float(trace['Fn'][j]),
            certificate_held_torque_endpoint_Fn_N=float(trace['Fn_end'][j]),
            original_logged_native_Fn_end_N=float(raw['native_Fn_end_N'][i]),
            original_logged_native_Fn_margin_N=float(raw['native_Fn_margin_N'][i]),
            original_logged_native_interval_over15=bool(raw['native_interval_over_15'][i]),
            actual_15N_margin_N=float(15-raw['task_force'][i,2]),
            human_force_norm_N=float(np.linalg.norm(raw['human_force'][i])),
            reconstructed_native_contact_count=len(r['native_contacts']) if r else None,
            reconstructed_native_contact_active_count=sum(c['efc_address']>=0 for c in r['native_contacts']) if r else None,
            OFF_gap_mm=off_geo[j]['gap_m']*1000,OFF_closing_mm_s=off_geo[j]['closing_m_s']*1000,
            OFF_Fn_N=float(off['task_force'][i,2]))
        for k in range(7):item[f'tau{k+1}_Nm']=float(raw['tau_a'][i,k])
        rows.append(item)
    with (DEST/'ALIGNED_NATIVE.csv').open('w',newline='') as f:
        w=csv.DictWriter(f,fieldnames=list(rows[0]));w.writeheader();w.writerows(rows)
    write(DEST/'INSTRUMENTED_NATIVE.json',instrumented)
    np.savez_compressed(DEST/'RECONSTRUCTED_CERTIFICATE.npz',commands=cert.commands,
        requested_commands=cert.requested_commands,phases=np.array(cert.phases),
        boundary_snapshot_sha256=np.array([snapshot_signature(s) for s in cert.snapshots]),
        **{name:values for name,values in trace.items() if name!='phase'})
    # Offline force-only verdict on the SAME stored trace. No re-integration or
    # alternative-policy closed-loop run, and original certificate not mutated.
    evaluator=copy.copy(replayer)
    evaluator.limits=replace(replayer.limits,native_force_upper_advisory=False)
    rejected=[]
    for k in range(10,stop-producer):
        piece={name:values[4*k:4*k+4] for name,values in trace.items() if name!='phase'}
        residual,names,tols,values=evaluator.hard_values(cert.snapshots[k],piece)
        for n in np.flatnonzero(residual>0):
            assert names[n].startswith(('force_upper_N:','force_endpoint_upper_N:'))
            endpoint=names[n].startswith('force_endpoint');sub=int(names[n].split(':')[-1])
            rejected.append(dict(command_index=k,native_substep=sub,row=names[n],
                force_clock_s=float(piece['t_end' if endpoint else 't'][sub]),
                raw_residual_N=float(values[n]),original_tolerance_N=float(tols[n])))
    assert rejected
    write(DEST/'OFFLINE_FORCE_ONLY.json',dict(scope='force verdict only on original stored trace; no alternate dynamics or closed-loop policy',violations=rejected))
    peak=int(np.argmax(raw['task_force'][:,2]));peak_j=peak-initial
    selected_times=[ticks[producer]['t_s'],62.528,62.529,62.530,62.53025,62.5305,62.53075,62.531,62.532,62.54,62.54725,62.55025,62.56,62.77]
    selected=[rows[int(np.argmin(abs(raw['t'][initial:initial+count]-t)))] for t in selected_times]
    write(DEST/'SELECTED_ROWS.json',selected)
    over=trace['Fn'][:count]>15
    end_error=abs(trace['Fn_end'][:count-1]-trace['Fn'][1:count])
    gap_root=actual_geo[4*10]['gap_m'];speed_root=actual_geo[4*10]['closing_m_s']
    slew_step=np.asarray(cert._common.config.limits.slew_Nm_s)*.001
    binding=np.flatnonzero(np.isclose(abs(cert.commands[11]-cert.commands[10]),slew_step,rtol=0,atol=1e-12))+1
    info=dict(status='PASS_EXACT_SAME_BRANCH_RECONSTRUCTION',simulation_source=SOURCE,
        producer_control_tick=producer,producer_time_s=ticks[producer]['t_s'],producer_snapshot_sha256=snapshot_signature(s),
        parent_saved_actual_snapshot=parent,causal_replay_max_errors=errors,
        original_search_record=search,reconstructed_search_matches_original_exactly=True,
        original_fields_not_serialized='complete certificate graph/trace and process-local hand_object_id/nonces were not separately serialized; no bitwise comparison of original full graph claimed',
        originally_logged_diagnostics='physical_log native_Fn_end_N/native_Fn_margin_N/native_interval_over_15 attached from ORIGINAL cert.trace after private exact native parity',
        configuration=asdict(cfg),brake_configuration=asdict(cert._common.config),
        fixed_yield_configuration=asdict(cert._common.yield_config),
        identity={k:v for k,v in asdict(cert.identity).items() if k!='hand_object_id'},
        commands_sha256=hashlib.sha256(cert.commands.tobytes()).hexdigest(),
        prefix_queue_sha256=hashlib.sha256(commands.tobytes()).hexdigest(),
        full_route_fast_steps=len(cert.commands),prefix_fast_steps=10,delay_fast_steps=1,
        brake_fast_steps=240,yield_fast_steps=2500,
        future_certificate_end_s=float(cert.snapshots[-1].state[0]),
        actual_same_route_interval_s=[float(raw['t'][initial]),float(raw['t'][initial+count])],
        actual_same_route_native_rows=count,actual_same_route_max_errors=maximum_errors,
        original_certificate_replacement=dict(time_s=replacement,kind='new paid-recovery RefillWait plan; still Yield',
            source_file='runs/S3_normal_ON/recovery_plan_0.json',
            replacement_first_tick_index=ticks[stop]['index'],subsequent_logged_paid_transfers=transfers,
            Recover_starts_s=62.850000000209086,
            scope='after replacement the original physical piY happens to agree until Recover, but original certificate/ledger identity is no longer claimed; paid bank changes are not prediction errors'),
        original_Yield_entry_snapshot_matches=True,Yield_entry_snapshot_sha256=original_yield['snapshot_sha256'],
        geometry=dict(sphere_geom='tool_tip',sphere_radius_m=float(archive.geom_size[archive.geom('tool_tip').id,0]),
            table_geom='tabletop',table_top_z_m=.15,table_normal_world=[0,0,1],
            signed_gap='sphere center height minus sphere radius minus horizontal tabletop top; positive separation, negative penetration',
            closing_speed='-world +z dot tool sphere CENTER velocity relative to stationary table; positive closing',
            pair_margin_m=archive.pair_margin.tolist(),pair_gap_m=archive.pair_gap.tolist(),
            pair_solref=archive.pair_solref.tolist(),pair_solimp=archive.pair_solimp.tolist()),
        sampling='q/qvel/human point/force at t; Fn sampled after mj_step2 solves at pre-integration geometry t; q_end/v in certificate trace at t_end; Fn_end is separate held-torque endpoint forward evaluation, not affine forecast',
        impact=dict(time_s=float(raw['t'][peak]),Fn_N=float(raw['task_force'][peak,2]),
            predicted_same_branch_Fn_N=float(trace['Fn'][peak_j]),margin_to15_N=float(15-trace['Fn'][peak_j]),
            gap_mm=actual_geo[peak_j]['gap_m']*1000,closing_mm_s=actual_geo[peak_j]['closing_m_s']*1000,
            human_force_N=raw['human_force'][peak].tolist(),mode=ticks[peak//4]['mode'],
            over15_duration_s=float(over.sum()*.00025),native_contacts=instrumentation[float(raw['t'][peak])]['native_contacts']),
        offline_same_trace_force_only_rejection=dict(first_violations=rejected[:8],total_native_start_and_endpoint_row_violations=len(rejected)),
        endpoint_vs_next_actual_Fn_difference_max_N=float(end_error.max()),
        first_Brake_actuation=dict(certificate_command_index=11,time_s=float(trace['t'][44]),
            original_fixed_piY_requested_Nm=cert.requested_commands[11].tolist(),
            actual_processed_Nm=cert.commands[11].tolist(),
            original_slew_binding_joints_1based=binding.tolist(),
            actual_command_changes_from_Delay_Nm=(cert.commands[11]-cert.commands[10]).tolist()),
        local_approach=dict(root_gap_mm=gap_root*1000,root_closing_mm_s=speed_root*1000,
            root_constant_velocity_time_to_contact_ms=gap_root/speed_root*1000,
            extrapolation_scope='local constant normal velocity estimate, not a guaranteed future time or an alternate simulation'),
        field_directly_active_at_event=any(ticks[k].get('qp',{}).get('objective',{}).get('field',{}).get('active',False) for k in range(producer,root)),
        source_study_manifest_sha256=sha(STUDY/'MANIFEST.json'),diagnostic_script_sha256=sha(__file__),elapsed_s=time.monotonic()-start)
    write(DEST/'DIAGNOSIS.json',info)
    # Compact aligned plot of the full onset/pulse/release; both identical
    # reconstructed and actual Fn are explicitly indicated, not separate runs.
    os.environ.setdefault('MPLCONFIGDIR',str(DEST/'mplconfig'))
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    t=np.array([r['t_s'] for r in rows]);fig,axes=plt.subplots(3,1,figsize=(10,7),sharex=True)
    axes[0].plot(t,[r['actual_gap_mm'] for r in rows],label='Actual = reconstructed same branch')
    axes[0].axhline(0,color='gray',lw=.8);axes[0].set_ylabel('Signed gap [mm]');axes[0].legend()
    axes[1].plot(t,[r['actual_closing_mm_s'] for r in rows]);axes[1].set_ylabel('Closing speed [mm/s]')
    axes[2].step(t,[r['actual_Fn_N'] for r in rows],where='post',label='Actual = original-cert reconstruction')
    axes[2].axhline(15,color='red',ls='--',label='15N: advisory for this native backup');axes[2].set_ylabel('Table Fn [N]');axes[2].legend()
    for ax in axes:
        ax.axvline(62.529,color='purple',ls=':',label='rejection / actual Delay')
        ax.axvline(62.530,color='orange',ls=':',label='actual Brake')
        ax.axvline(float(raw['t'][peak]),color='red',ls=':');ax.grid(alpha=.2)
    axes[-1].set_xlim(float(t[0]),62.585);axes[-1].set_xlabel('Native clock [s] (actual source; .25ms samples)')
    fig.suptitle('S3 saved backup: impact predicted exactly and allowed under native-advisory policy\nSource 62.519; Delay 62.529; Brake 62.530; peak 62.530750, 61.118726N')
    fig.tight_layout();fig.savefig(DEST/'ALIGNED_EVENT.png',dpi=150);fig.savefig(DEST/'ALIGNED_EVENT.pdf');plt.close(fig)
    for name,record in prior['files'].items():assert sha(STUDY/name)==record['sha256']
    print('PASS',info['actual_same_route_max_errors'],flush=True)
    print('IMPACT',info['impact'],flush=True)
    print('TABLE t_s gap_mm closing_mm_s Fn_N held_endpoint_Fn_N',flush=True)
    for r in selected:print(*(r[k] for k in ['t_s','actual_gap_mm','actual_closing_mm_s','actual_Fn_N','certificate_held_torque_endpoint_Fn_N']),flush=True)


if __name__=='__main__':main()
