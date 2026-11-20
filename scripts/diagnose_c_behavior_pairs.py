"""At most three actual-state affine range diagnostics; never dispatch witnesses.

Replay observed commands from an earlier *committed* augmented snapshot, check
every native q/v/force/torque/bank row, then freeze the selected actual state.
The LPs retain all original affine rows, actuator boxes and Level1 slack budget.
Their witnesses have no native or backup guarantee.
"""
from dataclasses import asdict
import json
from pathlib import Path
import numpy as np
from scipy.optimize import linprog
from kuka_table_sim.force_field import ForceFieldConfig,tracking_objective,quadratic_value
from kuka_table_sim.stage13_study import GridConfig
from kuka_table_sim.energy_state import HybridSnapshot
from kuka_table_sim.circular_reference import make_circle_sim
from kuka_table_sim.demo_hands import CompositeHand
from kuka_table_sim.dual_ledger import LedgerConfig
from kuka_table_sim.demo_runtime import RuntimeContactLedger
from kuka_table_sim.paid_recovery import PaidRecovery
from kuka_table_sim.continuous_demo import state,physical_nominal,advance_private,Predictor
from kuka_table_sim.dual_fast_step import FastReplay,configured_fast_limits,snapshot_signature
from kuka_table_sim.common_brake import CommonBrakeRollout,BrakeConfig
from kuka_table_sim.compliant_yield import apply_torque_limits
from scripts.audit_c_behavior_pairs import OUT,write,sha


def restore_actual(key,index):
    folder=OUT/'runs'/key;ticks=json.loads((folder/'ticks.json').read_text());target=ticks[index]['t_s']
    records=json.loads((OUT/'executed_states'/key/'states.json').read_text())
    source=max((r for r in records if r['time_s']<=target+1e-10),key=lambda r:r['time_s'])
    assert sha(source['path'])==source['sha256']
    saved=HybridSnapshot.load(source['path']);sim=saved.fork(make_circle_sim(record=False))
    # Derived actuator force is outside mjSTATE_INTEGRATION. Restore the actual
    # previous held command separately, as the production initializer does.
    sim.data.qfrc_actuator[:]=saved.previous
    values=dict(source['config']);values['force_field']=ForceFieldConfig(**values['force_field']);cfg=GridConfig(**values)
    hand=CompositeHand.from_dict(source['hand'])
    with np.load(source['path'],allow_pickle=False) as z:
        ledger=LedgerConfig(float(saved.energy),float(z['E_min']),float(z['B_H']),float(z['E_cap']),float(z['H_cap']),
            cfg.controller_accounting,cfg.gravity_reference_z,native_force_upper_advisory=True)
        sim.q_home=z['q_home'].copy()
    sim.power_observer=RuntimeContactLedger(sim,ledger,PaidRecovery(),hand,carry_previous_known=True)
    sim.disturbance=sim.power_observer.human.apply
    assert snapshot_signature(state(sim))==source['source_snapshot_sha256']
    limits=configured_fast_limits(cfg,force_low_N=None)
    common=CommonBrakeRollout(sim,hand=hand,config=BrakeConfig(limits=limits))
    truth=FastReplay(sim,hand=hand,sim_truth=True,limits=limits)
    with np.load(folder/'physical_log.npz',allow_pickle=False) as z:raw={k:z[k].copy() for k in z.files}
    start=int(np.argmin(abs(np.array([r['t_s'] for r in ticks])-source['time_s'])))
    assert abs(ticks[start]['t_s']-source['time_s'])<1e-9
    errors={k:0. for k in ['q','qvel','human_force','tau_a','b_E','B_H']}
    for j in range(start,index):
        assert ticks[j]['mode']=='Track','only causally replay the uninterrupted actual Track interval'
        s=state(sim);request,controller=physical_nominal(sim,s,common);tau=raw['tau_a'][4*j]
        verified=truth.replay(s,tau);assert verified.accepted,verified.reasons
        controller.filter_intervened=bool(np.max(abs(tau-request))>1e-10)
        advance_private(sim,tau,verified,controller)
        for k,row in enumerate(sim.power_observer.rows[-4:]):
            for name in errors:
                e=float(np.max(abs(np.asarray(row[name])-raw[name][4*j+k])))
                errors[name]=max(errors[name],e)
        assert max(errors.values())==0.,errors
    s=state(sim);row=ticks[index]
    assert abs(float(sim.data.time)-target)<1e-9
    assert snapshot_signature(s)==row['qp']['objective']['snapshot_sha256']
    request,_=physical_nominal(sim,s,common)
    nominal=apply_torque_limits(request,s.previous,sim.arm.torque_limit,np.array(limits.slew_Nm_s),.001)
    assert np.array_equal(nominal,row['qp']['nominal_Nm'])
    return sim,s,hand,cfg,limits,nominal,row,errors,source


def diagnose(key,index,label):
    sim,s,hand,cfg,limits,nominal,row,errors,source=restore_actual(key,index)
    predictor=Predictor(sim,hand=hand,limits=limits,normal_time_scale=1.05,config=cfg)
    truth=FastReplay(sim,hand=hand,limits=limits,sim_truth=True)
    linear=predictor.linearize(s,nominal);soft,upper,info=predictor.local_power_rows(s,nominal,row['theta_qp_J'])
    field=predictor.field_at(s,linear['center']);H,g,c,H0=tracking_objective(sim.arm.torque_limit,linear,field)
    enabled=np.array(info['soft_enabled']);soft,upper=soft[enabled],upper[enabled]
    m=len(upper);n=7
    A=np.vstack((np.c_[linear['hard_A'],np.zeros((len(linear['hard_upper']),m))],np.c_[soft,-np.eye(m)]))
    b=np.r_[linear['hard_upper'],upper]
    lo=np.maximum(-sim.arm.torque_limit,s.previous-np.array(limits.slew_Nm_s)*.001)-nominal
    hi=np.minimum(sim.arm.torque_limit,s.previous+np.array(limits.slew_Nm_s)*.001)-nominal
    bounds=list(zip(lo,hi))+[(0.,None)]*m
    scale=np.maximum.reduce((np.linalg.norm(A,axis=1),abs(b),np.full(len(b),1e-12)))
    options=dict(primal_feasibility_tolerance=1e-10,dual_feasibility_tolerance=1e-10)
    primary=linprog(np.r_[np.zeros(n),np.ones(m)],A_ub=A/scale[:,None],b_ub=b/scale,bounds=bounds,method='highs',options=options)
    assert primary.success,primary.message
    actual_f1=float(row['qp']['diagnostics']['level1_optimum']);assert abs(primary.fun-actual_f1)<1e-9
    budget=float(row['qp']['diagnostics']['slack_cost_budget'])
    assert budget==actual_f1+1e-8
    Ab=np.vstack((A,np.r_[np.zeros(n),np.ones(m)]));bb=np.r_[b,budget]
    scale=np.maximum.reduce((np.linalg.norm(Ab,axis=1),abs(bb),np.full(len(bb),1e-12)))
    force=np.array(field['observation']['force_world_N']);u=force/np.linalg.norm(force)
    direction=u@linear['GH'];intercept=float(u@linear['vH0_plus']);target=float(u@field['target_world_m_s'])
    witnesses={};values={}
    for name,sign in [('minimum',1.),('maximum',-1.)]:
        lp=linprog(np.r_[sign*direction,np.zeros(m)],A_ub=Ab/scale[:,None],b_ub=bb/scale,bounds=bounds,method='highs',options=options)
        assert lp.success,lp.message
        delta=lp.x[:n];sigma=lp.x[n:];residual=linear['hard_A']@delta-linear['hard_upper']
        assert np.all(residual<=linear['hard_tolerances'])
        assert np.max(np.r_[lo-delta,delta-hi])<=1e-7
        assert np.max(soft@delta-upper-sigma)<=1e-8 and sigma.sum()<=budget+1e-9
        velocity=linear['vH0_plus']+linear['GH']@delta
        values[name]=float(u@velocity)
        witnesses[name]=dict(delta_Nm=delta,normalized_slack=sigma,force_direction_velocity_m_s=float(u@velocity),
            maximum_hard_residual=float(residual.max()),base_tracking_cost=quadratic_value(H0,np.zeros(n),delta),
            full_objective=quadratic_value(H,g,delta,c),velocity_error_norm_m_s=float(np.linalg.norm(velocity-field['target_world_m_s'])),
            binding_box_lower_joints=[j+1 for j in range(n) if abs(lp.lower.marginals[j])>1e-12],
            binding_box_upper_joints=[j+1 for j in range(n) if abs(lp.upper.marginals[j])>1e-12],
            binding_affine_rows=[(linear['hard_names']+[n for n,e in zip(['human_HOCBF','controller_rate'],enabled) if e]+['primary_slack_budget'])[j]
                for j,dual in enumerate(lp.ineqlin.marginals) if abs(dual/scale[j])>1e-12])
    actual=np.array(row['qp']['torque_Nm']);delta=actual-nominal;affine=linear['vH0_plus']+linear['GH']@delta
    native=truth.replay(s,actual);assert native.accepted
    chosen_velocity=native.trace['human_v_end'][-1]
    with np.load(OUT/'runs'/key/'physical_log.npz',allow_pickle=False) as actual_rows:
        k=4*index
        assert np.array_equal(native.trace['q'],actual_rows['q_end'][k:k+4])
        assert np.array_equal(native.trace['v'],actual_rows['qvel'][k+1:k+5])
        assert np.array_equal(native.trace['balances'],np.c_[actual_rows['b_E'][k:k+4],actual_rows['B_H'][k:k+4]])
        assert np.array_equal(chosen_velocity,actual_rows['human_velocity'][k+4])
    # Same rows/budget with a full-vector target equality distinguish vector
    # infeasibility from a finite-weight tracking tradeoff. No witness executes.
    target_lp=linprog(np.zeros(n+m),A_ub=Ab/scale[:,None],b_ub=bb/scale,
        A_eq=np.c_[linear['GH'],np.zeros((3,m))],b_eq=np.asarray(field['target_world_m_s'])-linear['vH0_plus'],
        bounds=bounds,method='highs',options=options)
    target_witness=None
    if target_lp.success:
        d=target_lp.x[:n]
        target_witness=dict(delta_Nm=d,base_tracking_cost=quadratic_value(H0,np.zeros(n),d),
            full_objective=quadratic_value(H,g,d,c),target_residual_m_s=linear['vH0_plus']+linear['GH']@d-field['target_world_m_s'])
    selected=dict(label=label,run=key,time_s=row['t_s'],mode=row['mode'],snapshot_sha256=snapshot_signature(s),
        current_force_world_N=force,target_world_m_s=field['target_world_m_s'],force_direction_target_m_s=target,
        original_primary_optimum=actual_f1,independent_primary_optimum=float(primary.fun),unchanged_slack_budget=budget,
        affine_force_direction_range_m_s=values,chosen_affine_force_direction_m_s=float(u@affine),
        chosen_native_force_direction_m_s=float(u@chosen_velocity),chosen_affine_velocity_world_m_s=affine,
        chosen_native_velocity_world_m_s=chosen_velocity,chosen_native_accepted=True,
        chosen_command_was_actually_executed=True,original_joint_successor_certificate_accepted=True,
        chosen_native_successor_matches_actual_rows_exactly=True,
        chosen_base_tracking_cost=quadratic_value(H0,np.zeros(n),delta),chosen_full_objective=quadratic_value(H,g,delta,c),
        chosen_affine_error_norm_m_s=float(np.linalg.norm(affine-field['target_world_m_s'])),
        full_vector_target_affine_feasible=bool(target_lp.success),full_vector_target_status=target_lp.message,
        target_witness=target_witness,witnesses=witnesses,
        causal_actual_replay_max_errors=errors,parent_actual_committed_snapshot=source['path'],
        active_hard_rows=[name for name,r in zip(linear['hard_names'],linear['hard_A']@delta-linear['hard_upper']) if r>=-1e-7],
        chosen_slew_fraction=abs(actual-s.previous)/(np.array(limits.slew_Nm_s)*.001),
        scope='original affine hard/actuator rows plus identical Level1 budget; witnesses have NO nonlinear or backup guarantee')
    folder=OUT/'diagnostics';folder.mkdir(exist_ok=True)
    HybridSnapshot.capture(sim,s.E_c,s.previous,sim.power_observer.human.base).save(folder/(label+'.npz'),B_H=s.B_H,E_min=s.E_min,E_cap=s.E_cap,H_cap=s.H_cap,q_home=sim.q_home)
    np.savez_compressed(folder/(label+'_QP.npz'),hard_A=linear['hard_A'],hard_upper=linear['hard_upper'],
        hard_tolerances=linear['hard_tolerances'],
        soft_A=soft,soft_upper=upper,slack_budget=budget,lo=lo,hi=hi,H=H,g=g,H0=H0,GH=linear['GH'],vH0_plus=linear['vH0_plus'],
        target=field['target_world_m_s'],force=force,nominal=nominal,actual=actual)
    write(folder/(label+'.json'),selected)
    return selected


def main():
    assert (OUT/'process_results.json').exists()
    selected=[]
    for key in ['S4_oblique_ON','S3_normal_ON']:
        ticks=json.loads((OUT/'runs'/key/'ticks.json').read_text())
        indices=[i for i,r in enumerate(ticks) if r['mode']=='Track' and r.get('qp',{}).get('objective',{}).get('field',{}).get('active')]
        if key.startswith('S4'):choices=[('S4_last_active',indices[-1])]
        else:choices=[('S3_mid_active',indices[len(indices)//2]),('S3_last_active',indices[-1])]
        for label,index in choices:
            result=diagnose(key,index,label);selected.append(result)
            print(label,result['time_s'],result['affine_force_direction_range_m_s'],result['force_direction_target_m_s'],flush=True)
    write(OUT/'diagnostics/DIAGNOSTICS.json',dict(actual_states=len(selected),diagnostics=selected,
        actual_account_cumulative_origin='private reconstruction starts at recorded settled balances; every subsequent actual balance is exact; no study state edited',
        scope='diagnostic LPs only; no constraints, priorities, budgets, controllers or study inputs changed'))
    # Independent readback of each stored LP witness in original units.
    for result in selected:
        with np.load(OUT/'diagnostics'/str(result['label']+'_QP.npz'),allow_pickle=False) as q:
            unit=q['force']/np.linalg.norm(q['force'])
            for name,w in result['witnesses'].items():
                delta=np.asarray(w['delta_Nm']);sigma=np.asarray(w['normalized_slack'])
                assert np.all(q['hard_A']@delta-q['hard_upper']<=q['hard_tolerances'])
                assert np.max(q['soft_A']@delta-q['soft_upper']-sigma)<1e-8
                assert np.all(delta>=q['lo']-1e-7) and np.all(delta<=q['hi']+1e-7)
                assert sigma.sum()<=q['slack_budget']+1e-9
                assert float(unit@(q['vH0_plus']+q['GH']@delta))==result['affine_force_direction_range_m_s'][name]
    write(OUT/'diagnostics/READBACK.json',dict(status='PASS',actual_states=3,
        native_successors_and_actual_causal_replay_exact=True,LP_witnesses_original_rows_budget_and_values_rechecked=True,
        scope='LP witnesses remain affine only; no witness was dispatched'))


if __name__=='__main__':main()
