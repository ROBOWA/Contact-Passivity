"""Read-only Stage7 artifact/conformance comparison against accepted Stage6.

Uses Stage6 native ledger/geometry/compliance checks without rerunning dynamics.
Main-runner changes are limited to shape_schedule plus exact reviewed raw-guard
stop/short-prefix wiring; every other AST node remains checked. Activity and
activation contracts use actual fast-tick and event records.
"""
import argparse,ast,hashlib,json
from collections import Counter
from pathlib import Path
import numpy as np
from .stage6_evidence import audit as stage6_audit,read,sha


def _dump(node):return ast.dump(node,include_attributes=False)

def _node(text):return ast.parse(text).body[0]

def _normalized_guard_wiring(tree):
    """Remove ONLY the exact reviewed guard-prefix wiring, never a whole run."""
    import copy
    tree=copy.deepcopy(tree);counts=Counter()
    length_check=_node("if raw_thresholds is not None and len(raw_thresholds)!=count:raise ValueError('raw guard schedule must cover proposal')")
    guard_check=_node("""if raw_thresholds is not None and not fixed_yield:
    raw=np.asarray(raw_thresholds[k],float)
    guard='controller' if s.balances[0]<=raw[0] else 'human' if s.B_H<=raw[1] else None
    if guard is not None:
        stop=dict(time_s=now,index=k,guard=guard,provisional_settled_balances_J=s.balances,
            raw_theta_J=raw,scope='known queued reserve packet and provisional settled prefix; no QP at this node')
        break
""")
    run_stop=_node("""if planned.get('stop_before_raw_guard') is not None:
    stop=planned['stop_before_raw_guard'];actual_count=len(planned['commands'])
    attempts.append(dict(time_s=now,N=N,accepted_uncommitted_steps=actual_count,
        reason='stop_uncommitted_before_raw_guard',detail=stop))
    if not actual_count:
        failure=dict(stage='source_raw_guard_not_dispatched',detail=stop);break
    N=actual_count;theta=theta[:N]
""")
    shape_assign=_node('theta,raw_schedule=shape_schedule(manager,now,N,config,with_raw=True)')
    class Transform(ast.NodeTransformer):
        def __init__(self,which):self.which=which
        def visit_If(self,node):
            target=length_check if self.which=='plan_prefix' and _dump(node)==_dump(length_check) else guard_check if self.which=='plan_prefix' and _dump(node)==_dump(guard_check) else run_stop if self.which=='run' and _dump(node)==_dump(run_stop) else None
            if target is not None:
                counts['raw_length_check' if target is length_check else 'known_guard_before_QP' if target is guard_check else 'run_accept_short_verified_prefix']+=1;return None
            return self.generic_visit(node)
        def visit_Assign(self,node):
            if self.which=='plan_prefix' and _dump(node)==_dump(_node('stop=None')):counts['stop_initialization']+=1;return None
            if self.which=='run' and _dump(node)==_dump(shape_assign):counts['run_request_raw_schedule']+=1;return _node('theta=shape_schedule(manager,now,N,config)')
            return self.generic_visit(node)
        def visit_Call(self,node):
            node=self.generic_visit(node)
            if self.which=='run' and isinstance(node.func,ast.Name) and node.func.id=='plan_prefix':
                keys=[k for k in node.keywords if k.arg=='raw_thresholds' and _dump(k.value)==_dump(ast.parse('raw_schedule',mode='eval').body)]
                if len(keys)==1:node.keywords.remove(keys[0]);counts['run_pass_known_raw_schedule']+=1
            if self.which=='plan_prefix' and isinstance(node.func,ast.Name) and node.func.id=='dict':
                keys=[k for k in node.keywords if k.arg=='stop_before_raw_guard' and _dump(k.value)==_dump(ast.parse('stop',mode='eval').body)]
                if len(keys)==1:node.keywords.remove(keys[0]);counts['return_guard_stop_metadata']+=1
                for k in node.keywords:
                    if k.arg=='commands' and _dump(k.value)==_dump(ast.parse('np.asarray(commands).reshape(-1,7)',mode='eval').body):k.value=ast.parse('np.array(commands)',mode='eval').body;counts['empty_prefix_command_shape']+=1
            return node
    for fn in tree.body:
        if not isinstance(fn,ast.FunctionDef) or fn.name not in ('run','plan_prefix'):continue
        if fn.name=='plan_prefix':
            indices=[i for i,a in enumerate(fn.args.kwonlyargs) if a.arg=='raw_thresholds']
            if len(indices)==1 and isinstance(fn.args.kw_defaults[indices[0]],ast.Constant) and fn.args.kw_defaults[indices[0]].value is None:
                i=indices[0];fn.args.kwonlyargs.pop(i);fn.args.kw_defaults.pop(i);counts['raw_schedule_parameter']+=1
        Transform(fn.name).visit(fn)
    return tree,dict(counts)


def main_ast_change(accepted,run):
    paths=[Path(x)/'runner_source.py' for x in (accepted,run)]
    if not all(p.is_file() for p in paths):return dict(only_allowed_change=False,reason='missing saved runner source')
    trees=[ast.parse(p.read_text()) for p in paths]
    def without_shape(tree):return _dump(ast.Module(body=[n for n in tree.body if not isinstance(n,(ast.FunctionDef,ast.AsyncFunctionDef)) or n.name!='shape_schedule'],type_ignores=[]))
    def named(tree):return {n.name:_dump(n) for n in tree.body if hasattr(n,'name')}
    old,new=[named(t) for t in trees];names=sorted(set(old)|set(new));changed=[n for n in names if old.get(n)!=new.get(n)]
    normalized,counts=_normalized_guard_wiring(trees[1]);normal=named(normalized)
    critical_raw={n:old.get(n)==new.get(n) and n in old for n in ('DemoConfig','initialize','make_episode','run')}
    critical_normal={n:old.get(n)==normal.get(n) and n in old for n in ('DemoConfig','initialize','make_episode','run','plan_prefix')}
    expected=('raw_schedule_parameter','stop_initialization','raw_length_check','known_guard_before_QP','return_guard_stop_metadata','empty_prefix_command_shape','run_request_raw_schedule','run_pass_known_raw_schedule','run_accept_short_verified_prefix')
    complete=all(counts.get(k)==1 for k in expected) and set(counts)==set(expected)
    return dict(only_allowed_change=without_shape(trees[0])==without_shape(normalized) and all(critical_normal.values()) and set(changed)<= {'shape_schedule','plan_prefix','run'},
        known_guard_before_QP_wiring_exact=complete,exact_guard_wiring_transform_counts=counts,changed_named_top_level_nodes=changed,
        all_other_top_level_AST_equal_after_exact_guard_normalization=without_shape(trees[0])==without_shape(normalized),critical_nodes_raw_AST_equal=critical_raw,critical_nodes_equal_after_exact_guard_normalization=critical_normal,
        accepted_sha256=sha(paths[0]),run_sha256=sha(paths[1]),allowed_change='shape_schedule activation/raw forecast; exact enumerated before-QP guard stop and accepted-prefix-length wiring in plan_prefix/run only; no whole function is masked')


def _first_rows(old,new,keys):
    n=min(len(old),len(new));first=None;diffkeys=[]
    for i in range(n):
        different=[k for k in keys if json.dumps(old[i].get(k),sort_keys=True,separators=(',',':'))!=json.dumps(new[i].get(k),sort_keys=True,separators=(',',':'))]
        if different:first=i;diffkeys=different;break
    if first is None and len(old)!=len(new):first=n;diffkeys=['row_count']
    return dict(equal=first is None,accepted_rows=len(old),run_rows=len(new),first_difference_index=first,
        first_difference_time_s=None if first is None else new[first]['t_s'] if first<len(new) else old[first]['t_s'],first_difference_fields=diffkeys)


def visual_parity(accepted,run,base):
    old=read(Path(accepted)/'ticks.json',[]);new=read(Path(run)/'ticks.json',[])
    overlay_keys=('t_s','mode','raw_theta_J','theta_qp_J','reserves_J','qp_delta_peak_Nm','force_target_N','reference_x','phase','pending_command')
    overlay=_first_rows(old,new,overlay_keys)
    kinds={'human_guard_brake','controller_guard_terminal_latch','strict_fixed_yield_entry','verified_recover_started','verified_recover_handoff_track','candidate_failure','recontact_verified_brake'}
    def timeline(path):return [{k:e.get(k) for k in ('kind','time','mode','destination','reason')} for e in read(Path(path)/'events.json',[]) if e.get('kind') in kinds]
    eo,en=timeline(accepted),timeline(run);events_equal=eo==en
    physical=base['comparison']['all_arrays_value_or_numeric_bit_identical']
    return dict(native_physical_and_overlay_arrays_equal=physical,rendered_fast_overlay_fields=overlay,
        hybrid_event_timings_equal=events_equal,accepted_hybrid_events=eo,run_hybrid_events=en,
        need_new_visuals=not(physical and overlay['equal'] and events_equal),
        decision_scope='Reuse Stage6 visuals only if all logged native arrays, rendered overlays and hybrid event timings match; new conformance metadata alone is not treated as a physical movie change.')


def conformance(ticks,events,config,arrays):
    Tf=.001;gamma=np.array([config['gamma_E_J_s'],config['gamma_H_J_s']]);tol=1e-12
    updates=[e for e in events if e.get('kind')=='shaping_step'];byclock={};all_byclock={};violations=[]
    def bad(case,t,**detail):violations.append(dict(case=case,time_s=float(t),**detail))
    clock=lambda t:round(float(t),8)
    for e in updates:byclock.setdefault(clock(e['time']),[]).append(e)
    for e in events:all_byclock.setdefault(clock(e.get('time',-1)),[]).append(e)
    legal_pre_dispatch_updates=[]
    activations=0;limiters=0;inactive=0;active_zero=0;model_records=0;no_model=0;handoffs=[]
    tt=np.asarray([r['t_s'] for r in ticks]);native_t=np.asarray(arrays['t'])
    for i,r in enumerate(ticks):
        t=float(r['t_s']);raw=np.asarray(r.get('raw_theta_J'),float);theta=np.asarray(r.get('theta_qp_J'),float)
        previous=None if not i else ticks[i-1];allowed=bool(r.get('qp_allowed',False));guard=r.get('guard')
        es=byclock.get(clock(t),[])
        same=all_byclock.get(clock(t),[]);ready=[j for j,e in enumerate(same) if e.get('kind')=='guards_pass_ready_for_qp' and e.get('mode') in ('Track','Recover')];exits=[j for j,e in enumerate(same) if e.get('kind') in ('candidate_failure','planned_certified_brake')];step_indices=[j for j,e in enumerate(same) if e.get('kind')=='shaping_step']
        attempted_before_dispatch_exit=bool(not allowed and guard is None and es and ready and exits and max(step_indices)<min(ready)<min(exits) and all(e.get('mode') in ('Track','Recover') for e in es))
        if attempted_before_dispatch_exit:legal_pre_dispatch_updates.append(dict(time_s=t,dispatch_mode=r.get('mode'),cause=[same[j]['kind'] for j in exits],scope='shaping and QP were permitted before a later same-tick failure/dispatch transition; not an online QP in Brake'))
        if len(es)>1:bad('more_than_one_shaping_update_per_fast_tick',t,count=len(es))
        activation=bool(r.get('qp_activation',False));kind=r.get('shaping_update')
        if guard is not None and (allowed or activation):bad('QP_or_activation_on_guard_tick',t)
        if (not allowed or r.get('mode') not in ('Track','Recover')) and not attempted_before_dispatch_exit and es:bad('shaping_update_without_actual_QP_permission',t,mode=r.get('mode'),guard=guard)
        if not allowed and not attempted_before_dispatch_exit and previous is not None and not np.array_equal(theta,np.asarray(previous['theta_qp_J'])):bad('filter_changed_on_non_QP_tick',t)
        if allowed:
            if kind not in ('activation_init','limiter'):bad('missing_active_shaping_action',t,kind=kind)
            if not es:bad('missing_shaping_event_for_active_QP',t)
            if activation:
                activations+=1
                if kind!='activation_init' or not np.array_equal(theta,raw):bad('activation_did_not_initialize_both_raw',t,raw=raw.tolist(),theta=theta.tolist())
                if previous is not None and previous.get('qp_allowed'):bad('activation_reset_inside_continuously_QP_active_modes',t,previous_mode=previous.get('mode'))
            elif kind=='activation_init':bad('activation_label_without_flag',t)
            else:limiters+=1
            if previous is not None and not previous.get('qp_allowed') and not activation:bad('first_active_QP_missing_entry_initialization',t)
        for e in es:
            old=np.asarray(e['old_J']);bounded=np.asarray(e['bounded_J']);eraw=np.asarray(e['raw_J']);ek=e.get('update_kind')
            if ek=='activation_init':
                if not e.get('qp_activation') or not np.array_equal(bounded,eraw):bad('activation_event_raw_mismatch',t)
            elif ek=='limiter':
                expected=np.clip(eraw,old-gamma*Tf,old+gamma*Tf)
                if e.get('qp_activation') or np.max(abs(bounded-old))>np.max(gamma*Tf)+tol or np.any(abs(bounded-old)>gamma*Tf+tol) or not np.allclose(bounded,expected,rtol=0,atol=tol):bad('normal_limiter_exceeds_configured_rate_or_formula',t)
            else:bad('unknown_shaping_update_kind',t,kind=ek)
        if previous is not None and previous.get('mode')=='Recover' and r.get('mode')=='Track' and previous.get('qp_allowed') and allowed:
            handoffs.append(dict(time_s=t,activation=activation,shaping_update=kind))
            if activation or np.any(abs(theta-np.asarray(previous['theta_qp_J']))>gamma*Tf+tol):bad('Recover_to_Track_reset_or_rate_jump',t)
        q=r.get('qp');
        if not isinstance(q,dict):
            if allowed and r.get('qp_status')=='solved_nominal':no_model+=1
            continue
        info=q.get('soft_model',{});enabled=info.get('soft_enabled');branch=info.get('human_branch');slack=q.get('slack')
        if enabled is None or branch is None:bad('QP_model_record_missing_activity_metadata',t);continue
        model_records+=1
        if branch.get('definitely_inactive') and enabled[0]:bad('definitely_inactive_model_row_still_enabled',t)
        if not enabled[0]:
            inactive+=1
            if slack is None or len(slack)!=2 or slack[0]!=0.:bad('inactive_human_slack_not_exact_zero',t,slack=slack)
            if not branch.get('definitely_inactive') or branch.get('contact_active') or branch.get('activity_from_force_or_power'):bad('inactive_mask_without_current_structured_branch',t)
            if 'human_HOCBF' in q.get('active_soft_rows',[]):bad('inactive_HOCBF_reported_as_active',t)
        k=int(np.searchsorted(native_t,t-1e-9));k=min(k,len(native_t)-1)
        if branch.get('contact_active') and arrays['p_H'][k]==0.:
            active_zero+=1
            if not enabled[0]:bad('active_zero_power_port_disabled',t)
    violations.sort(key=lambda x:x['time_s'])
    cases=Counter(v['case'] for v in violations)
    checks=dict(actual_QP_activations_initialize_both_raw=bool(activations) and not any(k in cases for k in ('activation_did_not_initialize_both_raw','activation_event_raw_mismatch','first_active_QP_missing_entry_initialization')),
        normal_shaping_once_per_tick_within_gamma=not any(k in cases for k in ('more_than_one_shaping_update_per_fast_tick','normal_limiter_exceeds_configured_rate_or_formula','unknown_shaping_update_kind')),
        no_shaping_or_QP_activation_on_guard_or_nonQP_tick=not any(k in cases for k in ('QP_or_activation_on_guard_tick','shaping_update_without_actual_QP_permission','filter_changed_on_non_QP_tick')),
        no_activation_reset_inside_QP_modes=not any(k in cases for k in ('activation_reset_inside_continuously_QP_active_modes','activation_label_without_flag')),
        Recover_to_Track_retains_filter=bool(handoffs) and not any(k in cases for k in ('Recover_to_Track_reset_or_rate_jump',)),
        inactive_reported_slack_exact_zero=bool(inactive) and not any(k in cases for k in ('inactive_human_slack_not_exact_zero','inactive_HOCBF_reported_as_active')),
        inactive_mask_uses_structured_current_branch=not any(k in cases for k in ('inactive_mask_without_current_structured_branch','definitely_inactive_model_row_still_enabled')),
        active_zero_power_rows_retained=bool(active_zero) and not any(k in cases for k in ('active_zero_power_port_disabled',)),
        sampled_QP_records_have_activity_metadata=bool(model_records) and 'QP_model_record_missing_activity_metadata' not in cases,
        active_QP_ticks_have_shaping_log=not any(k in cases for k in ('missing_active_shaping_action','missing_shaping_event_for_active_QP')))
    return dict(checks=checks,violations=violations,first_violation=violations[0] if violations else None,
        activation_ticks=activations,normal_limiter_ticks=limiters,legal_QP_update_before_same_tick_dispatch_transition=legal_pre_dispatch_updates,shaping_events=len(updates),QP_model_records=model_records,inactive_model_records=inactive,
        active_zero_physical_power_model_records=active_zero,accelerated_zero_QP_ticks_without_full_model_record=no_model,
        accelerated_scope='Reference/prefix generators may store solved_nominal/zero-slack records without full soft-model dictionaries; their exact activity implementation is covered by focused tests and source audit, not invented from zero logged force here.',
        observation_coverage=dict(activation_observed=bool(activations),inactive_port_observed=bool(inactive),active_zero_power_observed=bool(active_zero),Recover_to_Track_handoff_observed=bool(handoffs)),
        Recover_to_Track_handoffs=handoffs,pending_QP_scope='QP dictionaries on pending Brake ticks were planned in earlier QP-active blocks; qp_allowed/activation controls actual-time online permission.')


def audit(accepted,run,*,kinematics=True):
    accepted,run=Path(accepted),Path(run)
    base=stage6_audit(accepted,run,kinematics=kinematics)
    ticks=read(run/'ticks.json',[]);events=read(run/'events.json',[]);summary=read(run/'summary.json');cfg=read(run/'config.json')['config']
    with np.load(run/'physical_log.npz',allow_pickle=False) as z:a={k:z[k].copy() for k in ('t','p_H')}
    source=main_ast_change(accepted,run);target=conformance(ticks,events,cfg,a)
    checks=dict(base['checks']);legacy_ast=checks.pop('frozen_main_runner_AST_unchanged')
    checks['main_runner_only_targeted_activation_and_guard_AST_changes']=source['only_allowed_change'];checks['offline_known_raw_guard_checked_before_QP_wiring_exact']=source.get('known_guard_before_QP_wiring_exact',False);checks.update(target['checks'])
    checks={k:bool(v) for k,v in checks.items()}
    failure=summary.get('first_failure')
    if failure is None and not summary.get('complete_continuous_pass'):failure=dict(stage='demo_coverage',failed_demo_checks=[k for k,v in summary.get('demo_checks',{}).items() if not v])
    parity=visual_parity(accepted,run,base)
    rejected=sorted(base['actual_rejected_proposals'],key=lambda x:x['time_s']);first_candidate=None
    if rejected:
        r=rejected[0];detail=r.get('detail',{});first_candidate=dict(actual_source_time_s=r['time_s'],unapplied_prospective_time_s=detail.get('time_s'),stage=detail.get('stage'),reason=detail.get('reason'),candidate_applied=False,interpretation='first rejected planning condition; current valid fallback may still preserve physical prefixes, so this is not an applied physical violation or proof of global impossibility')
    return dict(schema='stage7-saved-conformance-evidence-v1',scope='Read-only actual native records and source comparison; no dynamics/replay, no uniform or continuous guarantee.',accepted_stage6_path=str(accepted.resolve()),run_path=str(run.resolve()),
        checks=checks,passed_all_stage7_gates=all(checks.values()),first_failed_check=next((k for k,v in checks.items() if not v),None),actual_runner_first_failed_condition=failure,actual_runner_stop_time_s=summary.get('end_time_s'),failure_clock_scope='A preparation/proposal detail may name an unapplied private future time; actual physical stop time is reported separately.',first_rejected_candidate_condition=first_candidate,
        main_source=source,legacy_Stage6_exact_runner_AST_check=legacy_ast,conformance=target,visual_parity=parity,need_new_visuals=parity['need_new_visuals'],
        stage6_physical_ledger_compliance_evidence=base,reader_sha256=sha(Path(__file__)))


def main(argv=None):
    p=argparse.ArgumentParser(description=__doc__);p.add_argument('--accepted',type=Path,default=Path('results/stage6_solver_20261118/continuous_default_repaired'));p.add_argument('--run',type=Path,required=True);p.add_argument('--out',type=Path,required=True);p.add_argument('--skip-kinematics',action='store_true');args=p.parse_args(argv)
    if args.out.exists():raise FileExistsError('choose a fresh evidence path')
    d=audit(args.accepted,args.run,kinematics=not args.skip_kinematics);args.out.parent.mkdir(parents=True,exist_ok=True);args.out.write_text(json.dumps(d,indent=2,allow_nan=False)+'\n')
    print(json.dumps(dict(passed_all_stage7_gates=d['passed_all_stage7_gates'],first_failed_check=d['first_failed_check'],checks=len(d['checks']),need_new_visuals=d['need_new_visuals'],out=str(args.out))))
    return 0
if __name__=='__main__':raise SystemExit(main())
