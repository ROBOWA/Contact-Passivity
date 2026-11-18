"""Exact-Stage4B-parameter funding/dwell/recontact components from audited states.

These are independent boundary branches from saved actual modes, never spliced
into the accepted main run. Prior controller/physical states are reconstructed
from actual commands; fresh current continuation and transport are bootstrapped.
"""
from dataclasses import replace,asdict
from pathlib import Path
from time import perf_counter
import argparse,copy,json
import numpy as np
import mujoco
from .circular_reference import make_circle_sim
from .energy_state import HybridSnapshot
from .oracle_physics import HumanPort
from .dual_ledger import LedgerConfig
from .dual_fast_step import snapshot_signature,FastSnapshot
from .common_brake import CommonBrakeRollout,BrakeConfig
from .compliant_yield import requested_yield_torque,apply_torque_limits
from .continuous_demo import DemoConfig,ContinuationCache,activate_hand,write,state
from .demo_runtime import RuntimeContactLedger,batch_commit
from .demo_hands import CompositeHand
from .demo_recovery import prepare_recovery,transfer_admission,funding_budget
from .demo_supervision import route_ref,route_verifier,preflight_block
from .recovery_certificate import ExactRecoveryCertificate,RouteIdentity,certify_route
from .recovery_supervisor import RecoverySupervisor,RecoveryContinuationVerification
from .dual_supervisor import SupervisorConfig,ReserveMessage,SettledBalances,YieldEntryVerification,Mode
from .paid_recovery import PaidRecovery,RecoveryConfig as PaidConfig
from .spring_hand import SmoothHandAnchor,QuinticAnchor

ACCEPTED=Path('results/stage4b-continuous-attempt6-20261118')
SEEDS=Path('results/stage5_boundaries_20261118/actual_recovery_seeds')
CONFIG=DemoConfig()


def load_seed(tag,*,bank=None,extra=None):
 info=json.loads((SEEDS/('snapshot_'+tag+'.json')).read_text());snap=HybridSnapshot.load(SEEDS/('snapshot_'+tag+'.npz'))
 sim=snap.fork(make_circle_sim(record=False));sim.data.qfrc_actuator[:]=snap.previous
 program=CompositeHand.from_dict(json.loads((SEEDS/'global_hand_program.json').read_text()))
 now=float(sim.data.time);past=CompositeHand(tuple(e for e in program.episodes if e.end<=now+1e-8))
 if extra is not None:past=past.with_episode(extra(sim,now))
 paid=PaidRecovery(PaidConfig(transfer_rate_J_s=CONFIG.transfer_rate_J_s,target_B_H_J=CONFIG.B_target_J,
      no_contact_dwell_s=CONFIG.no_contact_dwell_s,max_contact_gap_s=.0003,eta_E_J=CONFIG.eta_E_J,eta_H_J=CONFIG.eta_H_J))
 with np.load(ACCEPTED/'physical_log.npz') as z:
  for t in z['t'][z['t']<now-1e-10]:paid.observe_contact(float(t),bool(program.contact_active(float(t))))
 tx=json.loads((ACCEPTED/'transfers.json').read_text());previous=[r['time_s'] for r in tx if r['time_s']<=now+1e-10]
 if previous:paid._last_slow=max(previous)
 ec=info['E_c_J'] if bank is None else 1.+bank
 cfg=LedgerConfig(ec,1.,info['B_H_J'],1.+CONFIG.b_E0_J,CONFIG.H_cap_J)
 obs=RuntimeContactLedger(sim,cfg,paid,past,carry_previous_known=True);sim.power_observer=obs;sim.disturbance=obs.human.apply;obs.sample_contact(now)
 return sim,past,info


def ongoing(sim,hand,horizon=2.5):
 common=CommonBrakeRollout(sim,hand=hand,config=BrakeConfig(yield_duration_s=CONFIG.yield_s));initial=state(sim);s=initial;commands=[]
 for _ in range(round(horizon/.001)):
  d,*_=common._evaluate(s);tau=apply_torque_limits(requested_yield_torque(common.model,d,common.replay.arm),s.previous,common.replay.arm.torque_limit,np.array(common.config.limits.slew_Nm_s),.001)
  r=common.replay.replay(s,tau)
  if not r.accepted:raise RuntimeError('ongoing piY physical/floor prefix:'+str(r.reasons))
  v=r.trace['balances'][-1];s=FastSnapshot(r.final_state,float(v[0]+s.E_min),float(v[1]),s.E_min,s.E_cap,s.H_cap,r.trace['tau_a'][-1]);commands.append(tau)
 result=common.replay_tail(initial,np.asarray(commands),['Yield']*len(commands))
 identity=RouteIdentity.capture(common,hand_trace_id=hand.fingerprint(),reference_id='audited-ongoing-piY',pending_id='same-current-actual-torque')
 return ExactRecoveryCertificate(result.feasible,result.first_failure,identity,tuple(result.snapshots),result.commands,result.requested_commands,result.phases,result.trace,0,result,{},result.seconds,dict(native_step_s=.00025,fast_step_s=.001,scope='ongoing fixed piY'),None,common,common.replay)


def strict_verifier(ref,now,signature):
 return route_verifier(ref,now,signature)


def bootstrap(sim,cert,info,mode='Yield'):
 now=float(sim.data.time);manager=RecoverySupervisor(SupervisorConfig(eta_E_J=CONFIG.eta_E_J,eta_H_J=CONFIG.eta_H_J,
 gamma_E_J_s=CONFIG.gamma_E_J_s,gamma_H_J_s=CONFIG.gamma_H_J_s,yield_power_tolerance_W=1e-7),event_prefix='stage5-recovery')
 ref=route_ref(cert,0,now,'fresh-current-continuation');manager.initialize(now,ReserveMessage(0,now,now,now,*cert.remaining_reserves(0),ref.identifier),ref,snapshot_signature(state(sim)),strict_verifier)
 if mode=='Yield':
  assert info['source_handoff_mode']=='Yield'
  manager.resume_audited_yield(now,info['strict_Yield_entry_s'],YieldEntryVerification(snapshot_signature(state(sim)),now,manager.config.fixed_yield_policy_id,True,True,True,True,float(max(0.,cert.trace['pH'].max())),len(cert.commands)*.001))
 else:
  assert mode==info['source_handoff_mode']=='Recover'
  # Independent fixture initialization from an AUDITED ACTUAL hybrid mode,
  # before any new fast tick/force step; this is not an invented transition.
  manager.mode=Mode.RECOVER;manager.strict_yield_entry_time=info['strict_Yield_entry_s']
  manager._event('restored_actual_Recover_snapshot',now,source='actual_recovery_seeds',source_mode=info['source_handoff_mode'])
 manager.note_slow_sample(now);return manager,ref


def advance(sim,manager,cert,cursor,count,*,first_done=True):
 pre=preflight_block(manager,cert,cursor,count,first_tick_done=first_done)
 if pre.count!=count or pre.manager.failure:raise RuntimeError('preflight failed:'+str(pre.manager.failure))
 batch_commit(sim,cert,cursor,count,policy_modes=pre.policy_modes,pending_commands=cert.commands[cursor:cursor+count])
 cursor+=count;manager=pre.manager
 if cursor<len(cert.commands):
  ref=route_ref(cert,cursor,float(sim.data.time),'actual-successor');assert manager.install_continuation(ref,float(sim.data.time),snapshot_signature(state(sim)),strict_verifier)
 return manager,cursor,pre.rows


def settle_guard(manager,sim,cert,cursor,last=None):
 now=float(sim.data.time);s=state(sim)
 if manager.slow_due(now):
  order=manager.reserve.order+1+len(manager._queue);ref=route_ref(cert,cursor,now,'current');manager.schedule_reserve(ReserveMessage(order,now,now,now+.002+.001*(order%2),*cert.remaining_reserves(cursor),ref.identifier),now);manager.note_slow_sample(now)
 maxp=0. if last is None else float(last['pH'].max())
 result=manager.fast_tick(now,SettledBalances(now,*s.balances,maxp),snapshot_signature(s),strict_verifier)
 if result.failure:raise RuntimeError(result.failure)


def summarize(out,sim,manager,rows,case,info,details):
 a=sim.power_observer.arrays() if sim.power_observer.rows else {};np.savez_compressed(out/'physical_log.npz',**a);write(out/'ticks.json',rows);write(out/'events.json',manager.events)
 yi=np.repeat([r['mode'] in ('Yield','TerminalYield') for r in rows],4);n=len(a.get('t',[]))
 assert n==4*len(rows)
 report=dict(case_id=case,evidence_kind='applied_recovery_boundary',source_sha='e2cce534871ed9eff351373757255886e32cd224',source_seed=info,
  config=asdict(CONFIG),details=details,final_mode=manager.mode.value,terminal_latched=manager.terminal_latched,
  minimum_balances_J=[float(a['b_E'].min()),float(a['B_H'].min())] if n else state(sim).balances,
  ledger_closure_max_J=float(abs(a['ledger_error']).max()) if n else 0.,power_identity_max_W=float(abs(a['power_identity_error']).max()) if n else 0.,
  max_positive_Yield_pH_W=float(max(0.,a['p_H'][yi].max())) if yi.any() else None,positive_Yield_work_J=float(np.maximum(a['p_H'][yi],0).sum()*.00025) if yi.any() else None,
  physical_horizon_s=float(sim.data.time)-info['actual_time_s'],native_rows=n,scope='independent branch from actual source state; fresh valid supervisor bootstrap, no main-run splice',
  outcome='pass',first_failure=None,artifact_dir=str(out.resolve()))
 write(out/'summary.json',report);return report


def funding(out):
 out=Path(out);out.mkdir(parents=True,exist_ok=False);sim,hand,info=load_seed('28p15');quiet=ongoing(sim,hand);manager,ref=bootstrap(sim,quiet,info)
 settle_guard(manager,sim,quiet,0)
 prepared,error=prepare_recovery(sim,hand,manager,CONFIG,ContinuationCache())
 if error:raise RuntimeError('adequate actual seed recovery proposal failed:'+str(error))
 cert=prepared['cert'];activate_hand(sim,prepared['program']);ref=route_ref(cert,0,float(sim.data.time),'actual-plan');assert manager.install_continuation(ref,float(sim.data.time),snapshot_signature(state(sim)),strict_verifier)
 # The exact configured queued one millisecond precedes the first payment.
 manager,cursor,rows=advance(sim,manager,cert,0,1);now=float(sim.data.time);sim.power_observer.sample_contact(now);before=state(sim);budget=funding_budget(cert,cursor,before,now)
 audits=[];td=sim.power_observer.paid.step(now,Mode.YIELD,False,sim.power_observer.ledger,snapshot_signature(before),budget,
    lambda p:transfer_admission(p,cert,cursor,manager,CONFIG,diagnostics=audits))
 assert td.verification and td.verification.valid and td.amount_J>0
 cert=td.verification.continuation;cursor=0;after=state(sim);ref=route_ref(cert,0,now,'post-paid');assert manager.install_continuation(ref,now,snapshot_signature(after),strict_verifier)
 settle_guard(manager,sim,cert,0)
 manager,cursor,rr=advance(sim,manager,cert,0,1);rows.extend(rr)
 detail=dict(transaction=vars(td),funding=asdict(budget),jump_before=before.balances,jump_after=after.balances,contact_active=False,
     full_funding_verified=td.full_funding_verified,post_paid_continuation_valid=True,admission_audits=audits)
 # Do not serialize certificate objects in financial evidence.
 detail['transaction']={k:v for k,v in vars(td).items() if k not in ('proposal','verification','contact')}
 (out/'adequate').mkdir();good=summarize(out/'adequate',sim,manager,rows,'exact_main_funding',info,detail)
 # Independent component-only initial bank, same actual q/v/controller/H and
 # capacity; no financial reset after the first physical step.
 base_budget=funding_budget(prepared['cert'],0,prepared['cert'].snapshots[0],info['actual_time_s'])
 gap=CONFIG.B_target_J-info['B_H_J'];required=gap+base_budget.E_debit_J+base_budget.R_end_E_J+CONFIG.eta_E_J
 lowbank=required-1e-6
 low,lowhand,lowinfo=load_seed('28p15',bank=lowbank);lowcert=ongoing(low,lowhand);lm,lr=bootstrap(low,lowcert,lowinfo)
 ls=state(low);lb=replace(base_budget,sampled_at=float(low.data.time),state_signature=snapshot_signature(ls))
 decision=low.power_observer.paid.step(float(low.data.time),Mode.YIELD,False,low.power_observer.ledger,snapshot_signature(ls),lb,lambda proposal: None)
 assert decision.full_funding_insufficient and decision.amount_J==0 and np.array_equal(ls.balances,state(low).balances)
 lm.terminal_funding_failure(float(low.data.time),snapshot_signature(ls),lr,strict_verifier,direct_yield=True)
 assert lm.mode==Mode.TERMINAL_YIELD
 lowrows=[];cursor=0;last=None
 while cursor<len(lowcert.commands):
  low.power_observer.sample_contact(float(low.data.time));low.power_observer.paid.step(float(low.data.time),Mode.TERMINAL_YIELD,True,low.power_observer.ledger,snapshot_signature(state(low)))
  settle_guard(lm,low,lowcert,cursor,last);N=min(100,len(lowcert.commands)-cursor);start=cursor;lm,cursor,rs=advance(low,lm,lowcert,cursor,N);lowrows.extend(rs);last={k:v[4*(cursor-1):4*cursor] for k,v in lowcert.trace.items()}
 (out/'insufficient').mkdir();bad=summarize(out/'insufficient',low,lm,lowrows,'exact_main_funding_insufficient',lowinfo,
   dict(component_only_initial_budget=True,initial_available_E_J=lowbank,full_gap_J=gap,required_bound_J=required,epsilon_below_J=1e-6,
      transfer_amount_J=decision.amount_J,funding_reason=decision.reason,financial_state_unchanged_on_denial=True,
      interpretation='chosen full refill/Recover admission bound failed; not proof no physical recovery policy exists'))
 return [good,bad]


def incoming(sim,now):
 d=mujoco.MjData(sim.model);d.qpos[:]=sim.data.qpos;d.qvel[:]=sim.data.qvel;mujoco.mj_kinematics(sim.model,d);mujoco.mj_comPos(sim.model,d)
 point=HumanPort(sim.model).sample(d,np.zeros(3))[0]
 return SmoothHandAnchor(QuinticAnchor(point+[0,0,.005],point+[0,0,.007],now+.3,.2),40.,5.,start=now,ramp=.15,hold=.45)


def dwell(out):
 out=Path(out);out.mkdir(parents=True,exist_ok=False)
 def delayed(sim,now):
  e=incoming(sim,now+.1);e.ramp=.05;e.hold=.05
  return e
 sim,hand,info=load_seed('27p85',extra=delayed);cert=ongoing(sim,hand);manager,ref=bootstrap(sim,cert,info);rows=[];cursor=0;last=None;decisions=[]
 while float(sim.data.time)<info['actual_time_s']+.6-1e-9:
  now=float(sim.data.time);contact=sim.power_observer.sample_contact(now);td=sim.power_observer.paid.step(now,manager.mode,False,sim.power_observer.ledger,snapshot_signature(state(sim)))
  decisions.append(dict(t_s=now,contact_active=contact.contact_active,recontact=contact.recontact,dwell_ready=contact.dwell_ready,no_contact_duration_s=contact.no_contact_duration_s,amount_J=td.amount_J,reason=td.reason))
  settle_guard(manager,sim,cert,cursor,last);start=cursor;manager,cursor,rs=advance(sim,manager,cert,cursor,1);rows.extend(rs);last={k:v[4*(cursor-1):4*cursor] for k,v in cert.trace.items()}
 assert all(r['amount_J']==0 for r in decisions)
 recontacts=[r for r in decisions if r['recontact']];ready=[r for r in decisions if r['dwell_ready']]
 assert recontacts and ready and ready[0]['t_s']>=hand.episodes[-1].end+.3-1e-8
 write(out/'contact_and_transfer.json',decisions)
 return summarize(out,sim,manager,rows,'exact_main_dwell_recontact',info,dict(contact_profile=hand.episodes[-1].to_dict() if hasattr(hand.episodes[-1],'to_dict') else hand.to_dict(),first_recontact_s=recontacts[0]['t_s'],first_new_dwell_ready_s=ready[0]['t_s'],transfer_total_J=0.,interpretation='no funding plan supplied after dwell; tests independent contact reset/denial, not a second full rejoin'))


def connector(out):
 out=Path(out);out.mkdir(parents=True,exist_ok=False);sim,hand,info=load_seed('30p0',extra=incoming);now=float(sim.data.time)
 planned=np.load(ACCEPTED/'recovery_planned_0.npz');blocks=json.loads((ACCEPTED/'blocks.json').read_text())
 block=next(b for b in blocks if b['start_s']-1e-8<=now<b['start_s']+b['steps']*.001-1e-8)
 end=block['start_s']+block['steps']*.001;pending=planned['tau_a'][::4][(planned['t'][::4]>=now-1e-8)&(planned['t'][::4]<end-1e-8)]
 assert len(pending)==round((end-now)/.001)
 common=CommonBrakeRollout(sim,hand=hand,config=BrakeConfig(yield_duration_s=CONFIG.yield_s))
 initial=state(sim);identity=RouteIdentity.capture(common,hand_trace_id=hand.fingerprint(),reference_id='actual-Recover-recontact',pending_id='actual-precommitted-Recover-prefix')
 # Prefix is unavoidable already planned torque, then fresh actual common stop.
 cert=certify_route(common,initial,pending,identity=identity,prefix_phase='Recover')
 if not cert.feasible:
  write(out/'summary.json',dict(case_id='exact_main_connector_recontact',outcome='halted_unverified',first_failure=cert.first_failure,pending_steps=len(pending),meaning='fixture cannot verify new external input; real human force is not rejectable'));return json.loads((out/'summary.json').read_text())
 manager,ref=bootstrap(sim,cert,info,mode='Recover');contact=sim.power_observer.sample_contact(now)
 assert contact.contact_active
 # Initialization already checks the fresh current route. Recontact gets a
 # separately identified same-time handle to that newly computed route, not
 # the old conditional no-contact connector or an unverified stored suffix.
 fresh=route_ref(cert,0,now,'newly-verified-known-recontact')
 manager.recontact(now,snapshot_signature(state(sim)),contact.contact_active,fresh,strict_verifier)
 assert manager.mode==Mode.BRAKE
 rows=[];cursor=0;last=None
 while cursor<len(cert.commands):
  sim.power_observer.sample_contact(float(sim.data.time));sim.power_observer.paid.step(float(sim.data.time),manager.mode,manager.terminal_latched,sim.power_observer.ledger,snapshot_signature(state(sim)))
  settle_guard(manager,sim,cert,cursor,last);N=min(100,len(cert.commands)-cursor);start=cursor;manager,cursor,rs=advance(sim,manager,cert,cursor,N);rows.extend(rs);last={k:v[4*(cursor-1):4*cursor] for k,v in cert.trace.items()}
 return summarize(out,sim,manager,rows,'exact_main_connector_recontact',info,dict(pending_steps=len(pending),pending_horizon_s=len(pending)*.001,source_mode='actual Connector',actual_force_profile=hand.to_dict(),transfer_total_J=sim.power_observer.ledger.refill,first_contact_bit_at_zero_force=True,old_conditional_connector_not_reused=True))


def main(argv=None):
 p=argparse.ArgumentParser(description=__doc__);p.add_argument('--out',type=Path,required=True);a=p.parse_args(argv);a.out.mkdir(parents=True,exist_ok=False);reports=[]
 for name,fn in [('funding',funding),('dwell',dwell),('connector',connector)]:
  print('CASE',name,flush=True)
  try:r=fn(a.out/name);reports.extend(r if isinstance(r,list) else [r]);print('DONE',name,flush=True)
  except Exception as exc:
   r=dict(case_id=name,outcome='halted_unverified',first_failure=dict(stage='boundary_driver',type=type(exc).__name__,reason=str(exc)));write(a.out/(name+'_failure.json'),r);reports.append(r);print(json.dumps(r),flush=True)
 write(a.out/'summary.json',dict(source_sha='e2cce534871ed9eff351373757255886e32cd224',cases=reports,scope='independent actual-state branches with exact main parameters; canonical main unchanged'))
 return 0
if __name__=='__main__':raise SystemExit(main())
