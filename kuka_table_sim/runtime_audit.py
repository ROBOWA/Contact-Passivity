"""Opt-in, synchronous wall/CPU profiling of existing offline simulation paths.

This module only wraps existing functions.  It changes no solver options,
commands, inputs, policies, state or acceptance rules.  Import before entering
the context is outside the measured run.  High-frequency accounting and native
steps are aggregated; larger calls retain nested spans.  Inclusive and exclusive
times are distinct, and simulated reserve-packet clocks are never wall timers.
"""
from __future__ import annotations

from collections import Counter, defaultdict
from contextlib import contextmanager
from functools import wraps
import gzip
import hashlib
import importlib
import ctypes
import json
import os
from pathlib import Path
import platform
import subprocess
import sys
import threading
import time

import numpy as np


def distribution(seconds):
    """Observed samples, not independent tail quantiles or a WCET bound."""
    a=np.asarray(seconds,float)
    if not len(a):return dict(n=0)
    return dict(n=len(a),mean_ms=float(a.mean()*1e3),median_ms=float(np.median(a)*1e3),
        p95_ms=float(np.percentile(a,95)*1e3),p99_ms=float(np.percentile(a,99)*1e3),
        max_ms=float(a.max()*1e3),over_1ms=int(np.sum(a>.001)),over_2ms=int(np.sum(a>.002)),
        quantile_scope='small descriptive sample; p99 unreliable' if len(a)<100 else
            'observed correlated sequence; no worst-case guarantee')


def _simple(value):
    if isinstance(value,np.generic):return value.item()
    if isinstance(value,np.ndarray):return value.tolist()
    if isinstance(value,Path):return str(value)
    if isinstance(value,dict):return {str(k):_simple(v) for k,v in value.items()}
    if isinstance(value,(tuple,list)):return [_simple(v) for v in value]
    if isinstance(value,(str,int,float,bool)) or value is None:return value
    return str(value)


def _sim_time(value):
    # NumPy arrays also expose .data, but it is a memoryview, not MjData.
    # Only actual native-data-like objects and numeric snapshot arrays qualify.
    # This observer must never change an underlying function's behavior.
    try:
        data=getattr(value,'data',None)
        stamp=getattr(data,'time',None)
        if stamp is not None:return float(stamp)
        state=getattr(value,'state',None)
        if isinstance(state,(np.ndarray,list,tuple)) and len(state):
            stamp=state[0]
            if np.isscalar(stamp) and not isinstance(stamp,(str,bytes)):
                return float(stamp)
    except (AttributeError,TypeError,ValueError,IndexError):
        pass
    return None


def process_thread_count():
    """Read actual OS threads; Darwin task port refs are released immediately."""
    if sys.platform=='darwin':
        try:
            lib=ctypes.CDLL('/usr/lib/libSystem.B.dylib')
            task=ctypes.c_uint.in_dll(lib,'mach_task_self_').value
            ports=ctypes.POINTER(ctypes.c_uint)();count=ctypes.c_uint()
            lib.task_threads.argtypes=[ctypes.c_uint,ctypes.POINTER(ctypes.POINTER(ctypes.c_uint)),ctypes.POINTER(ctypes.c_uint)]
            lib.mach_port_deallocate.argtypes=[ctypes.c_uint,ctypes.c_uint]
            lib.vm_deallocate.argtypes=[ctypes.c_uint,ctypes.c_uint64,ctypes.c_uint64]
            if lib.task_threads(task,ctypes.byref(ports),ctypes.byref(count))!=0:return None
            result=int(count.value)
            for i in range(count.value):lib.mach_port_deallocate(task,ports[i])
            lib.vm_deallocate(task,ctypes.cast(ports,ctypes.c_void_p).value,count.value*ctypes.sizeof(ctypes.c_uint))
            return result
        except (AttributeError,ValueError,OSError):return None
    try:
        return int(next(x.split(':')[1] for x in Path('/proc/self/status').read_text().splitlines() if x.startswith('Threads:')))
    except (OSError,StopIteration,ValueError):return None


class RuntimeAudit:
    """Use ``with RuntimeAudit(out) as audit: result=run_applied_case(...)``.

    Call ``audit.save(result_metadata=...)`` after the context.  Exceptions still
    restore every patched alias/method.  Output is a compact summary, per-block
    admission/commit timing, per-decision timing, and compressed raw nested spans.
    No diagnostic matrix LP is mislabelled as an online shaping solve.
    """
    def __init__(self,out,*,label='audit'):
        self.out=Path(out);self.label=label
        self.spans=[];self._stacks=defaultdict(list);self._next_id=0
        self._patches=[];self._patched=set();self._aggregate=defaultdict(list)
        self._aggregate_cpu=defaultdict(list);self._exclusive=defaultdict(list)
        self._thread_observations=[];self._entered=False
        self._highs_calls=0

    def _role(self):
        names=[x['label'] for x in self._stacks[threading.get_ident()]]
        if any(x=='offline.yield_counterfactual' for x in names):return 'offline_counterfactual'
        if any(x.startswith('offline.') for x in names):return 'offline_diagnostic'
        if any(x.startswith('native.commit') for x in names):return 'executed_native'
        if 'successor.certify_route' in names or 'backup.plan' in names:return 'hypothetical_continuation'
        if 'supervisor.preflight' in names:return 'forecast_supervisor'
        if any(x.startswith('candidate.') for x in names) or any('plan_prefix' in x for x in names):return 'candidate_prediction'
        return 'actual_dispatch_or_setup'

    @contextmanager
    def span(self,label,metadata=None,*,detail=True):
        stack=self._stacks[threading.get_ident()]
        self._next_id+=1
        role=('offline_counterfactual' if label=='offline.yield_counterfactual' else
            'offline_diagnostic' if label.startswith('offline.') else self._role())
        frame=dict(id=self._next_id,parent_id=next((x['id'] for x in reversed(stack) if x['detail']),None),
            label=label,detail=detail,thread_id=threading.get_ident(),role=role,
            metadata=metadata or {},children_ns=0,children_cpu_ns=0)
        frame['start_ns']=time.perf_counter_ns();frame['cpu_start_ns']=time.process_time_ns()
        stack.append(frame)
        try:yield frame
        except BaseException as exc:
            frame['exception']=type(exc).__name__;raise
        finally:
            cpu_end=time.process_time_ns();end=time.perf_counter_ns()
            stack.pop();wall=end-frame['start_ns'];cpu=cpu_end-frame['cpu_start_ns']
            frame.update(end_ns=end,inclusive_ns=wall,exclusive_ns=max(0,wall-frame.pop('children_ns')),
                cpu_inclusive_ns=cpu,cpu_exclusive_ns=max(0,cpu-frame.pop('children_cpu_ns')))
            if stack:
                stack[-1]['children_ns']+=wall;stack[-1]['children_cpu_ns']+=cpu
            key=(label,frame['role'])
            self._aggregate[key].append(wall*1e-9);self._aggregate_cpu[key].append(cpu*1e-9)
            self._exclusive[key].append(frame['exclusive_ns']*1e-9)
            if detail:self.spans.append(frame)

    def _metadata(self,label,args,kwargs):
        meta={}
        if args:
            obj=args[0];t=_sim_time(obj)
            if t is not None:meta['simulation_time_s']=t
            if label.startswith(('replay.','matrix.','power.')) and len(args)>1:
                t=_sim_time(args[1])
                if t is not None:meta['simulation_time_s']=t
                meta.update(sim_truth=bool(getattr(obj,'sim_truth',False)),class_name=type(obj).__name__)
                if hasattr(args[1],'balances'):meta['balances_J']=np.asarray(args[1].balances).tolist()
            if label=='candidate.realized' and len(args)>1:
                meta['simulation_time_s']=_sim_time(args[1]);meta['balances_J']=np.asarray(args[1].balances).tolist()
            if label=='solver.candidate' and len(args)>8:
                meta.update(torque_variables=len(args[0]),hard_rows=int(np.asarray(args[5]).shape[0]),
                    soft_rows=int(np.asarray(args[7]).shape[0]),max_iter=kwargs.get('max_iter',30000),
                    formulation=kwargs.get('level2_formulation','augmented'))
                if kwargs.get('soft_enabled') is not None:meta['soft_enabled']=np.asarray(kwargs['soft_enabled']).tolist()
            if label in ('planning.stage10_prefix','planning.main_prefix'):
                if len(args)>2:meta['requested_fast_steps']=int(args[2])
                meta['zero_only']=bool(kwargs.get('zero_only',False))
            if label in ('native.commit.block','native.commit.private'):
                if len(args)>3:meta.update(cursor=int(args[2]),fast_steps=int(args[3]))
                if len(args)>4:meta['dispatch_modes']=dict(Counter(str(x) for x in args[4]))
            if label=='admission.stage10_certificate' and len(args)>2:
                meta['queued_fast_steps']=len(args[2])
            if label=='admission.cache_build' and len(args)>3:
                meta['queued_fast_steps']=len(args[3]);meta['reference']=kwargs.get('reference','Track')
                meta['simulation_time_s']=_sim_time(args[1])
            if label=='successor.certify_route' and len(args)>2:
                meta['queued_fast_steps']=len(args[2]);meta['simulation_time_s']=_sim_time(args[1])
            if label=='backup.plan' and len(args)>1:
                source=getattr(args[1],'snapshot',args[1]);meta['simulation_time_s']=_sim_time(source)
                if hasattr(obj,'config'):
                    meta.update(brake_duration_s=obj.config.brake_duration_s,yield_duration_s=obj.config.yield_duration_s,
                        initial_delay_steps=obj.config.initial_delay_steps,strategy=obj.config.strategy)
            if label=='supervisor.fast_tick' and len(args)>1:
                meta.update(simulation_time_s=float(args[1]),mode=str(getattr(obj,'mode','unknown')))
            if label=='solver.highs':
                A=kwargs.get('A_ub');meta['inequality_shape']=None if A is None else list(A.shape)
            if label=='solver.osqp_setup':
                meta.update(P_shape=list(kwargs['P'].shape),A_shape=list(kwargs['A'].shape))
            if label.startswith('io.'):
                value=args[0]
                if isinstance(value,(str,Path)):meta['path']=str(value)
        return meta

    def _result(self,label,result):
        if label=='solver.highs':
            self._highs_calls+=1
            if self._highs_calls<=3:
                with self.span('trace.thread_observation',detail=False):
                    self.observe_threads('after_HiGHS_call_'+str(self._highs_calls))
            return dict(status=int(result.status),success=bool(result.success),
                process_threads_after_call=(self._thread_observations[-1].get('process_threads') if self._highs_calls<=3 else None),
                backend_threads_option='not overridden; HiGHS default auto')
        if label=='candidate.realized':
            _,row,reason=result
            return dict(status=row.get('status'),reason=reason,delta_peak_Nm=row.get('delta_peak_Nm'),
                active_hard_rows=row.get('active_rows',[]),active_soft_rows=row.get('active_soft_rows',[]),
                solver_attempts=len(row.get('solver_attempts',[])),bounded_retry=row.get('bounded_retry',False))
        if label=='solver.candidate':return dict(status=result.status,solved=result.solved,solver_timings_s=result.timings)
        if label=='solver.osqp_solve':return dict(status=result.info.status,iterations=int(result.info.iter))
        if label.startswith('replay.'):
            return dict(accepted=bool(result.accepted),reasons=result.reasons,
                native_samples=len(result.trace.get('t',[])))
        if label=='backup.plan':
            return dict(feasible=bool(result.feasible),first_failure=result.first_failure,
                fast_steps=len(result.commands),reserve_J=np.asarray(result.reserves_J).tolist())
        if label=='successor.certify_route':
            return dict(feasible=bool(result.feasible),first_failure=result.first_failure,
                fast_steps=len(result.commands))
        if label=='admission.cache_build':
            value,failure=result
            return dict(accepted=value is not None,first_failure=failure,
                selected_duration_s=None if value is None else value.get('selected_brake_duration_s'))
        if label=='admission.stage10_certificate':
            return dict(feasible=bool(result.feasible),first_failure=result.first_failure,
                trials=result.metadata.get('stage10_brake_trials',[]))
        if label.startswith('planning.'):
            value,error=result
            return dict(accepted=value is not None,first_failure=error,
                returned_fast_steps=0 if value is None else len(value['commands']))
        return {}

    def _wrapper(self,fn,label,detail=True):
        @wraps(fn)
        def wrapped(*args,**kwargs):
            try:metadata=self._metadata(label,args,kwargs)
            except Exception as exc:
                metadata=dict(instrumentation_metadata_error=type(exc).__name__+': '+str(exc))
            with self.span(label,metadata,detail=detail) as frame:
                result=fn(*args,**kwargs)
            # Serialization/result metadata is outside this function's timer,
            # but remains in its enclosing caller's exclusive wall time.
            try:frame['result']=_simple(self._result(label,result))
            except Exception as exc:
                frame['result']=dict(instrumentation_result_metadata_error=type(exc).__name__+': '+str(exc))
            return result
        return wrapped

    def _alias(self,fn,label,detail=True):
        if id(fn) in self._patched:return
        self._patched.add(id(fn));wrapped=self._wrapper(fn,label,detail)
        self._patched.add(id(wrapped))
        for name,module in tuple(sys.modules.items()):
            if not name.startswith('kuka_table_sim') or module is None:continue
            for key,value in tuple(vars(module).items()):
                if value is fn:
                    self._patches.append((module,key,fn));setattr(module,key,wrapped)

    def _method(self,cls,key,label,detail=True):
        # Only descriptors defined on this class: inherited method is patched at
        # its owner and must not be wrapped twice through a subclass alias.
        if key not in cls.__dict__:return
        fn=cls.__dict__[key]
        self._patches.append((cls,key,fn));setattr(cls,key,self._wrapper(fn,label,detail))

    def __enter__(self):
        if self._entered:raise RuntimeError('audit context cannot be reentered')
        self._entered=True
        names=('stage10_stress_core','stage9_study','stage9_candidate','demo_qp','dual_candidate_qp',
            'lexicographic_recovery','stage3_supervised_study','continuous_demo','stage5_wrench',
            'dual_fast_step','common_brake','demo_runtime','demo_supervision','dual_supervisor',
            'dual_ledger','holding','recovery_certificate','stage5_feasibility','stage5_applied','compliant_yield')
        modules={n:importlib.import_module('kuka_table_sim.'+n) for n in names}
        functions={
            'stage10_stress_core':{'run_applied_case':'runner.applied_case','_run_applied':'runner.applied',
                'load_source':'setup.load_source','nominal':'model.stage10_nominal','plan_prefix':'planning.stage10_prefix',
                'realized_candidate':'candidate.realized',
                'certificate':'admission.stage10_certificate','commit_native':'native.commit.block'},
            'stage9_study':{'run':'runner.main'},
            'continuous_demo':{'physical_nominal':'model.main_nominal','plan_prefix':'planning.main_prefix','write':'io.json_write'},
            'stage9_candidate':{'realized_candidate':'candidate.realized'},
            'demo_qp':{'candidate':'candidate.raw','solve_with_retry':'solver.retry'},
            'dual_candidate_qp':{'solve_candidate':'solver.candidate','linprog':'solver.highs'},
            'lexicographic_recovery':{'minimize':'solver.slsqp_recovery','nnls':'solver.optimality_nnls'},
            'recovery_certificate':{'certify_route':'successor.certify_route'},
            'demo_supervision':{'preflight_block':'supervisor.preflight'},
            'demo_runtime':{'batch_commit':'native.commit.block','commit_batch':'native.commit.private',
                'prepare_batch':'native.prepare_transaction'},
            'stage5_feasibility':{'diagnose_hard_rows':'offline.hard_LP_diagnostic'},
            'compliant_yield':{'replay_fixed_yield':'offline.yield_counterfactual'},
            'stage5_applied':{'clone':'model.clone'},
        }
        for module,items in functions.items():
            for key,label in items.items():
                if hasattr(modules[module],key):self._alias(getattr(modules[module],key),label)
        for name in ('dual_fast_step','stage5_wrench'):
            cls=modules[name].FastReplay if name=='dual_fast_step' else modules[name].DirectFastReplay
            for key,label,detail in [('__init__','setup.replay_model',True),('replay','replay.fast_step',True),
                    ('linearize','matrix.finite_difference',True),('local_power_rows','power.soft_rows',True),
                    ('_kinematics','model.endpoint_kinematics',False)]:self._method(cls,key,label,detail)
        for name,clsname in [('common_brake','CommonBrakeRollout'),('stage5_wrench','DirectCommonBrakeRollout')]:
            cls=getattr(modules[name],clsname)
            for key,label,detail in [('__init__','setup.backup_model',True),('plan','backup.plan',True),
                    ('_evaluate','model.current_dynamics',False)]:self._method(cls,key,label,detail)
        for key in ('fast_tick','schedule_reserve','deliver_due','install_continuation','candidate_fault'):
            self._method(modules['dual_supervisor'].DualSupervisor,key,'supervisor.'+key,True)
        self._method(modules['continuous_demo'].ContinuationCache,'build','admission.cache_build')
        self._method(modules['dual_ledger'].DualLedger,'settle','accounting.settle',False)
        self._method(modules['dual_ledger'].DualLedger,'paid_refill','accounting.paid_transfer',True)
        for key in ('pre','post'):
            self._method(modules['dual_ledger'].DualLedgerObserver,key,'observer.'+key,False)
        self._method(modules['holding'].Simulation,'step','simulation.step',False)
        osqp=importlib.import_module('osqp')
        self._method(osqp.OSQP,'setup','solver.osqp_setup')
        self._method(osqp.OSQP,'solve','solver.osqp_solve')
        # File compression is offline cost, not optimization time. Patch only
        # this Python process; the original function is restored on context exit.
        self._patches.append((np,'savez_compressed',np.savez_compressed))
        np.savez_compressed=self._wrapper(np.savez_compressed,'io.npz_compress_write')
        self.observe_threads('before_run')
        return self

    def __exit__(self,*exc):
        for obj,key,fn in reversed(self._patches):setattr(obj,key,fn)
        self._patches=[]
        self.observe_threads('after_run')
        return False

    def observe_threads(self,label):
        """Actual process thread count, sampled OUTSIDE the measured run calls."""
        count=process_thread_count()
        self._thread_observations.append(dict(label=label,process_threads=count,
            wall_counter_ns=time.perf_counter_ns(),scope='actual process threads, not a BLAS/HiGHS thread assertion'))

    def call(self,fn,*args,**kwargs):
        """Include even a callable imported before alias installation."""
        with self.span('runner.profiled_call',dict(callable=fn.__module__+'.'+fn.__name__)):
            return fn(*args,**kwargs)

    def _blocks(self):
        commits=sorted((s for s in self.spans if s['label']=='native.commit.block'),key=lambda s:s['start_ns'])
        roots=[s for s in self.spans if s['label'] in ('runner.applied','runner.main')]
        blocks=[];previous=None
        for span in commits:
            root=next((r for r in roots if r['start_ns']<=span['start_ns']<r['end_ns']),None)
            start=previous['end_ns'] if previous is not None and root is not None and previous['start_ns']>=root['start_ns'] else (root['start_ns'] if root else span['start_ns'])
            count=span['metadata'].get('fast_steps',0)
            blocks.append(dict(index=len(blocks),commit_span_id=span['id'],
                simulation_start_s=span['metadata'].get('simulation_time_s'),fast_steps=count,
                cold_initial_block=previous is None,admission_wall_s=(span['start_ns']-start)*1e-9,
                native_commit_wall_s=span['inclusive_ns']*1e-9,
                complete_block_wall_s=(span['end_ns']-start)*1e-9,
                amortized_wall_ms_per_fast_step=None if not count else (span['end_ns']-start)*1e-6/count,
                scope='actual source-state available after prior commit -> admitted block native completion; includes synchronous planning and certification; not per-tick hardware latency'))
            previous=span
        return blocks

    def _decisions(self):
        decisions=[]
        nominal=defaultdict(list)
        for span in sorted(self.spans,key=lambda x:x['start_ns']):
            if span['label'] in ('model.stage10_nominal','model.main_nominal'):
                nominal[span['parent_id']].append(span)
            if span['label']!='candidate.realized':continue
            matches=nominal[span['parent_id']]
            prior=matches[-1] if matches else None
            data=span['metadata'];result=span.get('result',{})
            decisions.append(dict(index=len(decisions),span_id=span['id'],simulation_time_s=data.get('simulation_time_s'),
                balances_J=data.get('balances_J'),candidate_s=span['inclusive_ns']*1e-9,
                nominal_s=None if prior is None else prior['inclusive_ns']*1e-9,
                nominal_through_candidate_s=None if prior is None else (span['end_ns']-prior['start_ns'])*1e-9,
                status=result.get('status'),reason=result.get('reason'),delta_peak_Nm=result.get('delta_peak_Nm'),
                solver_attempts=result.get('solver_attempts'),bounded_retry=result.get('bounded_retry'),
                active_soft_rows=result.get('active_soft_rows'),active_hard_rows=result.get('active_hard_rows'),
                role=span['role'],scope='chronological prospective QP decision; applied status requires matching committed tape'))
        return decisions

    def save(self,*,result_metadata=None):
        self.out.mkdir(parents=True,exist_ok=True)
        spans=sorted(self.spans,key=lambda s:s['start_ns'])
        with gzip.open(self.out/'spans.jsonl.gz','wt') as f:
            for span in spans:f.write(json.dumps(_simple(span),separators=(',',':'))+'\n')
        blocks=self._blocks();decisions=self._decisions()
        groups={}
        for (label,role),values in sorted(self._aggregate.items()):
            groups[label+' / '+role]=dict(inclusive=distribution(values),exclusive=distribution(self._exclusive[(label,role)]),
                process_cpu=distribution(self._aggregate_cpu[(label,role)]),
                inclusive_total_s=sum(values),exclusive_total_s=sum(self._exclusive[(label,role)]))
        decision_groups={}
        for name,predicate in [
            ('nominal',lambda x:x['status']=='solved_nominal'),
            ('active_over_01Nm',lambda x:(x.get('delta_peak_Nm') or 0)>.01),
            ('rejected_or_infeasible',lambda x:x.get('reason') is not None),
            ('retry',lambda x:(x.get('solver_attempts') or 0)>1)]:
            selected=[x for x in decisions if predicate(x)]
            decision_groups[name]=dict(n=len(selected),candidate=distribution([x['candidate_s'] for x in selected]),
                nominal_through_candidate=distribution([x['nominal_through_candidate_s'] for x in selected if x['nominal_through_candidate_s'] is not None]))
        # Preserve first solver calls separately, without silently discarding
        # initialization from the primary chronological distribution.
        solver_calls=[s for s in spans if s['label']=='solver.candidate']
        summary=dict(schema='kuka-nested-runtime-audit-v1',label=self.label,
            machine=dict(platform=platform.platform(),python=platform.python_version(),numpy=np.__version__,
                scipy=importlib.import_module('scipy').__version__,mujoco=importlib.import_module('mujoco').__version__,
                osqp=importlib.import_module('osqp').__version__,
                thread_environment={k:os.environ.get(k) for k in ('OMP_NUM_THREADS','OPENBLAS_NUM_THREADS','MKL_NUM_THREADS','VECLIB_MAXIMUM_THREADS')}),
            thread_observations=self._thread_observations,groups=groups,decision_groups=decision_groups,
            decisions=len(decisions),blocks=len(blocks),
            initial_solver_call=None if not solver_calls else _simple(solver_calls[0]),
            warm_solver_calls=distribution([s['inclusive_ns']*1e-9 for s in solver_calls[1:]]),
            subsequent_process_solver_calls=distribution([s['inclusive_ns']*1e-9 for s in solver_calls[1:]]),
            solver_lifecycle=dict(OSQP='fresh OSQP object and setup each augmented attempt; warm_starting=False',
                HiGHS='fresh _Highs/passModel/run per scipy linprog invocation; no LP basis reuse',
                legacy_warm_solver_calls_key='subsequent calls in a warm Python/library process only; not solver state warm-start reuse'),
            block_admission=distribution([b['admission_wall_s'] for b in blocks]),
            complete_block=distribution([b['complete_block_wall_s'] for b in blocks]),
            amortized_ms_per_fast_step=[b['amortized_wall_ms_per_fast_step'] for b in blocks],
            result_metadata=result_metadata or {},limitations=[
                'Instrumentation adds unquantified wrapper/metadata overhead; no tolerance or acceptance changes.',
                'Nested inclusive durations overlap. Rank summed EXCLUSIVE durations; do not add inclusive rows.',
                'Process CPU can exceed wall time when libraries use threads; actual thread samples do not identify each backend pool.',
                'Full applied runner includes cold admission and post-run metrics/I/O/counterfactuals, separated by labels.',
                'Private future proposal decisions are not automatically actual applied commands. Match committed tape.',
                'Observed p95/p99/max are descriptive, correlated, finite samples; no WCET/realtime/robust guarantee.',
                'Block amortization describes this synchronous offline planner, not a1ms command deadline.'])
        for name,value in [('summary.json',summary),('blocks.json',blocks),('decisions.json',decisions)]:
            (self.out/name).write_text(json.dumps(_simple(value),indent=2)+'\n')
        paths=[self.out/n for n in ('summary.json','blocks.json','decisions.json','spans.jsonl.gz')]
        manifest=dict(schema='kuka-runtime-audit-manifest-v1',files=[dict(path=str(p.resolve()),bytes=p.stat().st_size,
            sha256=hashlib.sha256(p.read_bytes()).hexdigest()) for p in paths])
        (self.out/'manifest.json').write_text(json.dumps(manifest,indent=2)+'\n')
        return summary
