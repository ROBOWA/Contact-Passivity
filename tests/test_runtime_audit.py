"""Checks for timing attribution; these do not execute a robot simulation."""
import json
import sys
import types

import numpy as np
import pytest

from kuka_table_sim.runtime_audit import RuntimeAudit,distribution,_sim_time


def test_nested_exclusive_subtracts_child_once(monkeypatch,tmp_path):
    wall=iter((100,120,140,200));cpu=iter((10,12,14,20))
    monkeypatch.setattr('kuka_table_sim.runtime_audit.time.perf_counter_ns',lambda:next(wall))
    monkeypatch.setattr('kuka_table_sim.runtime_audit.time.process_time_ns',lambda:next(cpu))
    audit=RuntimeAudit(tmp_path)
    with audit.span('parent'):
        with audit.span('child'):pass
    child,parent=audit.spans
    assert child['inclusive_ns']==20
    assert parent['inclusive_ns']==100
    assert parent['exclusive_ns']==80
    assert parent['cpu_exclusive_ns']==8
    assert child['parent_id']==parent['id']


def test_imported_aliases_restore_even_when_call_raises(tmp_path):
    module=types.ModuleType('kuka_table_sim._audit_alias_test')
    def fail():raise RuntimeError('expected test fault')
    module.first=module.second=fail;sys.modules[module.__name__]=module
    audit=RuntimeAudit(tmp_path);audit.observe_threads=lambda label:None
    try:
        audit._alias(fail,'test.alias')
        assert module.first is module.second and module.first is not fail
        with pytest.raises(RuntimeError,match='expected test fault'):module.first()
        assert audit.spans[0]['exception']=='RuntimeError'
        audit.__exit__(None,None,None)
        assert module.first is fail and module.second is fail
    finally:
        sys.modules.pop(module.__name__,None)


def test_alias_installation_does_not_wrap_an_already_wrapped_alias_twice(tmp_path):
    module=types.ModuleType('kuka_table_sim._audit_repeated_alias_test')
    module.call=lambda:42;sys.modules[module.__name__]=module
    audit=RuntimeAudit(tmp_path)
    try:
        audit._alias(module.call,'candidate.realized')
        first=module.call
        audit._alias(module.call,'candidate.realized')
        assert module.call is first
        assert module.call()==42
        assert len(audit.spans)==1
    finally:
        audit.__exit__(None,None,None)
        sys.modules.pop(module.__name__,None)


def test_block_admission_and_commit_not_claimed_per_tick(tmp_path):
    audit=RuntimeAudit(tmp_path)
    with audit.span('runner.applied'):
        with audit.span('planning.stage10_prefix'):pass
        with audit.span('native.commit.block',dict(fast_steps=10,simulation_time_s=1.)):pass
        with audit.span('admission.stage10_certificate'):pass
        with audit.span('native.commit.block',dict(fast_steps=5,simulation_time_s=1.01)):pass
    blocks=audit._blocks()
    assert len(blocks)==2 and blocks[0]['cold_initial_block']
    assert not blocks[1]['cold_initial_block']
    for block in blocks:
        assert block['complete_block_wall_s']>=block['native_commit_wall_s']
        assert block['admission_wall_s']>=0
        assert block['amortized_wall_ms_per_fast_step']*block['fast_steps']==pytest.approx(block['complete_block_wall_s']*1000)
        assert 'not per-tick hardware latency' in block['scope']


def test_small_sample_quantiles_and_budget_counts_are_qualified():
    d=distribution((.0005,.0015,.003))
    assert d['n']==3 and d['over_1ms']==2 and d['over_2ms']==1
    assert d['max_ms']==3.
    assert 'p99 unreliable' in d['quantile_scope']


def test_non_simulation_arrays_and_dicts_have_no_time():
    for value in (np.zeros(7),np.empty(0),{},dict(data=np.zeros(3)),
                  types.SimpleNamespace(state=np.empty(0)),
                  types.SimpleNamespace(state='SLIDE'),
                  types.SimpleNamespace(data=memoryview(b'123'))):
        assert _sim_time(value) is None
    assert _sim_time(types.SimpleNamespace(data=types.SimpleNamespace(time=3.25)))==3.25
    assert _sim_time(types.SimpleNamespace(state=np.array([4.5,1.])))==4.5


def test_metadata_failures_do_not_change_wrapped_result_or_exception(tmp_path,monkeypatch):
    audit=RuntimeAudit(tmp_path)
    def broken(*args,**kwargs):raise ValueError('instrumentation only')
    monkeypatch.setattr(audit,'_metadata',broken)
    monkeypatch.setattr(audit,'_result',broken)
    fn=audit._wrapper(lambda x:x+1,'test.fail_open')
    assert fn(2)==3
    assert 'instrumentation_metadata_error' in audit.spans[0]['metadata']
    assert 'instrumentation_result_metadata_error' in audit.spans[0]['result']
    def actual_failure():raise RuntimeError('actual function failure')
    with pytest.raises(RuntimeError,match='actual function failure'):
        audit._wrapper(actual_failure,'test.actual_failure')()
