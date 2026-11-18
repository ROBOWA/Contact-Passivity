import json

import numpy as np

from kuka_table_sim.demo_evidence_audit import audit_folder


def write(folder,name,value):
    (folder/name).write_text(json.dumps(value))


def test_saved_audit_separates_applied_qp_pending_and_actual_guard_reason(tmp_path):
    rows=[dict(t_s=1.+k*.001,mode=mode,qp_delta_peak_Nm=delta,pending_command=pending,
        theta_qp_J=[.1,.001],raw_theta_J=[.1,.001],actual_balances_J=balance,guard=guard)
        for k,(mode,delta,pending,balance,guard) in enumerate([
            ('Track',.02,False,[1.,.01],None),('Brake',.2,True,[.05,.0005],'human'),
            ('Yield',0.,False,[.05,.0005],None)])]
    write(tmp_path,'ticks.json',rows)
    write(tmp_path,'inputs.json',[dict(name='strong',time_s=1.)])
    write(tmp_path,'events.json',[dict(kind='candidate_failure',time=1.001,reason='qp_solver_failure')])
    write(tmp_path,'config.json',dict(config=dict(gamma_E_J_s=5.,gamma_H_J_s=.1)))
    write(tmp_path,'transfers.json',[dict(delta_J=.001,contact_active=True,sum_error_J=1e-6)])
    times=1.+np.arange(12)*.00025;pH=np.repeat([1.,-.5,0.],4)
    np.savez_compressed(tmp_path/'physical_log.npz',t=times,t_end=times+.00025,
        p_H=pH,b_E=np.ones(12),B_H=np.full(12,.01),ledger_error=np.zeros((12,2)),
        human_force=np.zeros((12,3)))
    audit=audit_folder(tmp_path)
    assert audit['applied_corrections']==1 and audit['pending_rows']==1
    assert audit['episodes']['strong']['first_guard_or_fault']['reason']=='qp_solver_failure'
    assert audit['episodes']['strong']['first_correction_s']==1.
    assert audit['E_guard_priority_violations_s']==[1.001,1.002]
    assert audit['transfers']['during_contact']==1 and audit['coherent_saved_prefix']
    assert audit['physical']['human_signed_work_J']==.0005
    assert audit['physical']['human_outgoing_work_J']==.001
    assert audit['physical']['human_incoming_work_J']==.0005


def test_summary_failure_is_compact_and_repeated_terminal_events_are_collapsed(tmp_path):
    write(tmp_path,'summary.json',dict(passed=False,first_failure=dict(stage='candidate',
        reason='qp_solver_failure',qp=dict(status='level2_solver_failure',large_unused=[42]*10000,
        diagnostics=dict(level2_status='maximum iterations reached')))))
    write(tmp_path,'events.json',[dict(kind='controller_guard_terminal_latch',time=k*.001)
                                 for k in range(1000)])
    audit=audit_folder(tmp_path)
    assert len(audit['transitions'])==1 and audit['transitions'][0]['repeat_count']==1000
    assert audit['first_failure']['qp']['status']=='level2_solver_failure'
    assert len(json.dumps(audit))<2500


def test_episode_counts_use_declared_window_and_do_not_label_shortening_as_failure(tmp_path):
    write(tmp_path,'inputs.json',[dict(name='strong',time_s=1.,end_s=1.6)])
    write(tmp_path,'ticks.json',[dict(t_s=t,mode='Track',qp_delta_peak_Nm=.1)
                                 for t in [1.1,2.]])
    write(tmp_path,'attempts.json',[dict(time_s=1.1,reason='shorten_nonzero_long_queue')])
    episode=audit_folder(tmp_path)['episodes']['strong']
    assert episode['applied_corrections']==1 and episode['window_end_s']==1.6
    assert episode['first_proposal_rejection'] is None
