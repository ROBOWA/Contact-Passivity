"""Frozen chronological capacity sizing from already recorded physical work.

Capacity is not initial energy. With initial available energy b0, cumulative
signed executed increments x (x0=0), M=max_prefix(x), D=M-x, the upper-capped
ledger is exactly b(C)=min(b0+x,C-D). No lower clipping or hypothetical refill
is introduced. Paid transfers, when present, are separate conserved jumps.
This module performs no MuJoCo dynamics or controller/prediction computation.
"""
import argparse
import hashlib
import json
from pathlib import Path

import numpy as np


def capped_profile(increments,initial,capacity):
    increments=np.asarray(increments,float)
    if increments.ndim!=1 or not np.isfinite(increments).all():
        raise ValueError('finite chronological one-dimensional increments required')
    if not np.isfinite(initial) or initial<0 or capacity<initial or not np.isfinite(capacity):
        raise ValueError('finite capacity must cover unchanged nonnegative initial energy')
    x=np.r_[0.,np.cumsum(increments)]
    maximum=np.maximum.accumulate(x);drawdown=maximum-x
    initial_limb=initial+x;capacity_limb=capacity-drawdown
    balance=np.minimum(initial_limb,capacity_limb)
    spill=np.maximum(0.,initial+maximum-capacity)
    return dict(x=x,prefix_maximum=maximum,drawdown=drawdown,
        initial_energy_limb=initial_limb,capacity_limb=capacity_limb,
        balance=balance,cumulative_upper_spill=spill,
        upper_spill=np.diff(spill),initial_energy=float(initial),capacity=float(capacity))


def chronological_increments(arrays,transfers=(),*,native_step_s=None):
    """Settle native work first, then any paid jump at that same boundary.

Returned native_index=-1 denotes an actual bookkeeping jump, not a physical
integration step. Transfer timestamps can bind to a recorded native endpoint
within the existing 1ns clock tolerance; original timestamps are retained.
"""
    t=np.asarray(arrays['t'],float);end=np.asarray(arrays['t_end'],float);dt=end-t
    if dt.shape!=t.shape or np.any(dt<=0) or not np.isfinite(dt).all():
        raise ValueError('positive finite native integration intervals required')
    if native_step_s is not None:
        if not np.isfinite(native_step_s) or native_step_s<=0 or np.any(abs(dt-native_step_s)>1e-9):
            raise ValueError('declared actual native ledger quadrature must match recorded clocks')
        dt=np.full(len(t),float(native_step_s))
    dE=dt*(np.asarray(arrays['c_T'])+np.asarray(arrays['c_R'])-np.asarray(arrays['P_a']))
    dH=-dt*np.asarray(arrays['p_H'])
    times=list(end);original_times=list(end);E=list(dE);H=list(dH)
    kinds=['native']*len(t);indices=list(range(len(t)));priority=[0]*len(t)
    for event in transfers:
        now=float(event['time_s']);delta=float(event['delta_J'])
        if not np.isfinite(now) or not np.isfinite(delta) or delta<0:
            raise ValueError('finite nonnegative actual paid transfers required')
        j=int(np.argmin(abs(end-now)));aligned=float(end[j]) if abs(end[j]-now)<=1e-9 else now
        times.append(aligned);original_times.append(now);E.append(-delta);H.append(delta)
        kinds.append('paid_transfer');indices.append(-1);priority.append(1)
    order=np.lexsort((priority,times))
    return dict(time_s=np.asarray(times)[order],original_time_s=np.asarray(original_times)[order],
        dE_J=np.asarray(E)[order],dH_J=np.asarray(H)[order],kind=np.asarray(kinds)[order],
        native_index=np.asarray(indices)[order],native_dt_s=dt,initial_time_s=float(t[0]))


def analyse_arrays(arrays,*,available_capacity_J=8.,transfers=(),initial_available_J=3.,
                   initial_human_J=.0042,human_capacity_J=.006,native_step_s=None):
    nodes=chronological_increments(arrays,transfers,native_step_s=native_step_s)
    E=capped_profile(nodes['dE_J'],initial_available_J,available_capacity_J)
    H=capped_profile(nodes['dH_J'],initial_human_J,human_capacity_J)
    total=E['balance']+H['balance'];payments=nodes['kind']=='paid_transfer'
    jump=np.diff(total)[payments]
    return dict(nodes=nodes,E=E,H=H,jump_conservation_max_J=float(abs(jump).max(initial=0.)),
        controller_floor_pass=bool(E['balance'].min()>=0),
        human_floor_pass=bool(H['balance'].min()>=0),
        transfer_jump_conservation=bool(np.all(abs(jump)<=1e-12)),
        transferred_J=float(sum(event['delta_J'] for event in transfers)))


def profile_summary(result):
    E,H=result['E'],result['H'];nodes=result['nodes'];negative=np.flatnonzero(E['balance'][1:]<0)
    return dict(initial_available_J=E['initial_energy'],available_capacity_J=E['capacity'],
        absolute_Ec_initial_J=1.+E['initial_energy'],absolute_Ec_cap_J=1.+E['capacity'],
        final_available_J=float(E['balance'][-1]),minimum_available_J=float(E['balance'].min()),
        initial_energy_limb_min_J=float(E['initial_energy_limb'].min()),
        capacity_limb_min_J=float(E['capacity_limb'].min()),
        upper_spill_J=float(E['cumulative_upper_spill'][-1]),
        maximum_drawdown_J=float(E['drawdown'].max()),
        no_controller_spill_capacity_J=float(E['initial_energy']+E['prefix_maximum'].max()),
        H_initial_J=H['initial_energy'],H_capacity_J=H['capacity'],
        H_final_J=float(H['balance'][-1]),H_min_J=float(H['balance'].min()),
        first_controller_floor_failure=None if not len(negative) else
            dict(node=int(negative[0]),time_s=float(nodes['time_s'][negative[0]]),
                 balance_J=float(E['balance'][negative[0]+1])),
        controller_floor_pass=result['controller_floor_pass'],human_floor_pass=result['human_floor_pass'],
        transferred_J=result['transferred_J'],jump_conservation_max_J=result['jump_conservation_max_J'],
        transfer_jump_conservation=result['transfer_jump_conservation'])


def size(source,*,old_run=None,target_capacity_J=8.):
    source=Path(source)
    with np.load(source) as z:arrays={k:z[k].copy() for k in
        ('t','t_end','P_a','p_H','c_T','c_R')}
    original=analyse_arrays(arrays,available_capacity_J=3.)
    target=analyse_arrays(arrays,available_capacity_J=target_capacity_J)
    report=dict(schema='stage8-frozen-chronological-capacity-v1',
        source=str(source),source_bytes=source.stat().st_size,
        source_sha256=hashlib.sha256(source.read_bytes()).hexdigest(),
        formula='x0=0; x=sum(dt*(cT+cR-Pa))-sum(actual_paid_Delta); M=max_prefix(x); D=M-x; b(C)=min(3+x,C-D)',
        only_capacity_changes=True,initial_available_J=3.,initial_absolute_Ec_J=4.,
        unchanged_H_initial_J=.0042,unchanged_H_capacity_J=.006,physical_dynamics_rerun=False,
        native_samples=len(arrays['t']),duration_s=float(np.sum(arrays['t_end']-arrays['t'])),
        recorded_credits_J=float(np.sum((arrays['c_T']+arrays['c_R'])*(arrays['t_end']-arrays['t']))),
        recorded_actuator_work_J=float(np.sum(arrays['P_a']*(arrays['t_end']-arrays['t']))),
        original_capacity=profile_summary(original),target_capacity=profile_summary(target),
        recommendation='Test available capacity 8 J (absolute Ec cap9 J), retaining initial bE3 J/Ec4 J and BH4.2mJ. This preserves regeneration instead of introducing initial energy.',
        limitation='Frozen recorded nominal work only. Whole-loop guards, changed future reserves, QP, all physical prefixes and joint successors require a fresh original-budget initial-state run; no future physical motion or acceptance is inferred.')
    if old_run is not None:
        old_run=Path(old_run);ticks=json.loads((old_run/'ticks.json').read_text())
        faults=[e for e in json.loads((old_run/'events.json').read_text()) if e.get('kind')=='candidate_failure']
        cutoff=faults[0]['time'] if faults else float('inf')
        old_t=np.array([r['t_s'] for r in ticks]);selected=np.flatnonzero(old_t<cutoff-1e-9)
        margins=[];minimum=None
        # Frozen raw-threshold comparison stops before the old run's first
        # changed applied mode. It is not a new reserve/guard prediction.
        for k in selected:
            when=old_t[k];j=int(np.searchsorted(arrays['t_end'],when+1e-10,side='right'))
            if j>=len(target['E']['balance']):continue
            raw=ticks[k].get('raw_theta_J')
            if raw is None:continue
            margin=float(target['E']['balance'][j]-raw[0]);margins.append(margin)
            if minimum is None or margin<minimum['margin_J']:
                minimum=dict(time_s=float(when),margin_J=margin,available_J=float(target['E']['balance'][j]),
                    frozen_raw_threshold_J=raw[0],frozen_reserve_J=ticks[k].get('reserves_J'))
        report['known_old_raw_threshold_comparison']=dict(source=str(old_run),
            cutoff_before_first_old_fault_s=None if not np.isfinite(cutoff) else cutoff,
            compared_fast_ticks=len(margins),minimum_E_margin=minimum,
            scope='comparison to already recorded old raw packets before prior altered mode; thresholds beyond this prefix are unknown for the new capacity and are not invented')
    return report,target


def main(argv=None):
    p=argparse.ArgumentParser(description=__doc__);p.add_argument('--source',type=Path,required=True)
    p.add_argument('--old-run',type=Path);p.add_argument('--out',type=Path,required=True)
    a=p.parse_args(argv)
    if a.out.exists():raise FileExistsError(a.out)
    report,target=size(a.source,old_run=a.old_run)
    a.out.parent.mkdir(parents=True,exist_ok=True)
    a.out.write_text(json.dumps(report,indent=2,allow_nan=False)+'\n')
    profile=a.out.with_suffix('.npz')
    np.savez_compressed(profile,time_s=np.r_[target['nodes']['initial_time_s'],target['nodes']['time_s']],
        x=target['E']['x'],D=target['E']['drawdown'],initial_energy_limb=target['E']['initial_energy_limb'],
        capacity_limb=target['E']['capacity_limb'],b_E=target['E']['balance'],B_H=target['H']['balance'])
    print(json.dumps(dict(original=report['original_capacity'],target=report['target_capacity'],
        known_raw=report.get('known_old_raw_threshold_comparison'))))


if __name__=='__main__':main()
