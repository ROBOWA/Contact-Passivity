"""Saved fast-node guard close-ups; no simulated states or inferred crossing times."""
from __future__ import annotations

import argparse
import hashlib
import json
from pathlib import Path

import numpy as np


def iter_json_array(path, chunk_size=1 << 20):
    """Stream a top-level JSON array without retaining its complete history."""
    decoder=json.JSONDecoder()
    with Path(path).open() as stream:
        buf='';started=False;done=False
        while not done:
            more=stream.read(chunk_size)
            if not more and not buf.strip():
                if started and not done:raise ValueError('Incomplete JSON array')
                break
            buf+=more
            if not started:
                buf=buf.lstrip()
                if not buf:continue
                if not buf.startswith('['):raise ValueError('Expected JSON array')
                buf=buf[1:];started=True
            while True:
                buf=buf.lstrip()
                if buf.startswith(','):buf=buf[1:].lstrip()
                if buf.startswith(']'):done=True;break
                if not buf:break
                try:value,end=decoder.raw_decode(buf)
                except json.JSONDecodeError:
                    if not more:raise
                    break
                yield value
                buf=buf[end:]
            if not more and not done:raise ValueError('Incomplete JSON array')


def guard_nodes(path,guards,half_window_s=.022):
    rows=[[] for _ in guards]
    for tick in iter_json_array(path):
        t=tick['t_s']
        for group,guard in zip(rows,guards):
            if abs(t-guard['time_s'])<=half_window_s+1e-10:
                group.append(dict(time_s=t,banks_J=tick['actual_balances_J'],
                    reserves_J=tick['reserves_J'],raw_J=tick['raw_theta_J'],shaped_J=tick['theta_qp_J'],
                    mode=tick['mode'],order=tick.get('reserve_order'),age_s=tick.get('reserve_age_s')))
        if t>max(g['time_s'] for g in guards)+half_window_s:break
    return rows


def make_guard_figures(results,out):
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    results=Path(results);out=Path(out);out.mkdir(parents=True,exist_ok=False)
    readout=json.loads((results/'independent_audit_readout.json').read_text())
    guards=readout['guard_table'];groups=guard_nodes(results/'ticks.json',guards)
    manifest=dict(schema='stage10-actual-fast-node-guard-figures-v1',source=str(results.resolve()),
        source_readout_sha256=hashlib.sha256((results/'independent_audit_readout.json').read_bytes()).hexdigest(),figures=[])
    for guard,rows in zip(guards,groups):
        channel=1 if guard['guard']=='human' else 0;name='H' if channel else 'E'
        event=guard['time_s'];t=np.array([r['time_s'] for r in rows]);x=(t-event)*1e3
        bank=np.array([r['banks_J'][channel] for r in rows])*1e3
        R=np.array([r['reserves_J'][channel] for r in rows])*1e3
        raw=np.array([r['raw_J'][channel] for r in rows])*1e3
        shaped=np.array([r['shaped_J'][channel] for r in rows])*1e3
        i=int(np.argmin(abs(t-event)));previous=i-1
        if i<1 or abs(t[i]-event)>1e-8:raise ValueError('Missing actual event/pre-event fast nodes')
        fig,axes=plt.subplots(1,2,figsize=(12.6,4.4),constrained_layout=True)
        for ax in axes:
            ax.plot(x,bank,'o-',ms=3,lw=1.7,color='#245a91',label=f'actual {"BH" if channel else "bE"} (fast-node start)')
            ax.step(x,R,where='post',color='#7d8792',ls=':',lw=1.5,label='common backup R')
            ax.step(x,raw,where='post',color='#c34b39',lw=1.6,label='raw switch R + eta')
            ax.step(x,shaped,where='post',color='#8058a3',ls='--',lw=1.6,label='shaped QP theta')
            ax.axvline(0,color='#34485b',lw=1,label='actual guard dispatch tick')
            receive=(guard['latest_received_packet']['time']-event)*1e3
            ax.axvline(receive,color='#b19b66',ls=':',lw=1,label='actual latest packet receipt')
            ax.set_xlabel('Time relative to actual guard dispatch [ms]');ax.set_ylabel('Available energy [mJ]');ax.grid(alpha=.17)
        axes[0].axhline(0,color='#283d4f',lw=1,label='physical floor = 0')
        axes[0].set_ylim(bottom=0);axes[0].set_title('Physical floor, reserve and shaping are separate')
        around=np.r_[bank[max(0,i-3):i+2],raw[max(0,i-3):i+2]];span=max(float(np.ptp(around)),.035 if channel else .18)
        axes[1].set_ylim(float(around.min()-span*.3),float(around.max()+span*.3));axes[1].set_xlim(-3.5,1.5)
        axes[1].scatter(x[[previous,i]],bank[[previous,i]],s=65,facecolors='white',edgecolors='#245a91',zorder=5)
        axes[1].set_title('Actual pre/event nodes; no interpolated crossing')
        pre_margin=bank[previous]-raw[previous];now_margin=bank[i]-raw[i]
        fig.suptitle(f'{name} raw guard at actual t={event:.3f}s | Track → Brake\n'
            f'pre margin {pre_margin:+.6f}mJ → event {now_margin:+.6f}mJ; '
            +('E remains positive: reserve condition, not exhaustion' if not channel else 'QP shaping remains below raw H switch'),fontsize=12)
        axes[0].legend(fontsize=8,loc='best')
        note=(f'At guard: bank={bank[i]:.6f}, R={R[i]:.6f}, raw={raw[i]:.6f}, shaped={shaped[i]:.6f} mJ. '
            f'Packet sampled {guard["latest_received_packet"]["sampled_at"]:.3f}s, actually received {guard["latest_received_packet"]["time"]:.3f}s; guard age {guard["reserve_age_s"]*1e3:.1f}ms. '
            +('Raw and shaped overlap through the E guard; later raw updates may differ while QP shaping is suspended. ' if not channel else '')
            +'Lines join saved fast nodes only; finite sampled evidence. No QP on guard tick.')
        fig.text(.01,-.035,note,fontsize=8,wrap=True)
        path=out/f'{name}_guard_zoom.png';fig.savefig(path,dpi=160,bbox_inches='tight');plt.close(fig)
        record=dict(guard=guard,pre_event=rows[previous],event_node=rows[i],nodes=rows,
            filename=path.name,bytes=path.stat().st_size,sha256=hashlib.sha256(path.read_bytes()).hexdigest(),scope=note)
        manifest['figures'].append(record)
    (out/'guard_nodes.json').write_text(json.dumps(manifest,indent=2)+'\n')
    return manifest


if __name__=='__main__':
    p=argparse.ArgumentParser(description=__doc__);p.add_argument('--results',type=Path,required=True);p.add_argument('--out',type=Path,required=True)
    a=p.parse_args();d=make_guard_figures(a.results,a.out);print(json.dumps([dict(file=r['filename'],bytes=r['bytes'],sha256=r['sha256']) for r in d['figures']]))
