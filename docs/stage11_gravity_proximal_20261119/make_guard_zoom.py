"""Saved-data display of the actual E guard and the distinct third fallback.

No simulation or command generation. The physical zero floors are unchanged.
"""
import argparse
import hashlib
import json
from pathlib import Path

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
import numpy as np


def sha(p):
    return hashlib.sha256(Path(p).read_bytes()).hexdigest()


def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('--results',type=Path,required=True)
    p.add_argument('--out',type=Path,required=True)
    a=p.parse_args();r=a.results
    ticks=json.loads((r/'ticks.json').read_text())
    events=json.loads((r/'events.json').read_text())
    cfg=json.loads((r/'config.json').read_text())['config']
    if cfg.get('controller_accounting')!='gravity_settled':
        raise ValueError('actual gravity-settled run required')
    with np.load(r/'physical_log.npz') as z:
        t=z['t'].copy();ec=z['E_c_start'].copy()
        bh=z['B_H_start'].copy();emin=float(np.median(z['E_c']-z['b_E']))
    tt=np.asarray([x['t_s'] for x in ticks]);raw=np.asarray([x['raw_theta_J'] for x in ticks])
    shaped=np.asarray([x['theta_qp_J'] for x in ticks])
    event=next(x for x in events if x.get('kind')=='controller_guard_terminal_latch')
    et=float(event['time']);ej=int(np.argmin(abs(tt-et)));bank=np.asarray(ticks[ej]['actual_balances_J'])
    # Read the actual rejected-candidate dispatch, independently of the E hit.
    fallback=float(next(x for x in events if x.get('kind')=='verified_suffix_dispatch'
                        and x.get('reason')=='qp_solved_rejected')['time'])
    if any(x.get('kind')=='human_guard_brake' for x in events):
        raise ValueError('this no-H-guard comparison label is inappropriate')
    fig,axes=plt.subplots(2,1,figsize=(12,8),constrained_layout=True)
    for ax,col,values,lo,hi in [(axes[0],0,ec-emin,et-.08,et+.16),(axes[1],1,bh,61.3,62.6)]:
        native=(t>=lo)&(t<=hi);control=(tt>=lo)&(tt<=hi)
        ax.plot(t[native],values[native]*1e3,label='Actual pre-step available bank',color='#286d9a')
        ax.step(tt[control],raw[control,col]*1e3,where='post',label='Actual raw switch R + eta',color='#d1822d')
        ax.step(tt[control],shaped[control,col]*1e3,where='post',label='Separate shaped QP threshold',color='#218c82',ls='--')
        ax.grid(alpha=.25);ax.legend(fontsize=9);ax.set(xlim=(lo,hi),xlabel='Actual recorded time [s]',ylabel='Available bank / threshold [mJ]')
    axes[0].axvline(et,color='#9b557d',ls=':')
    axes[0].scatter([et],[bank[0]*1e3],color='#286d9a',zorder=5)
    axes[0].set_title('Genuine E raw guard: Track -> Brake, then permanent same-policy TerminalYield')
    axes[0].text(.02,.06,f't={et:.3f}s: bank {bank[0]*1e3:.9f} <= raw {raw[ej,0]*1e3:.9f} mJ\n'
                 f'margin {(bank[0]-raw[ej,0])*1e6:+.6f} microJ; no QP on guard tick. Zero floor lies below this zoom.',
                 transform=axes[0].transAxes,fontsize=9,bbox=dict(facecolor='white',alpha=.85,edgecolor='none'))
    axes[1].axvline(fallback,color='#9b557d',ls=':',label='Actual verifier fallback')
    axes[1].axhline(0,color='#b45e5e',lw=.8)
    axes[1].set(ylim=(0,8.6),title='Third interaction: verifier fallback to stored Brake; H raw guard does not fire')
    axes[1].text(.02,.05,'H remains above its raw switch. Later H recharge comes from signed human input;\n'
                 'this third episode has zero E-to-H top-up. No artificial intersection is drawn.',
                 transform=axes[1].transAxes,fontsize=9,bbox=dict(facecolor='white',alpha=.85,edgecolor='none'))
    fig.suptitle('Actual gravity-settled guard vs distinct candidate rejection / physical floors stay zero')
    a.out.parent.mkdir(parents=True,exist_ok=True);fig.savefig(a.out,dpi=150);plt.close(fig)
    metadata=dict(path=str(a.out.resolve()),sha256=sha(a.out),bytes=a.out.stat().st_size,
        E_guard_time_s=et,E_guard_bank_J=float(bank[0]),E_guard_raw_J=float(raw[ej,0]),
        E_guard_margin_J=float(bank[0]-raw[ej,0]),third_fallback_time_s=fallback,
        no_H_guard=True,physical_floors_J=[0,0],reader=str(Path(__file__).resolve()),reader_sha256=sha(__file__),
        source_sha256={name:sha(r/name) for name in ('physical_log.npz','ticks.json','events.json')},
        scope='saved raw native/control samples only; no smoothing, trajectory change or fabricated guard')
    a.out.with_suffix('.json').write_text(json.dumps(metadata,indent=2)+'\n')
    print(json.dumps(metadata))


if __name__=='__main__':
    main()
