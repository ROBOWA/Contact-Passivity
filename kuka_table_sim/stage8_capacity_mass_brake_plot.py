"""Raw saved-data comparison of rejected quintic and verified mass-damping Brake."""
import argparse,json
from pathlib import Path
import numpy as np

def plot(rejected,accepted,out):
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    rejected,accepted=Path(rejected),Path(accepted)
    summary=json.loads((accepted/'summary.json').read_text());entry=summary['strict_Yield_entry_s'];start=61.32000000020178
    with np.load(rejected/'tail_00_native_trace.npz') as z:old={k:z[k] for k in z.files}
    with np.load(accepted/'selected_full_certificate_trace.npz') as z:new={k:z[k] for k in z.files}
    fig,axes=plt.subplots(4,1,figsize=(11,9),sharex=True)
    old_t=old['t_end']-start;t=new['t_end']-start
    axes[0].plot(old_t,np.linalg.norm(old['tool_v'],axis=1),color='#bf3535',label='Rejected 80 ms quintic')
    axes[0].plot(t,np.linalg.norm(new['tool_v'],axis=1),color='#176ca3',label='Verified fixed mass damping, 320 ms Brake')
    axes[0].axhline(.2,color='k',ls=':',label='Original 0.2 m/s cap');axes[0].set_ylabel('Tool speed [m/s]')
    axes[0].set_title('Exact C8 unissued successor: new finite policy passes original gates')
    axes[1].plot(old_t,old['Fn'],color='#bf3535',label='Rejected quintic native force')
    axes[1].plot(t,new['Fn'],color='#176ca3',label='Mass-damping native force')
    axes[1].axhline(15,color='k',ls=':',label='Original 15 N cap');axes[1].set_ylabel('Contact force [N]')
    axes[2].plot(t,1000*new['balances'][:,1],color='#247846',label='B_H, actual signed-work settlement')
    axes[2].axhline(0,color='k',ls=':',label='Physical zero floor');axes[2].set_ylabel('Human bank [mJ]')
    axes[3].plot(t,new['pH'],color='#93559b',label='p_H outgoing positive')
    axes[3].axhline(0,color='k',lw=.8);axes[3].set_ylabel('Human power [W]');axes[3].set_xlabel('Time from actual candidate successor 61.320 s [s]')
    for ax in axes:
        ax.axvspan(.001,entry-start,color='#e4ba64',alpha=.2,label='Verified Brake')
        ax.axvline(entry-start,color='#596f38',ls='--',lw=1,label='Strict fixed-Yield entry')
        ax.grid(alpha=.25);ax.legend(loc='best',fontsize=8,ncol=2)
    fig.text(.5,.01,'Same original actuator/power/native/force/geometry/bank checks. No smoothing. Component certificate, not an uninterrupted replacement run.',ha='center',fontsize=9)
    fig.tight_layout(rect=(0,.03,1,1));fig.savefig(out,dpi=160);plt.close(fig);return str(out)
if __name__=='__main__':
    p=argparse.ArgumentParser(description=__doc__);p.add_argument('--rejected',required=True);p.add_argument('--accepted',required=True);p.add_argument('--out',required=True);a=p.parse_args();print(plot(a.rejected,a.accepted,a.out))
