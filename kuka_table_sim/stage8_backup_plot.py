"""Read saved rejected Brake replay; no simulation or controller changes."""
import argparse,json
from pathlib import Path
import numpy as np

def plot(root,out):
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    from .common_brake import quintic_coefficients,evaluate_quintic
    root=Path(root);s=json.loads((root/'tail_summaries.json').read_text())[0];m=s['metadata']
    with np.load(root/'tail_00_native_trace.npz') as z:trace={k:z[k] for k in z.files}
    with np.load(root/'tail_00_commands.npz') as z:commands=z['commands'];requested=z['requested']
    start=m['captured_time_s'];brake_start=start+.001
    # First four native samples are the independently replayed held command.
    coef=quintic_coefficients(trace['q'][3],trace['v'][3],np.asarray(m['brake_initial_qdd_rad_s2']),
        np.asarray(m['brake_final_reference_q']),np.asarray(m['brake_final_reference_velocity']),.08)
    native_t=trace['t_end']-start
    reference=np.array([evaluate_quintic(coef,np.clip(t-.001,0,.08))[1] for t in native_t])
    fig,axes=plt.subplots(3,1,figsize=(10,7.5),sharex=True)
    axes[0].plot(native_t*1e3,trace['v'][:,4],label='Actual joint 5 velocity',color='#17669a')
    axes[0].plot(native_t*1e3,reference[:,4],'--',label='Prescribed quintic reference',color='#c83b36')
    axes[0].axhline(.03,color='k',ls=':',label='Stopped-entry |qdot| <= 0.03 rad/s')
    axes[0].axhline(-.03,color='k',ls=':')
    axes[0].set_ylabel('Joint velocity [rad/s]')
    axes[0].set_title('25 mm radius: unissued successor Brake misses its stopped-entry test')
    tfast=np.arange(len(commands))*.001
    axes[1].step(tfast*1e3,np.max(abs(commands-requested),axis=1),where='post',color='#a05c1c',label='max |requested − realized torque|')
    axes[1].set_ylabel('Processing gap [Nm]')
    axes[2].plot(native_t*1e3,1e3*trace['balances'][:,1],label='Human balance B_H',color='#207849')
    axes[2].axhline(0,color='k',ls=':',label='Physical zero floor')
    ax2=axes[2].twinx();ax2.plot(native_t*1e3,trace['Fn'],label='Actual native force',color='#76509c',alpha=.8)
    ax2.axhline(15,color='#76509c',ls=':',label='15 N cap');ax2.set_ylabel('Contact force [N]')
    axes[2].set_ylabel('B_H [mJ]');axes[2].set_xlabel('Time since rejected candidate successor 29.848 s [ms]')
    for ax in axes:
        ax.axvline(1,color='gray',ls='--',lw=.8);ax.grid(alpha=.25);ax.legend(loc='best',fontsize=8)
    ax2.legend(loc='upper right',fontsize=8)
    fig.text(.5,.01,'Raw original-model replay; first 1 ms is held torque, followed by the unchanged 80 ms Brake. No failed command was dispatched.',ha='center',fontsize=8)
    fig.tight_layout(rect=(0,.025,1,1));fig.savefig(out,dpi=160);plt.close(fig);return str(out)
if __name__=='__main__':
    p=argparse.ArgumentParser(description=__doc__);p.add_argument('--results',required=True);p.add_argument('--out',required=True);a=p.parse_args();print(plot(a.results,a.out))
