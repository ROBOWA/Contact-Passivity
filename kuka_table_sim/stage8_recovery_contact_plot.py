"""Plot saved raw contact-reacquisition evidence; no dynamics or filtering."""
import argparse,json
from pathlib import Path
import numpy as np

def plot(results,out):
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    root=Path(results);fig,axes=plt.subplots(4,1,figsize=(10,9),sharex=True)
    colors={'legacy':'#c43b33','capture':'#196aa0'}
    for name in ('legacy','capture'):
        summary=json.loads((root/name/'summary.json').read_text())
        rows=json.loads((root/name/'fast_history.json').read_text())
        rows=[r for r in rows if r['status']!='RefillWait']
        time=np.array([r['t_s'] for r in rows])-summary['creation_s']
        color=colors[name];label='Archived approach (rejected)' if name=='legacy' else 'C2 capture + slow approach'
        axes[0].plot(time,1e3*np.array([r['clearance_m'] for r in rows]),color=color,label=label)
        axes[1].plot(time,1e3*np.array([r['actual_v'][2] for r in rows]),color=color,label=name+' measured')
        axes[1].plot(time,1e3*np.array([r['normal_reference'][1] for r in rows]),'--',color=color,label=name+' reference')
        with np.load(root/name/'native_trace.npz') as z:
            mask=z['t']>=summary['creation_s']-1e-9
            axes[2].plot(z['t'][mask]-summary['creation_s'],z['Fn'][mask],color=color,label=label)
        axes[3].plot(time,[max(abs(np.array(r['processing_gap_Nm']))) for r in rows],color=color,label=label)
    axes[0].axhline(0,color='k',lw=.8);axes[0].set_ylabel('Signed clearance [mm]')
    axes[0].set_title('Exact Stage-7 Yield endpoint: raw isolated proposal histories')
    axes[1].axhline(0,color='k',lw=.6);axes[1].set_ylabel('Normal velocity [mm/s]')
    axes[2].axhline(15,color='k',ls=':',label='Unchanged 15 N cap');axes[2].set_ylabel('Contact force [N]')
    axes[3].set_ylabel('max |requested − realized| [Nm]');axes[3].set_xlabel('Time since recovery reference creation [s]')
    for ax in axes:ax.grid(alpha=.25);ax.legend(loc='best',fontsize=8)
    fig.text(.5,.01,'No smoothing. Legacy failed native step is replayed proposal evidence, never an executed command. New full paid recovery is verified separately.',ha='center',fontsize=8)
    fig.tight_layout(rect=(0,.025,1,1));out=Path(out);fig.savefig(out,dpi=170);plt.close(fig)
    return str(out)
if __name__=='__main__':
    p=argparse.ArgumentParser(description=__doc__);p.add_argument('--results',required=True);p.add_argument('--out',required=True);a=p.parse_args();print(plot(a.results,a.out))
