"""Read saved expanded-capacity Brake profiles; no simulation or filtering."""
import argparse,json
from pathlib import Path
import numpy as np

def plot(root,out):
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    root=Path(root);summary=json.loads((root/'summary.json').read_text())
    fig,axes=plt.subplots(2,2,figsize=(12,8));colors={80:'#bf3535',60:'#176ca3',40:'#39833e',20:'#94529f'}
    handoff=[]
    for row in summary['captured_trial_results']:
        T=round(row['duration_s']*1000)
        if T not in colors:continue
        prefix=f"trial_{row['index']:02d}_T{T:03d}"
        with np.load(root/(prefix+'_trace.npz')) as z:tr={k:z[k] for k in z.files}
        with np.load(root/(prefix+'_commands.npz')) as z:cmd=z['commands'];req=z['requested']
        t=tr['t_end']-tr['t'][0];label=f'{T} ms (rejected)';color=colors[T]
        axes[0,0].plot(t*1000,np.linalg.norm(tr['tool_v'],axis=1),label=label,color=color)
        axes[0,1].plot(t*1000,tr['Fn'],label=label,color=color)
        axes[1,1].step(np.arange(len(cmd)),np.max(abs(req-cmd),axis=1),where='post',label=label,color=color)
        if row['metadata'].get('handoff_joint_speed_max_rad_s') is not None:
            handoff.append((T,row['metadata']['handoff_joint_speed_max_rad_s'],color))
    axes[0,0].axhline(.2,color='k',ls=':',label='Unchanged 0.2 m/s cap')
    axes[0,0].set(ylabel='Actual tool speed [m/s]',xlabel='Time from candidate successor [ms]',title='Longer family hits the physical speed bound')
    axes[0,1].axhline(15,color='k',ls=':',label='Unchanged 15 N cap')
    axes[0,1].set(ylabel='Native contact force [N]',xlabel='Time from candidate successor [ms]',title='Unilateral contact opens during Brake')
    for T,v,color in handoff:
        axes[1,0].bar(T,v,width=8,color=color);axes[1,0].text(T,v+.018,f'{v:.3f}',ha='center',fontsize=9)
    axes[1,0].axhline(.03,color='k',ls=':',label='Stopped-entry test 0.03 rad/s')
    axes[1,0].set(xlabel='Brake duration [ms]',ylabel='End largest joint speed [rad/s]',title='Shorter profiles miss stopped-entry membership')
    axes[1,0].text(.5,.84,'80 ms: no handoff reached before speed rejection',transform=axes[1,0].transAxes,ha='center',fontsize=8)
    axes[1,1].set(xlabel='Time from candidate successor [ms]',ylabel='max |requested − realized torque| [Nm]',title='Original slew remains effective')
    for ax in axes.flat:ax.grid(alpha=.25);ax.legend(loc='best',fontsize=8)
    fig.suptitle('C8, 200 mm circle: exact 61.320 s unissued successor; every shown profile is rejected',fontsize=12)
    fig.text(.5,.01,'Raw native samples; no smoothing. Physical floor/force/slew/stop gates unchanged. Actual source and previously valid fallback remain untouched.',ha='center',fontsize=9)
    fig.tight_layout(rect=(0,.035,1,.96));fig.savefig(out,dpi=160);plt.close(fig);return str(out)
if __name__=='__main__':
    p=argparse.ArgumentParser(description=__doc__);p.add_argument('--results',required=True);p.add_argument('--out',required=True);a=p.parse_args();print(plot(a.results,a.out))
