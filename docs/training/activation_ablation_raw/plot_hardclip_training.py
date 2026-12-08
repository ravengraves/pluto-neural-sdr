"""Paper figure: measured fixed-probe training and validation trajectories.

No interpolation or smoothing beyond connecting measured checkpoints.
Dashed traces are the independent repeat (same split and probe).
Gray dotted curve is the primary fixed-LR affine-only validation control.
"""
import csv
import json
from pathlib import Path
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from matplotlib.lines import Line2D

HERE=Path(__file__).resolve().parent
def main():
    rows=list(csv.DictReader((HERE/'hardclip_curves.csv').open()))
    selected=json.loads((HERE/'hardclip_summary.json').read_text())['mods']
    fig,axes=plt.subplots(2,3,figsize=(7.16,3.8),sharex=True)
    colors={'train':'#235e87','validation':'#b56125'}
    for col,(label,x) in enumerate(zip(('QPSK','16-QAM','64-QAM'),selected)):
        branch=x['selected_branch'];name=x['schedule']['name'];seed=x['seed'];repeat=x['repeat_seed']
        def fetch(branch,trial,seed,split):
            return sorted([r for r in rows if r['mod']==str(col) and r['branch']==branch and r['trial']==trial
                    and r['seed']==str(seed) and r['split']==split and r['plane']==r['neural']=='1'],key=lambda r:int(r['step']))
        for axis,metric,factor in [(axes[0,col],'mean_loss',1),(axes[1,col],'bler',100)]:
            for split,color in colors.items():
                for s,linestyle,marker in [(seed,'-','o'),(repeat,'--','s')]:
                    data=fetch(branch,name,s,split)
                    assert len(data)==8
                    steps=[int(r['step']) for r in data];values=[factor*float(r[metric]) for r in data]
                    axis.plot(steps,values,color=color,linestyle=linestyle,marker=marker,ms=2.4,lw=1.03,alpha=0.94)
                    if split=='validation':
                        sel=x['selected_step'] if s==seed else x['repeat_step']
                        axis.plot(sel,values[steps.index(sel)],marker=marker,ms=6.2,mew=1,
                                  mec=color,mfc='none',linestyle='none',clip_on=False)
            baseline=fetch('affine','fixed005_b64_T4',seed,'validation')
            if (branch,name)!=('affine','fixed005_b64_T4'):
                axis.plot([int(r['step']) for r in baseline],[factor*float(r[metric]) for r in baseline],
                          color='#777777',linestyle=':',lw=.95)
            axis.set_xticks([0,32,64,96,128])
            axis.grid(axis='y',color='.88',lw=.55)
            axis.spines[['top','right']].set_visible(False)
            axis.tick_params(labelsize=7)
        axes[0,col].set_title(label,fontsize=9)
        axes[1,col].set_xlabel('Optimizer step',fontsize=8)
    axes[0,0].set_ylabel('Smooth block loss ($T=4$)',fontsize=8)
    axes[1,0].set_ylabel('Exact BLER (%)',fontsize=8)
    handles=[Line2D([],[],color=colors['train'],label='Train',lw=1.1),
             Line2D([],[],color=colors['validation'],label='Validation',lw=1.1),
             Line2D([],[],color='black',marker='o',ms=3,label='Primary seed',lw=1.1),
             Line2D([],[],color='black',marker='s',ms=3,ls='--',label='Repeat seed',lw=1.1),
             Line2D([],[],color='#777777',ls=':',label='Fixed LR val.',lw=1.1),
             Line2D([],[],color='black',ls='none',marker='o',mfc='none',ms=5,label='Kept')]
    fig.legend(handles=handles,loc='upper center',ncol=6,frameon=False,fontsize=7,
               handlelength=1.4,columnspacing=1.05)
    fig.subplots_adjust(left=.095,right=.99,bottom=.115,top=.86,wspace=.36,hspace=.24)
    fig.savefig(HERE/'hardclip_training.pdf')
    plt.close(fig)

if __name__=='__main__':
    main()
