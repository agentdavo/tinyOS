# SPDX-License-Identifier: MIT OR Apache-2.0
"""Write new 4a assemblies and calculated instance manifests only."""
from c42_cad import *
import front_step as step
from front_views import paths,plt,PathPatch,MultipleLocator
import csv
def render(a,state):
    fig,(top,fine)=plt.subplots(2,figsize=(12,10),height_ratios=(1,1))
    fig.subplots_adjust(left=.065,right=.98,bottom=.115,top=.895,hspace=.31)
    for key,label,c,k,q in a:
        for path in paths(q):
            for ax in (top,fine):
                ax.add_patch(PathPatch(path,edgecolor='#22384b',facecolor='#'+palette[c],lw=.46))
    for ax,x,y in [(top,(-8,44),16),(fine,(7,26),10)]:
        ax.set(xlim=x,ylim=(-y,y),aspect='equal')
        ax.axhline(0,color='#284867',linestyle='-.',lw=.6)
        ax.axvline(0,color='#284867',linestyle=':',lw=.8)
        ax.set_axisbelow(True);ax.grid(color='#dfebed',linewidth=.55)
        ax.tick_params(colors='#365064',labelsize=8)
        ax.set_facecolor('#f8fbfc')
        ax.set_xlabel('Axial distance from spindle face (mm)',fontsize=8)
    for ax in (top,fine):ax.set_ylabel("Radius (mm)",fontsize=8)
    fig.text(.04,.942,'PSC 40    /    '+state.upper(),fontsize=16,color='#163851',weight='bold')
    fig.text(.96,.944,'Design study. Not released for manufacture.',ha='right',color='#9C432C',fontsize=11)
    fig.text(.04,.022,'Estimated geometry     •     Calculated section     •     Orange jaws before crown grinding     •     Purple yoke and tension ties     •     Teal test gauge',fontsize=9,color='#163851')
    fig.savefig(out/(state+'.png'),dpi=144);plt.close(fig)
def run():
    step.dest=out
    with (out/'instances.csv').open('w',newline='') as f,(out/'readback.csv').open('w',newline='') as g:
        w=csv.writer(f);v=csv.writer(g)
        w.writerow('state label status colour_hex calculated_cx_mm cy_mm cz_mm volume_mm3'.split())
        v.writerow('STEP solids calculated_volume_mm3 reread_mm3 relative_error sampled_box_max_mm edge_uses bad_uses passed'.split())
        for state in states:
            print('start',state,flush=True)
            a=assembly4(state)
            for key,label,c,k,q in a:
                q.name=label
                q.col=tuple(int(palette[c][j:j+2],16)/255 for j in (0,2,4))
                w.writerow([state,label,k,palette[c],*list(q.center),q.mass])
            result=step.exchange(Compound([u[-1] for u in a]),out/(state+'.step'),[u[1] for u in a])
            v.writerow(result);f.flush();g.flush()
            assert result[-1],result
            if state in ("clamped","released"):render(a,state)
if __name__=='__main__':run()




