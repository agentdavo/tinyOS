# SPDX-License-Identifier: MIT OR Apache-2.0
from c42_cad import *
from front_views import paths,plt,PathPatch
def figure():
    fig,axes=plt.subplots(2,1,figsize=(11.6,9))
    fig.subplots_adjust(left=.09,right=.79,bottom=.094,top=.85,hspace=.32)
    ink='#183449'
    fig.text(.055,.94,'PSC 40     /     Forward cam and one-piece jaw',fontsize=21,color=ink,weight='bold')
    fig.text(.055,.902,'Calculated sections of estimated geometry     •     Tool to the left     •     Jaws shown before crown grinding',fontsize=11,color=ink)
    for ax,state in zip(axes,('clamped','released')):
        for key,label,c,k,q in assembly4(state):
            for path in paths(q):
                ax.add_patch(PathPatch(path,edgecolor=ink,facecolor='#'+palette[c],lw=.6))
        ax.set(xlim=(2,43),ylim=(-5.4,11.4),aspect='equal',ylabel='Radius (mm)')
        ax.set_xticks(np.arange(5,45,5))
        ax.axhline(0,color=ink,linestyle='-.',lw=.6)
        ax.set_axisbelow(True);ax.grid(color='#dfebed',linewidth=.55)
        ax.tick_params(colors='#365064',labelsize=9);ax.set_facecolor('#f8fbfc')
        ax.set_title('Clamped    /    7° working cone' if state=='clamped' else 'Released    /    4.35° inward swing',loc='left',fontsize=13,color=ink,weight='bold',pad=8)
        def arrow(x,y,u,v):
            ax.annotate('',(x,y),(u,v),arrowprops=dict(arrowstyle='->',color=ink,lw=1.1))
        if state=='clamped':
            ax.text(24,2.45,'Recess',fontsize=10,color=ink)
            arrow(18,2.75,23.7,2.7)
            ax.annotate('Reaction',xy=(14.5,4.1),xytext=(18,6.6),fontsize=10,color=ink,arrowprops=dict(arrowstyle='->',color=ink))
        else:
            ax.annotate('Fold stop',xy=(15.25,2.38),xytext=(18,5.1),fontsize=10,color=ink,arrowprops=dict(arrowstyle='->',color=ink))
            arrow(8.35,7.8,5.1,9.5)
        ax.text(1.03,.83,'Clamped seat' if state=='clamped' else 'Transfer clearance',fontsize=11,color=ink,weight='bold',transform=ax.transAxes)
        ax.text(1.03,.74,('Cam at z 14.50 mm\nLip R0.83 mm\nPivot at z 36.50 mm' if state=='clamped' else '0.208 mm radial\nMinimum bore screen\n0.50–0.80 mm push-off'),fontsize=10,linespacing=1.6,va='top',color=ink,transform=ax.transAxes)
        ax.text(1.03,.28,'Head face',fontsize=11,color=ink,weight='bold',transform=ax.transAxes)
        ax.text(1.03,.18,'z 12.12 mm' if state=='clamped' else 'z 8.35 mm',fontsize=10,color=ink,transform=ax.transAxes)
    axes[1].set_xlabel('Axial distance z from receiver face (mm)')
    fig.text(.055,.023,'Design study. Not released for manufacture.',fontsize=11,color='#9C432C',weight='bold')
    fig.text(.96,.023,'4a.2    /    Nominal holder shown',fontsize=10,color=ink,ha='right')
    fig.savefig(out/'sections.png',dpi=160)
if __name__=='__main__':figure()
