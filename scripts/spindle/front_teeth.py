# SPDX-License-Identifier: MIT OR Apache-2.0
"""Tangent OCCT sections through the actual tooth pair on the positive x side."""
from front_views import plt, Path,PathPatch, ink,pale
from front_cad import *
from front_step import dest
import numpy as np
def draw():
    fig,axes=plt.subplots(2,1,figsize=(11,5.8))
    cut=Axes(Pnt(p.rt,0,0),n=Vec(1,0,0),h=Vec(0,1,0))
    for ax,dz,label in zip(axes,[p.lift,0],['Released    /    1.80 mm lift','Engaged    /    opposed shoe seated']):
        for q,col in [(shaft(),'#879CB4'),(shift(piston(),dz),'#C5A357')]:
            for f in q.CrossSection(cut).faces:
                for w in f.wires:
                    lines=[]
                    for e in w.edges:
                        # For Axes(n=X,h=Y) the binding returns (R+z,R,y).
                        pts=np.array([list(e.Value(float(v))) for v in np.linspace(*e.parameter_interval,15)])
                        lines.append(np.column_stack([pts[:,2],pts[:,0]-p.rt]))
                    chain=lines.pop()
                    while lines:
                        dist,i,sgn=min((np.linalg.norm(chain[-1]-pts[k]),i,sgn)
                              for i,pts in enumerate(lines) for k,sgn in [(0,1),(-1,-1)])
                        assert dist<1e-3
                        chain=np.vstack((chain,lines.pop(i)[::sgn][1:]))
                    ax.add_patch(PathPatch(Path(chain,closed=True),facecolor=col,edgecolor=ink,lw=1))
        ax.set_facecolor(pale)
        ax.set_xlim(-11,11)
        ax.set_ylim(27.6,32.8)
        ax.set_aspect('equal')
        ax.set_title(label,loc='left',fontsize=11,color=ink,weight='bold')
        ax.set_ylabel('Axial z (mm)',color=ink)
        ax.tick_params(colors=ink,labelsize=8)
    axes[1].set_xlabel('Tangential section at x = 35.75 mm')
    fig.suptitle('48-tooth lock    /    Piston above, shaft collar below',color=ink,weight='bold')
    fig.text(.5,.016,'Design study. Not released for manufacture.',ha='center',color=ink,fontsize=9)
    fig.tight_layout(rect=(0,.035,1,1))
    fig.savefig(dest/'teeth.png',dpi=144)
    plt.close(fig)
if __name__=='__main__':draw()
