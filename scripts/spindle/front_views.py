# SPDX-License-Identifier: MIT OR Apache-2.0
"""Plot the actual OCCT diametral sections, wires with holes and two local enlargements."""
from front_step import dest
from front_check import states
from front_cad import *
import numpy as np
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from matplotlib.path import Path
from matplotlib.patches import PathPatch, Rectangle
from matplotlib.ticker import MultipleLocator

cut=Axes(Pnt(0,0,0),n=Vec(0,1,0),h=Vec(1,0,0))
ink='#162B40'
pale='#F2F6FA'
def loop(w):
    spans=[]
    for e in w.edges:
        a,b=e.parameter_interval
        pts=np.array([tuple(e.Value(float(t))) for t in np.linspace(a,b,41)])[:,[1,0]]
        if np.ptp(pts,axis=0).max()>1e-7: spans.append(pts)
    chain=spans.pop(0)
    while spans:
        dist,i,sgn=min((np.linalg.norm(chain[-1]-pts[k]),i,sgn)
                        for i,pts in enumerate(spans) for k,sgn in [(0,1),(-1,-1)])
        assert dist<1e-3,dist
        chain=np.vstack([chain,spans.pop(i)[::sgn][1:]])
    assert np.linalg.norm(chain[-1]-chain[0])<1e-3
    return chain

def paths(s):
    out=[]
    if s.bounding_box[0][1]>0 or s.bounding_box[1][1]<0:return out
    for f in s.CrossSection(cut).faces:
        loops=[loop(w) for w in f.wires]
        def area(q):return np.sum(q[:-1,0]*q[1:,1]-q[:-1,1]*q[1:,0])
        contours=[]
        for i,q in enumerate(sorted(loops,key=lambda a:-abs(area(a)))):
            if (area(q)>0)!=(i==0):q=q[::-1]
            contours.append(Path(q,closed=True))
        out.append(Path.make_compound_path(*contours))
    return out

def render():
    dest.mkdir(parents=True,exist_ok=True)
    memo={}
    data=[
        ('Milling','Clamped tool   /   Teeth clear','0.00','1.80','0.25'),
        ('Turning lock','Clamped tool   /   Opposed faces seated','0.00','0.00','0.00'),
        ('Tool released','Jaws in   /   Gauge plug ejected 0.65 mm','−5.50','1.80','0.25'),
        ('No tool','Spring retained   /   Drawbar on empty stop','+0.80','1.80','0.25')]
    for state,(title,subtitle,travel,gap,shoe_gap) in zip(states,data):
        fig=plt.figure(figsize=(14.8,9),facecolor='white')
        fig.text(.037,.94,'SPINDLE     /     03 A      •      FRONT MODULE',color='#167673',size=11,weight='bold')
        fig.text(.036,.885,title,color=ink,size=25,weight='bold')
        fig.text(.037,.851,subtitle,color='#495E6D',size=12)
        for x,(name,n) in zip([.537,.694,.854],[('DRAWBAR  Δz',travel),('PISTON LIFT',gap),('SHOE GAP',shoe_gap)]):
            fig.text(x,.927,name,size=9,weight='bold',color='#465F71')
            fig.text(x,.88,n+' mm',size=16,color=ink,weight='bold')
        axes=[]
        for pos,xlim,ylim in [([.036,.113,.526,.687],(-18,119),(-77,77)),
                ([.585,.49,.385,.29],(3,35),(-2,16)),([.585,.112,.385,.30],(15,49),(22,58))]:
            ax=fig.add_axes(pos)
            axes.append(ax)
            ax.set_facecolor(pale)
            ax.set_aspect('equal')
            ax.set_xlim(*xlim)
            ax.set_ylim(*ylim)
            ax.axhline(0,color='#6D8399',ls='-.',lw=.8,zorder=5)
            ax.set_axisbelow(True)
            ax.grid(c='#DBE4EB',lw=.5)
            ax.tick_params(length=0,labelsize=8,colors='#506578')
            for edge in ax.spines.values():edge.set_visible(False)
        for name,label,c,k,s in assembly(state):
            key=(label,tuple(round(x,5) for x in s.center),round(s.mass,6))
            if key not in memo:memo[key]=paths(s)
            for path in memo[key]:
                for i,ax in enumerate(axes):
                    ax.add_patch(PathPatch(path,facecolor='#'+palette[c],edgecolor=ink,lw=.6 if i else .42))
        for i,t in enumerate(['A    Axial section     /     z from spindle face, mm','B    Cam, jaw and retained pivot','C    Opposed shoe and hydraulic piston']):
            axes[i].set_title(t,loc='left',color=ink,fontsize=11,weight='bold',pad=10)
        for x,y,w,h,label in [(3,-2,32,18,'B'),(15,22,34,35,'C')]:
            axes[0].add_patch(Rectangle((x,y),w,h,fill=False,edgecolor='#B64B20',lw=1,ls='--'))
            axes[0].text(x-.8,y+h,label,ha='right',va='top',color='#AE401B',weight='bold')
        for x,key,title2 in [(.04,'shaft','Shaft'),(.136,'jaw','Jaw'),(.222,'draw','Cam'),(.308,'lock','Yoke'),(.398,'piston','Piston'),(.493,'tool','Gauge plug')]:
            fig.patches.append(Rectangle((x,.055),.012,.015,facecolor='#'+palette[key],transform=fig.transFigure))
            fig.text(x+.016,.055,title2,color=ink,fontsize=9)
        fig.text(.97,.056,'PSC receiver fit OPEN    •    Bearing and seal envelopes',ha='right',color='#A14624',size=10,weight='bold')
        fig.text(.97,.023,'Design study. Not released for manufacture.',ha='right',color=ink,fontsize=10)
        fig.savefig(dest/(state+'.png'),dpi=145)
        plt.close(fig)
        print(state,len(memo),flush=True)
if __name__=='__main__':render()
