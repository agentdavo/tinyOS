# SPDX-License-Identifier: MIT OR Apache-2.0
"""Transverse section through both M8 axes at the fixed-bearing end of Y."""
from pathlib import Path
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.patches import Circle, Rectangle
from mill_structure import DESIGN
import mill_plates as p

ink="#142b40"
fig,axes=plt.subplots(1,2,figsize=(12,6.55))
fig.subplots_adjust(left=.045,right=.955,top=.79,bottom=.17,wspace=.09)
seat=p.y_thread(DESIGN)[1]+p.SEAT["y"]
z=p.Y_HIGH-p.TOP
fig.text(.055,.915,"Y fixed bearing   /   section through the mounting holes",fontsize=20,weight="bold",color=ink)
fig.text(.055,.858,f"Right-hand housing at Y{seat+14:g} mm. Looking along the ballscrew. Bearing, shaft and cover omitted.",fontsize=11,color=ink)
for ax,trial in zip(axes,[False,True]):
    def rect(x,y,w,h,c):
        ax.add_patch(Rectangle((x,y),w,h,fc=c,ec="none"))
    ax.set(xlim=(-55,55),ylim=(-27,82),aspect="equal")
    ax.axis("off")
    ax.set_title("Current   /   side lugs" if trial else "Earlier   /   through the seat",loc="center",fontsize=15,color=ink,weight="bold")
    rect(-55,-25,103 if trial else 88,25,"#ced9e1")
    rect(-30,0,62,z+32,"#486880")
    if trial:
        rect(-48,0,96,44,"#486880")
    ax.add_patch(Circle((0,z),p.FIXED["y"][0],fc="white",ec="none"))
    anchors=[a-p.Y_SCREW for a,b in p.y_anchors(dict(DESIGN,y_outboard=trial)) if b==seat+14]
    for x in anchors:
        shoulder=10 if trial else 9
        rect(x-7.5,shoulder,15,81-shoulder,"white")
        rect(x-4.5,0,9,shoulder,"white")
        if trial:
            rect(x-3.4,-20,6.8,20,"white")
            rect(x-3.4,-15,6.8,15,"#138478")
            rect(x-4,0,8,10,"#138478")
            rect(x-6.5,10,13,8,"#138478")
        ax.plot([x,x],[-22,78],ls=(0,(4,3)),lw=.8,c=ink,alpha=.6)
    color="#167365" if trial else "#cf4121"
    ax.add_patch(Circle((0,z),26,fc="none",ec=color,lw=2))
    ax.plot([-52,52],[z,z],ls=":",lw=.8,color=ink,alpha=.5)
    ax.text(0,z+3,"Ø52",fontsize=13,weight="bold",ha="center",color=ink,bbox=dict(fc="white",ec="none",pad=1))
    ax.annotate("",xy=(anchors[0],-10),xytext=(anchors[1],-10),
                arrowprops=dict(arrowstyle="<->",color=ink,lw=1.4))
    ax.text(sum(anchors)/2,-10,f"{anchors[1]-anchors[0]:g} mm",color=ink,fontsize=11,weight="bold",ha="center",va="center",
            bbox=dict(fc="#ced9e1",ec="none",pad=2))
    ax.text(0,-33,"Continuous seat with M8 screws outside the bore" if trial else "Access bores interrupt the bearing seat",
            color=color,fontsize=11,weight="bold",ha="center")
fig.text(.055,.043,"Dark blue shows the mount. Light grey shows the rail pad. The rear pair of M8 screws sits 48 mm behind this plane on the right.",fontsize=10.5,color=ink)
Path("build").mkdir(exist_ok=True)
fig.savefig("build/y_end_section.png",dpi=140)
