# SPDX-License-Identifier: MIT OR Apache-2.0
"""Compare the Y nut housing stress fields on the same spatial and colour scales."""
from pathlib import Path
import json
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.colors import LinearSegmentedColormap, Normalize
from matplotlib.patches import Circle
import numpy as np

root=Path("build")
results=json.loads((root/"carrier_results.json").read_text())
cmap=LinearSegmentedColormap.from_list("steel",[(0,"#303943"),(.26,"#e47627"),(.55,"#ffe04b"),(1,"#db2824")])
norm=Normalize(0,28)
ink="#1b2c40"
fig,axes=plt.subplots(1,2,figsize=(12,7.65))
fig.subplots_adjust(left=.065,right=.98,bottom=.255,top=.76,wspace=.17)
fig.text(.055,.921,"Y ballscrew carrier   /   axial thrust of 1 kN",fontsize=22,weight="bold",color=ink)
fig.text(.055,.87,"Right side viewed along X. Each square shows the highest cell-centre von Mises stress through the depth.",fontsize=11,color=ink)
for ax,name,title in zip(axes,["deep","spread36"],["Earlier   /   26 mm face","Current   /   36 mm face"]):
    data=json.loads((root/f"carrier_{name}.json").read_text())
    r=next(v for v in results if v["variant"]==name and v["h"]==2)
    a=np.array(data["map"])
    np.testing.assert_allclose(a.max(),r["peak"])
    _,y,z=data["origin"]
    ax.imshow(np.ma.masked_equal(a,0),extent=[y,y+2*a.shape[1],z,z+2*a.shape[0]],
              origin="lower",interpolation="nearest",cmap=cmap,norm=norm)
    ax.set_title(title,loc="left",color=ink,fontsize=15,pad=12,weight="bold")
    ax.text(.01,-.21,f'{r["um"]:.2f} µm movement    /    {r["peak"]:.1f} MPa peak    /    {r["kg"]:.2f} kg',transform=ax.transAxes,fontsize=11,color=ink)
    for i,(by,bz) in enumerate(data["bolts"]):
        ax.add_patch(Circle((by,bz),5.5,ec="white",lw=1.2,fc="#152236"))
        ax.text(by,bz,str(i+1),ha="center",va="center",color="white",weight="bold",fontsize=10)
    ax.set(ylim=(332,440),xlim=(166,276),xticks=[182,202,222,242,262],xlabel="Y position (mm)")
    ax.tick_params(colors=ink)
    ax.set_facecolor("#eef2f6")
    for edge in ax.spines.values():
        edge.set_visible(False)
axes[0].set_ylabel("Z position (mm)")
fig.colorbar(matplotlib.cm.ScalarMappable(norm=norm,cmap=cmap),cax=fig.add_axes([.60,.085,.35,.02]),
             orientation="horizontal",ticks=[0,7,14,21,28],label="Stress (MPa)")
fig.text(.055,.047,"Bolt 1 moves 60 mm forward. Circles mark the M10 axes.\n2 mm steel voxels with four fixed support patches.",fontsize=10.5,color=ink,linespacing=1.55)
fig.savefig(root/"carrier_stress.png",dpi=145)
