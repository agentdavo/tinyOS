#!/usr/bin/env python3
# SPDX-License-Identifier: MIT OR Apache-2.0
"""Dimensioned review views of the moving head and Y saddle."""
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.patches import Rectangle, Polygon, Circle
import sys
from mill_head_study import TRIAL, CLEAR, ROOT, p
revision = '--clear5' in sys.argv
d = CLEAR if revision else TRIAL

ink, blue, orange, light, faint = '#142d41','#15787d','#bd511e','#d1e8e7','#e7edf2'
fig = plt.figure(figsize=(15,9), facecolor='#fbfcfd')
def label(x,y,s,size=12,color=ink,bold=False):
    fig.text(x,y,s,fontsize=size,color=color,weight='bold' if bold else 'normal')

def view(pos,x,y):
    ax=fig.add_axes(pos)
    ax.set(xlim=x,ylim=y,aspect='equal')
    ax.axis('off')
    return ax

def rect(a,x,y,w,h,colour):
    a.add_patch(Rectangle((x,y),w,h,fc=colour,ec=ink,lw=1.25))

def circle(a,x,y,r,colour):
    a.add_patch(Circle((x,y),r,fc=colour,ec=ink,lw=1.1))

def dim(a, start, end, text, offset=6):
    x,y = start
    u,v = end
    a.annotate('',xy=start,xytext=end,arrowprops=dict(arrowstyle='<->',color=ink,lw=.95,shrinkA=0,shrinkB=0))
    a.text((x+u)/2-(offset if x==u else 0),(y+v)/2+(offset if y==v else 0),text,
           ha='center',va='center',fontsize=11,rotation=90 if x==u else 0,color=ink)

label(.04,.943,'MILL   /   MECHANICAL STUDY                                       DIMENSIONS IN mm',11,blue,True)
label(.04,.883,'Ram section and bridge attachment',26,ink,True)
label(.776,.936,'CONCEPT   /   FOR REVIEW',11,orange,True)
label(.04,.80,'01    Ram and Z guides',17,ink,True)
label(.04,.756,'Plan at the guide blocks  ·  spindle bore projected',11)
b,x,centres,ends,top = p.z_layout(d)
w,t,back,f=d['ramw'],d['ram'],d['back'],d['front_extent']
a=view([.028,.20,.366,.525],(-135,135),(-137,150))
rect(a,-w,-f,2*w,t,blue)
rect(a,-w,62-back,2*w,back,blue)
for side in (-1,1):
    rect(a,-w if side<0 else w-t,-f+t,t,62+f-t-back,blue)
    left = side*x-b['W']/2
    rect(a,left,62+b['M'],b['W'],62-b['M'],faint)
    rect(a,left,62+b['H3'],b['W'],b['M']-b['H3'],light)
    rect(a,side*x-b['W1']/2,62,b['W1'],b['M1'],orange)
circle(a,0,101,27,'white')
circle(a,0,101,10,faint)
a.add_patch(Circle((0,0),53,fill=False,ec=ink,ls='--',lw=1.4))
a.text(0,0,'Ø106',ha='center',va='center',color=ink,fontsize=14,weight='bold')
dim(a,(-x,135),(x,135),'128 pitch',8)
dim(a,(-w,-f-6),(w,-f-6),'164',-8)
dim(a,(-100,-f),(-100,62),f'{62+f:g}',8)
label(.04,.161,f'{t:g} mm front and sides   /   {back:g} mm back',12,blue,True)
label(.04,.118,f"{d['guide']} on {ends[1]-ends[0]:g} mm rails. Block centres at",11)
label(.04,.086,f"Z {centres[0]:g} and {centres[1]:g}. Nut to block gap {x-b['W']/2-27:g} mm.",11)

label(.426,.80,'02    Bridge foot on each Y rail',17,ink,True)
label(.426,.756,'Right foot from above  ·  mirror about X = 0 for the left foot',11)
a=view([.415,.472,.548,.263],(15,466),(-61,127))
front, rear = p.Y_BLOCKS
lo,hi = front-p.LY['L1']/2-1, rear+p.LY['L1']/2+1
rect(a,lo,-36,hi-lo,72,faint)
rect(a,lo,-10,hi-lo,20,blue)
rect(a,211,10,20,105,orange)
for x0,y0 in p.Y_BOLTS:
    circle(a,y0,x0,7.5,'white')
    circle(a,y0,x0,4.5,ink)
dim(a,(lo,-48),(hi,-48),'362.1',-9)
dim(a,(441,-36),(441,36),'72',-10)
dim(a,(front,54),(rear,54),'',10)
a.text(285,67,'202 block pitch',ha='center',va='center',fontsize=11,color=ink)
a.text(240,95,'Nut plate on the outside',fontsize=11,color=orange,weight='bold')
a.text(64,90,'FRONT',color=ink,fontsize=10,weight='bold')
a.text(243,0,'Continuous web',ha='center',va='center',fontsize=10,color='white',weight='bold')
label(.426,.41,'Side view   /   nominal profiles before tabs',12,blue,True)
a=view([.415,.129,.548,.27],(15,466),(304,570))
rect(a,205,438,145,132,faint)
a.text(277,516,'X bridge',ha='center',color=ink,fontsize=12)
rect(a,lo,365,hi-lo,35,faint)
shelf=418 if d.get('stiff') else 430
a.add_patch(Polygon([(lo,400),(hi,400),(hi,425),(350,556),(350,438),(205,438),(205,shelf),(lo,shelf)],
                    fc=blue,ec=ink,lw=1.1))
rect(a,211,337,20,101,orange)
for y in p.Y_BLOCKS:
    rect(a,y-90.05,334,180.1,31,light)
rect(a,30,334,425,15,ink)
a.text(287,418,'38 gap',ha='center',va='center',fontsize=10,color='white')
dim(a,(lo,319),(hi,319),'Two SPS25LR blocks',-10)
label(.426,.086,'35 mm foot    /    20 mm web    /    20 mm nut plate    /    16 × M8 per side',11,ink,True)
label(.04,.023,'Reference views only. Welds, reliefs and machining allowances omitted. See STEP and DXF files for the trial geometry.',10,'#526675')
out=ROOT/'build'/('head_clearance' if revision else 'head_study')
out.mkdir(exist_ok=True,parents=True)
fig.savefig(out/'review.png',dpi=125)
