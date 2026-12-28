# SPDX-License-Identifier: MIT OR Apache-2.0
"""A3 design-review sheets. OCCT geometry, model dimensions, no external artwork."""
from c31_rig import *
from front_views import paths
import matplotlib as mpl
mpl.use('Agg')
from matplotlib import pyplot as plt
from matplotlib.backends.backend_pdf import PdfPages
from matplotlib.patches import Rectangle,Circle,PathPatch,Polygon
import numpy as np
ink='#122e43';teal='#00736d';rust='#b33e14';gray='#dbe4eb'
def frame(i,heading,sub):
    f=plt.figure(figsize=(420/25.4,297/25.4))
    a=f.add_axes([0,0,1,1]);a.set_xlim(0,420);a.set_ylim(0,297);a.axis('off')
    def txt(x,y,s,n=10,c=ink,b=False,**kw):
        a.text(x,y,s,fontsize=n,color=c,fontweight='bold' if b else 'normal',va='center',**kw)
    a.add_patch(Rectangle((7,7),406,283,fill=False,color=ink,lw=1))
    txt(15,280,heading,19,ink,True);txt(15,270,sub,10,teal,True)
    txt(404,279,'C3    /    3a.1     •     0'+str(i),13,ink,True,ha='right')
    a.plot([7,413],[263,263],color=ink);a.plot([7,413],[20,20],color=ink)
    txt(15,13.5,'Design study. Not released for manufacture.',10,rust,True)
    txt(405,13.5,'STATIC FIXTURE    /    A3     •     mm     •     REV 01     •     DO NOT SCALE',9,ink,True,ha='right')
    return f,a,txt
def dim(a,x1,x2,y,lab):
    a.annotate('',xy=(x1,y),xytext=(x2,y),arrowprops=dict(arrowstyle='<->',lw=.8,color=ink,shrinkA=0,shrinkB=0))
    for x in (x1,x2):a.plot([x,x],[y-2,y+2],color=ink,lw=.6)
    a.text((x1+x2)/2,y+1.7,lab,ha='center',fontsize=8,color=ink)
def render():
    parts=setup()
    profile=[]
    for name,kind,s in parts:
        col={'01':'#648b9c','02':'#f0ad55','03':'#adc1cf','04':'#8cabb7','07':'#bf805a',
          '12':'#2c908e','13':'#df9e63','14':'#df9e63','15':'#cc542b','16':'#97709e','17':'#539c96'}.get(name[:2],gray)
        for path in paths(s):profile.append((name,path,col))
    def view(f,rect,x0,y0,scale,include=None):
        ax=f.add_axes([rect[0]/420,rect[1]/297,rect[2]/420,rect[3]/297])
        ax.set(xlim=(x0,x0+rect[2]/scale),ylim=(y0,y0+rect[3]/scale))
        ax.axis('off')
        for name,path,col in profile:
            if include and name[:2] not in include:continue
            ax.add_patch(PathPatch(path,facecolor=col,edgecolor=ink,lw=.5))
        ax.axhline(0,color=ink,ls='-.',lw=.6)
        return ax
    with PdfPages(out/'C3_bench.pdf',metadata={'CreationDate':None}) as pdf:
        f,a,t=frame(1,'Static pull bench    /    Longitudinal section','01    CLAMPED     •     4.00 kN main spring at reference     •     Vertical bench, tool uppermost     •     View 0.90 : 1')
        X=lambda z:31+.90*z
        view(f,[13,134,392,110],-20,-61.1111,.9)
        dim(a,X(0),X(ram+65),252,f'{ram+65:g}   face to actuator end')
        for z,label in [(0,'0'),(base,f'{base:g}'),(rearz,f'{rearz:g}'),(springend,f'{springend:.2f}'),(stand,f'{stand:g}'),(ram,f'{ram:g}')]:
            a.plot([X(z)]*2,[130,143],color=ink,lw=.6);t(X(z),127,label,8,ha='center')
        for j,z,y,h in [('17',-9,12,15),('01',8,24,33),('02',28,21,56),('03',68,36,91),('10',161,46,170),('06',220,17,222),
                        ('07',245,10,249),('08',302,10,285),('09',329,36,321),('12',376,21,382)]:
            a.plot([X(z),h],[189+.9*y,238],color=ink,lw=.6)
            t(h,240,j,9,teal,True,ha='center')
        t(16,113,'A    /    Instrumented face    •    2 : 1',12,ink,True)
        view(f,[15,26,190,80],-16,-16,2)
        t(219,113,'B    /    Load path and capture',12,ink,True)
        for y,t1,t2 in [(100,'17 → 01 → 02 → 03','The real C3 seats on the floating head. Only the cell reacts axial pull.'),
              (82,'15 → 16 → 03','Six jaws and pivots return through the carrier and reaction pack.'),
              (64,'07 → 08 → 14','Set the 35 × 3 pack by measured load. The collar receives the push rod.'),
              (46,'12 → 13 → 14','Take up 1.0 gap, then move 5.5 to release. Limit travel independently.')]:
            t(219,y,t1,10,teal,True);t(219,y-7,t2,9.3)
        t(219,29,'External captive cradle, guard and mounts required. No rotation.',9,rust,True)
        pdf.savefig(f);plt.close(f)
        f,a,t=frame(2,'Fixture interfaces    /    Machine from a common axis','02    FRONT MODULE     •     Datum at holder face     •     Section 1.5 : 1     •     End view 1 : 1')
        view(f,[16,79,218,168],-12,-56,1.5,{'01','02','03','04','05','10','11'})
        X=lambda z:34+1.5*z
        for u,v,y,lab in [(0,face,250,f'{face:g}'),(face,base,250,f'{cell:g}'),(base,rearz,250,f'{rearz-base:g}'),(0,base,73,f'{base:g}'),(base,seat,73,f'{seat-base:g}')]:
            dim(a,X(u),X(v),y,lab)
        cx,cy=326,189
        for r,ls in [(54,'-'),(36,'-'),(30,':'),(20,'-'),(12.6,'-'),(pitch,'-.'),(33,'-.')]:
            a.add_patch(Circle((cx,cy),r,fill=False,lw=.75,ls=ls,edgecolor=ink))
        for j in range(4):
            q=j*pi/2
            for r,b,h in [(pitch,q,5.5),(33,q+pi/4,2.8)]:
                a.add_patch(Circle((cx+r*cos(b),cy+r*sin(b)),h,fc=gray,ec=ink,lw=.8))
        for dx,dy in [(59,0),(0,59)]:a.plot([cx-dx,cx+dx],[cy-dy,cy+dy],color=ink,lw=.55,ls='-.')
        t(326,252,'FRONT    /    tool removed',10,teal,True,ha='center')
        for i,line in enumerate([f'03 • 05 • 09     Ø108     4 × Ø11 on Ø{2*pitch:g}', '04 keeper     Ø72 / Ø60.4    nose ID 40',
            '4 × M3 at 45° on Ø66     9 deep in body','Ø6 cable exit +Y at z 28.4    slack lead','09 rear     Ø16 through    20 thick','4 × M4 on Ø60 at 45°    13 deep']):
            t(249,120-8*i,line,10)
        for x,head,lines in [(16,'01   /   Gauge head',['Ø60 × 20.4     C3 gauge at z 2.50','Pilot clearance 0.20 radial. Keeper gap 0.50.','Socket fit open. Set the pin on the flat.']),
                (151,'02   /   Three-channel cell',['Target Ø60 / Ø30 × 16     ≥25 kN total','Read sectors independently. Tare holder weight.','Verify head freedom and absence of bypass.']),
                (283,'03   /   Reaction bore',['Ø28 through. Front snap at 39–42, R0.4.','Other grooves 73.32–75.32 and 92–94.','Check compressed clips before loading.'])]:
            t(x,59,head,11,teal,True)
            for j,line in enumerate(lines):t(x,48-j*8,line,9.1)
        pdf.savefig(f);plt.close(f)
        f,a,t=frame(3,'Release circuit    /    Direct pull measurement','03    SEPARATE STATIC OIL SUPPLY     •     Functional schematic     •     NTS     •     All catalogue selections open')
        def box(x,y,w,h,head,desc):
            a.add_patch(Rectangle((x,y),w,h,ec=teal,fc='#eff7f6',lw=1))
            t(x+w/2,y+h*.64,head,10,ink,True,ha='center');t(x+w/2,y+h*.29,desc,9,ink,ha='center')
        def arrow(x,y,u,v):a.annotate('',xy=(u,v),xytext=(x,y),arrowprops=dict(arrowstyle='->',lw=1.3,color=ink))
        for x,h,d in [(16,'Power unit','Filter + isolation'),(117,'Pressure limit','Independent relief'),(218,'3/2 hold-to-run','Rest vents to tank'),(319,'Annular release','Ø44 / Ø14 trial')]:
            box(x,216,83,30,h,d)
            if x!=319:arrow(x+83,231,x+101,231)
        for x,h,d in [(117,'Tank','Depressurise and verify'),(319,'Gauge + dump','At cylinder port')]:box(x,169,83,26,h,d)
        arrow(158,216,158,195);a.plot([259,259],[216,182],color=ink);arrow(259,182,200,182)
        a.plot([309,309,319],[231,182,182],color=ink)
        t(16,149,'BENCH STACK    /    nominal clamped positions',11,teal,True)
        t(218,149,'HOLD POINTS    /    verify before use',11,teal,True)
        col1=[f'05   Reaction washer Ø108 / Ø14.4 × 6     z {rearz:g}',f'06   Guide tube Ø38 / Ø30 × {stand-seat:.1f}     z {seat:g}',
             f'07   105 main discs Ø28 / Ø14.2     length {p.b.pack:.3f}',f'08   Setting nut M12 trial     Ø26 × 12     z {springend:.3f}',
             f'09   Rear plate z {stand:g}–{ram:g}     use a piloted actuator',
             f'10   Four M10 tie studs     length {ram+13-base+13:.1f}     8 nuts',
             '12   1,366.6 mm² trial. Nominal push 8.65 kN at 63.3 bar.',
             '13   Independent stop at z 5.35 on the ejector face.',
             '14   M10 × 1 front    Ø12 tail    Ø3 through bore.',
             '15   Six jaws. Finish crown per crown.csv before use.',
             '16   Use the actual carrier, pins, return and reaction packs.']
        col2=['Rate and enclose both spring packs and the ejected holder.',
              'Use guided compression tooling and an unloaded catch cradle.',
              'Calibrate three sectors with central and eccentric reference loads.',
              'Measure sum and moments. Reject any axial bypass or binding.',
              'Record cam, carrier and face gaps at three circumferential points.',
              'Close oil supply to measure pull. Vent before inspection.',
              'Do not rely on a pressure gauge as a pull measurement.',
              'Derive the relief setting from the weakest verified part.',
              '120 bar is the absolute working ceiling, including transients.',
              'The lock pilot check belongs on the machine lock circuit only.',
              'All test speeds on this fixture are zero.']
        for j,lines in enumerate((col1,col2)):
            for i,l in enumerate(lines):t(16+202*j,135-9*i,l,9.6)
        t(16,29,'Trial dimensions only. Material, fastener preload, cell mounting limits, containment, travel stops and proof loads need signed review.',10,rust,True)
        pdf.savefig(f);plt.close(f)
        f,a,t=frame(4,'Opposed lock A    /    Pilot-operated check','04    MACHINE LOCK ONLY     •     Local holding manifold     •     Functional schematic     •     NTS')
        box(16,212,78,30,'Regulated supply','Target 98–100 bar')
        box(114,212,75,30,'Directional valve','P to A  /  A to tank')
        box(220,212,86,30,'Pilot check','Free A → C   •   block C → A')
        box(332,212,72,30,'C  /  lock port','5.87 mL swept')
        arrow(94,227,114,227);arrow(189,227,220,227);arrow(306,227,332,227)
        a.add_patch(Rectangle((208,124),202,131,ec=rust,fc='none',ls='--'))
        t(213,249,'DIRECTLY MOUNTED AT THE LOCK',9,rust,True)
        box(16,158,78,30,'Release pilot','Normally vented')
        a.plot([94,263],[173,173],ls='--',color=ink);arrow(263,173,263,212)
        box(331,159,73,30,'Pressure sensor','Downstream of check')
        a.plot([319,319,331],[227,174,174],color=ink)
        box(221,130,86,26,'Trapped-volume relief','Protected return to tank')
        a.plot([319,319,307],[174,143,143],color=ink)
        box(16,111,78,26,'Safe drain','Verify zero pressure')
        arrow(221,143,94,124)
        t(16,94,'ENGAGE AND HOLD',11,teal,True);t(217,94,'RELEASE AND ISOLATE',11,teal,True)
        for j,lines in enumerate((['At verified rest, index and charge the seated ring.','Require pressure at C plus both position confirmations.','Keep the release pilot vented. A line loss seats the check.',
          'Trip on falling pressure in time to stop the workpiece.','Validate trapped oil, hot leakage and independent retention.'],
          ['After safe workpiece standstill, route A to tank.','Pressurise the release pilot. Prove full lift and shoe clearance.','Isolate and safely bleed C before servicing the mechanism.',
           'Limit pressure at C including thermal expansion to 120 bar.','Pilot ratio, cracking, drain and leakage ratings remain open.'])):
            for i,l in enumerate(lines):t(16+j*201,81-9*i,l,9.5)
        t(16,30,'A downstream rupture or seal failure can still unload the lock. The check alone cannot guarantee safe holding.',10,rust,True)
        pdf.savefig(f);plt.close(f)
if __name__=='__main__':render()
