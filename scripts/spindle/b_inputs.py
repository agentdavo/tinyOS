# SPDX-License-Identifier: MIT OR Apache-2.0
"""Phase 2b additions. N mm MPa unless stated. Original register retained as history."""
import json
import subprocess
from pathlib import Path
from math import pi, hypot
import inputs as d
import clamp
from scipy.optimize import brentq

def study(key, val, unit, src='2b design sweep', status='estimate'):
    return d.data('2b '+key, val, unit, src, status)

F, arm, off, overload, drill, td, peak = study('turn, reach, offset, overload, drill, drill torque, motor',
    (1000,70,22,2000,1600,13.4,20),'N mm mm N N Nm Nm','2b request and 6WN10-1BA0 p1','requirement')
ceiling = study('provisional ceiling',16000,'N','user, EWS p15 automatic applicability open')
root = Path(__file__).resolve().parents[2]
rows = [dict(field.split('=',1) for field in line.split('\t')[1:])
        for line in (root/'hal/wasm/toolpods.tsv').read_text().splitlines()
        if line.startswith(('station\t','changer\t'))]
cap = study('length cap',int(rows[-1]['longest']),'mm','hal/wasm/toolpods.tsv changer','requirement')
src = 'machines/sim_tools.js PSC, library, EXTENSIONS and solids'
psc, stock, items = json.loads(subprocess.check_output(['node','-e',"""
const s=require('./machines/sim_tools.js');
console.log(JSON.stringify([s.PSC,s.pockets,s.library.flatMap(t=>s.EXTENSIONS.map(e=>
 [t.id,t.name,t.kind,e,t.length+e,t.radius,t.reach,s.solids(t,e)]))]))
"""],cwd=root))
# The wide face mill leaves both neighbouring stations empty. Preserve pocket numbers.
assert [(p['id'],p['ext']) if p is not None else None for p in stock]==[
    (int(r['library']),int(r['ext'])) if int(r['physical_tool']) else None for r in rows[:-1]]
study('PSC',psc,'mm',src)
study('library combinations before length cut',len(items),'count',src,'calculated')
ri, ro = psc['receiver']['mouth']/2, psc['flange']/2
edge = ro-study('edge break',.5,'mm',src+' L322')
kern = (edge**2+ri**2)/(4*edge)
minimum = F*hypot(arm,off+kern)/kern
foundation = study('normal bedding stiffness',(10000,50000),'N/mm3')
reserve, drift = study('pull gauge error, between-check allowance',(300,300),'N')
B,L = study('Roehm B and max L',(28,78.5),'mm','287-65 p28 historical','catalogue')
draw,pull,ht,ho,he = d.bought
n,m = study('disc series groups and count per group',(35,3),'counts')
s = brentq(lambda x:m*clamp.disc(x)-draw,0,clamp.h)
pack = n*(m*clamp.t+clamp.h-s)
bore = study('purchased envelope aft ID after L through nut',19,'mm')
pre = study('71912 ACE/HC pair A B C',(139,418,836),'N',d.SKF+'158','catalogue')
stiff = study('71912 ACE steel pair A B C',(115,173,228),'N/um',d.SKF+'180','catalogue')
speed = study('QBC A B C factors',(.64,.53,.32),'ratio','SKF 10112/6 p29','catalogue')
study('preload multiple QBC',2,'ratio',d.SKF+'163 table 15','catalogue')
duty = tuple((w,r,f,drill if i==1 else a,l) for i,(w,r,f,a,l) in enumerate(d.duty))
study('same example duty with revised drill',duty,'fraction rpm N N mm')
study('installed stiffness, friction torque, row lifts and operating speed ratings',None,'N/um Nm N rpm','SKF','open')
study('automatic set upper, force curve, stroke datums, speed',None,'N mm rpm','Roehm and holder makers','open')
study('rotor set with Pt1000','1FE1042-6WN10-6BA0','request','Siemens 09/2019 p44 position 13','open')
nc,dc,oc,pr,stroke,pl = study('actuators number, bore, OD, pitch radius, travel, length',
                             (8,14,20,45,2.5,12),'count mm')
area = nc*pi*dc**2/4
net = d.working*area-d.loss
wedge,muw,grip,gap = study('wedge, sliding mu, clamp friction, radial take-up',
                            (10,.08,(.02,.05,.10),.15),'deg ratio ratio mm')
radius,width,coverage = study('collar radius z24..34, contact width, wrap fraction',(38,8,.8),'mm mm ratio')
guide,play,runout,shoe = study('guide radius, tangential clearance, centre mismatch, opposed shoe radius',
                              (45,10,5,30),'mm um um mm')
lateral,track,guide_k,band_k = study('A centring, tooth pair axial, guide and band tangential total',
                                  (500,100,600,300),'N/um')
leaves,length,breadth,thick = study('tangential diaphragm links, free length width thickness',
                                     (8,25,5,.5),'count mm')
tool_d,shock = study('turning tool equivalent solid diameter and shock multiplier',(25,2),'mm ratio')
sep = study('distance below 2x coincidence',.20,'fraction')
study('jointed assembly modal data, balance, actual mass distribution',None,'Hz g.mm kg mm','tool makers','open')
study('allowable contact, shaft, diaphragm, housing and band stress',None,'MPa','materials and endurance tests','open')

rear_p = study('71908 ACE/HC A B C',(84,250,505),'N',d.SKF+'158','catalogue')
rear_k = study('71908 pair steel A B C',(78,117,153),'N/um',d.SKF+'180','catalogue')
rear_v = study('DB speed factors',(.80,.65,.40),'ratio',d.SKF+'194','catalogue')
mu_ref = study('ACBB single friction reference',.002,'ratio','SKF General catalogue friction Table 1, near P=0.1C','catalogue')
study('tool elastic scaling',(1,.5),'ratio')
study('taper force and moment sensitivity',(0,.2),'fraction')
study('locked and drill load direction sensitivity',(-1,1),'sign')
study('arrangement A and B tooth lift',2.2,'mm','legacy lift mill_spindle.py')

lift = d.TABLE['2b arrangement A and B tooth lift'][0]
tooth_z = study('A front shoe start, collar start, teeth plane, actuator start, rear face',
                (24,28,34,34,46),'mm')
study('diaphragm tooth actuator pressure',35,'bar')
study('A residual height errors',(0,2,5),'um')
study('sleeve nose effective inner radius',14,'mm')
study('trial piston floor and seal piston lengths',(4,5),'mm')
study('guide axial span',10,'mm')
study('nominal turn support station',30,'mm')

operating = study('trial clamp supply',100,'bar')
study('drift or gauge bounds subject to validation',None,'N','metrology','open')
study('piston set outboard radius available z34..36',57.5,'mm',d.S+' nose')
study('alternative pack weakening and gain loss',(.8,.95),'ratio')
study('taper drive radius proxy',11,'mm',src)
study('clamp return drag and guide takeup extra margin open',None,'N mm','test','open')
study('16 drill cutting energy, verification open',None,'J/mm3','drill supplier','open')

study('drill diameter, feed',(16,.2),'mm mm/rev','2b request','requirement')
study('A shoe contact, diaphragm and piston retention strength',None,'MPa','material, contact test','open')
study('flange face z, thickness, M8 envelope R, M5 clearance R',(36,10,6.5,2.7),'mm',d.S+' L207-225')
study('nominal QBC bearings installed stiffness and friction torque at 15k',None,'N/um Nm','SKF','open')
study('allowable overload gap, pressure, cut duration and frequency',None,'um MPa s Hz','holder and owner','open')
study('B oil hold-up volume, allowable leakage, closing time',None,'mm3 mm3/s s','stop validation','open')
study('clamp residual band and flange microslip stiffness',None,'N/um','joint tests','open')
study('bought set rotor and jaws permissible stress',None,'MPa','supplier','open')
