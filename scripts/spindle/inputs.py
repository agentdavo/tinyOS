# SPDX-License-Identifier: MIT OR Apache-2.0
"""Phase 2 input register. Run directly for the table. S and P refer to the two mill scripts.
Read legacy literal data without importing OCCT or running the old calculation.
"""
import ast
import math
from pathlib import Path

TABLE = {}
S = 'mill_spindle.py'
P = 'mill_plates.py'
REQ = 'Revised phase 2 request'
TRIAL = 'Phase 2 sensitivity case, no qualification'
SKF = 'SKF 13383/2 EN PDF p.'
M1 = 'Supplied 6WR drawing and data, see report'
def data(key, value, unit, source=TRIAL, status='estimate'):
    assert key not in TABLE
    TABLE[key] = (value, unit, source, status)
    return value


def literal(file, name):
    for stmt in ast.parse((Path(__file__).parents[1] / file).read_text(encoding='utf8')).body:
        if isinstance(stmt, ast.Assign) and len(stmt.targets) == 1:
            target = stmt.targets[0]
            if isinstance(target, ast.Name) and target.id == name:
                return ast.literal_eval(stmt.value)
            if isinstance(target, ast.Tuple) and name in [t.id for t in target.elts]:
                return ast.literal_eval(stmt.value.elts[[t.id for t in target.elts].index(name)])
    raise KeyError(name)


def old(name, unit, file=S):
    return data(name, literal(file, name), unit, file + ' ' + name)


rpm = old('RPM', 'rpm')
working = data('pressure ceiling', 120, 'bar', REQ, 'requirement') / 10  # MPa
limits = data('face minima', (80, 240), 'N/um', REQ, 'requirement')
pull = data('worst pull floor', 12000, 'N', REQ, 'requirement')
E, G, rho = old('E', 'MPa'), old('G', 'MPa'), old('RHO', 't/mm3')
shaft = old('SHAFT', 'L, OD, ID mm')
front, rear = old('FRONT', 'mm'), old('REAR', 'mm')
load, reach, offset = (old(key, 'N' if key == 'CUT' else 'mm') for key in ('CUT','REACH','SIDE'))
radii = [old(key, 'mm') for key in ('RING_R','RING_S')]
piston = old('PISTON', 'radii mm')
teeth = old('TEETH', 'count')
half = math.radians(data('half angle', 30, 'deg', S+' L144'))
kt = data('tooth axial stiffness cases', (20,100,300), 'N/um per tooth both flanks')
patch = data('tooth effective face area', (2,5), 'mm2 per flank')
loss = data('lock return + drag', 2000, 'N')
err = data('height sweeps', (-10,0,10,30,50,70), 'um')
pair = data('pair axial A', (115,78), 'N/um', SKF+'180 table 29a','catalogue')
hybrid = data('hybrid multiplier', 1.11, 'ratio', SKF+'175','catalogue')
pre = data('pair preload A', (139,84), 'N', SKF+'158','catalogue')
C = data('dynamic ratings', (15300,9230), 'N', SKF+'228,218','catalogue')
C0 = data('static ratings', (11200,5850), 'N', SKF+'228,218','catalogue')
e, X, Y, Y0 = data('single ACE factors', (.68,.41,.87,.38), 'ratio', SKF+'193 table 37','catalogue')
ka = pair[0]*hybrid*2

disc = old('DISC','OD ID t h mm')
cone, flank, mu = old('CONE','deg'), old('FLANK','deg'), old('MU','ratio')
bar = old('STROKE','mm')
disc_material = data('spring E, nu', (206000,.30),'MPa, ratio', S+' L83')
wear = data('net retention including wear and scatter',.80,'fraction','old weak setting as study point')
stack = data('alternative disc groups, parallel, tool deflection',(29,4,.270),'count,count,mm')
release = data('release effective OD/ID, gap, float, total stroke',(44,14,1.5,1,9.5),'mm')
allow = data('opening factor, other drag and eject', (1.15,1000),'ratio,N')
bias = data('positive measurement bias incl. onset travel and drag',300,'N')
warning = data('planned warning fraction',.85,'ratio')
grip = data('segments, cone patch, flank patch, root width, thickness, lever arm',
            (6,6,4,6,3,2),'count, mm2, mm2, mm, mm, mm')
rod = data('drawbar OD and coolant ID',(8.4,3),'mm',S+' L248-252')
bought = data('Roehm 1191003', (4000,13000,10.2,5.3,11.5),'N,N,H mm',
              'Roehm 287-65 PDF p.28 (historical)','catalogue')
holder = data('weakest approved holder upper pull',None,'N','holder makers and ISO 26623','open')
cycle = data('clamp events, operating hours, service years',(10,4000,5),'per h,h/year,year')
data('spring fatigue curves, coating and load scatter',None,'cycles,ratio','disc supplier','open')

face = old('FACE','mm')
ram_r = old('CARTRIDGE','mm',P)
ram = data('uncut y min/max, bore end and damper Z, hole radius',
           (-51,42,465,500,20),'mm',P+' L507-526,975; mill_structure.py L56-59')
neck = data('lantern step Z, reduced radius, bore radius, actuator radius, claw ID/OD',
            (461,40,33,30,46,58),'mm')
spacer = data('matched spacer per gap',2,'mm')
jet = data('oil feed bore, side ligament',(.8,.6),'mm')
bearing = data('front/rear d D B',((60,85,13),(40,62,12)),'mm',SKF+'228,218','catalogue')
stator = data('length, core, bore ref, seats, runout, pitch, water/drain max and spacing',
              (157,100,55.1,95,93,.03,89,12,90,5,124),'mm',M1,'catalogue, sister variant')
data('length and core plus/minus, fixing',(0.4,1.5,'6 M4 x 8 deep'),'mm',M1,'catalogue, sister variant')
rotor = data('rotor bore, mass, polar inertia',(44,.6,.00033),'mm kg kg.m2',M1,'catalogue, sister variant')
rguess = data('rotor OD and length',(54,100),'mm',REQ)
data('disputed masses',(4.6,6,6.5),'kg','6WR sheet, drawing, NC 61 per user','open')
data('6WN rotor OD, length, fit and motor mass',None,'mm,kg','Siemens','open')
layout = data('front nut length, motor gap, jacket rear allowance, flange, sleeve length',
              (9,5,4,7,20),'mm')
tail = data('shaft extension after sleeve, lantern end from shaft, union start, length, radius',
            (4,41,43,26,15),'mm',S+' L258-269')
spring_z = data('spring pack start, cap envelope, plug length',(127,8,12),'mm','trial seat, cap and plug from S239-259')

shear = data('shear correction',.55,'ratio',S+' L113')
socket = data('equivalent round cavity steps',((.5,25.2),(20.4,23.4)),'end z,ID mm',S+' L162-186 envelope')
angle = data('ACE angle',25,'deg',S+' L52','catalogue')
speed_k = data('fraction of nominal tangent at 15k',(1,.85,.7),'ratio')
tools = data('empty, typical, heavy proxy mass, overhang CG, transverse Jcg, polar J',
             ((0,0,0,0),(.9,45,.00054675,.0003),(2,90,.004,.001)),'kg,mm,kg.m2,kg.m2',
             'S126-130 and sim.cpp LOADS typical, extreme tool unknown')
data('actual maximum tool and CG',None,'kg,mm','tool inventory measurements','open')
extras = data('drawbar mass, nut, tail, rotating front/rear bearing parts',
              (.32,.114,.53,.05,.03),'kg', 'Phase 1 envelopes plus trial rotating fractions')
speed = data('single oil speed and reduction',(36000,.64,52000,.8),'rpm,ratio,rpm,ratio',
             SKF+'228,218,194','catalogue')
duty = data('example mill, drill, skive, idle duty',
            ((.35,15000,500,150,60),(.20,6000,100,1000,80),
             (.15,3000,800,250,90),(.30,12000,0,0,0)),'fraction,rpm,Fr N,Fa N,arm mm')
data('actual duty and L10 target',None,'fraction,rpm,N,mm,h','owner, holder and process data','open')

nu = data('elastic Poisson ratio',.30,'ratio')
alpha = data('thermal expansion',11.5e-6,'1/K')
thermal = data('warm shaft, rotor, bearing ring, housing rises',(30,45,25,15),'K')
fit = data('diametral interference rotor, front inner, rear inner, rear carrier clearance',
           (25,6,5,20),'um')
fric = data('rotor interface friction cases',(.06,.12),'ratio')
thickness = data('trial front/rear inner ring radial sections',(5,4),'mm')
peak = data('peak drive torque',22,'Nm','hal/wasm/sim.cpp L197 estimate')
contact = data('race mismatch sweep, actual transfer open',(-2,0,2),'um equivalent axial closure')
data('actual shrink, seat tolerances and preload map',None,'um,N','SKF and Siemens','open')

notches = data('shaft fatigue concentration sweep',(1.5,3,5),'ratio')
data('shaft endurance, yield, ultimate and notch data',None,'MPa,ratio','material and process approval','open')
cool = data('reference mechanical power, efficiency cases, row drag front/rear',
            (14400,(.90,.94,.97),.06,.04),'W,ratio,Nm,Nm')
water = data('water cp, density, permitted rise and reference flow',(4180,1,5,8),'J/kgK,kg/L,K,L/min')
purge = data('seal mean diameter, radial gap, outward speed',(76,.1,10),'mm,mm,m/s')
oil = data('oil guideline',1.3,'mm3/h per mm mean diameter',SKF+'118','catalogue')
air = data('2.3 bore transport per line',(1000,1500),'Nl/h','SKF 951-170-004 EN p.60','catalogue')
proof = data('hypothetical isolated static test ratio',1.5,'ratio')
bench = data('wall allowable for sensitivity only',150,'MPa')
bolt = data('trial M5/M8 net areas, joint fraction, initial clamps, friction',
            (14,36,.2,4000,10000,.12),'mm2,mm2,ratio,N,N,ratio')
data('actual test basis, allowable pressure, bolt and wall allowables',None,'MPa','pressure and joint review','open')
screws = data('flange centres',[(s*66.5,y) for s in (-1,1) for y in (-45,-15,15,41)]
              +[(s*28,y) for s in (-1,1) for y in (-58.5,57)],'mm',S+' L41')
data('ISO 26623 profile, tolerances, allowable pull and gripper geometry',None,'mm,N','controlled interface data','open')


shell = data('lock inner ID radius, outer ligament proxy, nose bolt circle radius',(33.5,50.7,53.4),'mm',
             S+' L207-218 near clearance hole, no threaded hole allowance')
old_mass = data('old with tool',22.844512481975723,'kg','sim_parts.js result.mass.spindle','calculated')
row_mass = data('bearing unit masses',(.16,.088),'kg',SKF+'228,218','catalogue')
motor_cases = data('motor assembly interpretations',(4.6,6.5,6.6),'kg','user data, conflicting scopes','open')
fill = data('spacer fill fraction for mass',.6,'ratio')
variation = data('shaft equivalent area variation',(-2,0,2),'mm on bore diameter')
data('disc II/III allowable cycles',None,'cycles','spring maker S-N/Haigh and endurance test','open')


motor_loss = data('6WN motor heat at rated and maximum speed',1400,'W',
                  'Siemens 1FE1 09/2019 PDF p.67','catalogue')
data('6WN10-1BA0 check', (55.1,95,93,44,.6,.00033,20,'KTY84'),
     'ref bore, housing and rotor mm, kg, kg.m2, Nm, sensor',
     'Siemens 6WN10-1BA0 drawing and specification p.1','catalogue')
data('example EWS.PSC 32 only',16000,'N','EWS Driven and Static Tools p.15','catalogue')


if __name__ == '__main__':
    print('input | value | unit | source | status')
    for key,row in TABLE.items():
        print(key,*row,sep=' | ')
