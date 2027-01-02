# SPDX-License-Identifier: MIT OR Apache-2.0
"""Design study. Not released for manufacture. mm. All unsourced shapes trial envelopes."""
import front_cad as fc
from c4_shape import *
import c4_profile as iso4
lobe4,blank4=iso4.external(fc)
@cache
def gauge(bound=False,B=9.,G=10.,R=1.,L=17.5,h=.4):
    C,Z,end,z1,E=iso4.groove(B,G,R,L,h)
    def lines(a):return [(x,y,None,'') for x,y in zip(a,a[1:])]
    a=[(0,-16),(1.6,-16),(1.6,-3),(7,-3),(7,5),(7.15,5),(7.15,9),(B,9),(B,L+2-3.4),(G,L+2-3.4+G-B),(G,Z)]
    b=[(E,z1),(B,L+2+h),(B,L+3.4),(B+2.1*tan(pi/12),L+5.5),(10.6,24.4),(0,24.4),a[0]]
    seat=(a[-1],b[0],(C+R*cos(end/2),Z+R*sin(end/2)),'')
    hole=o.Revolve(profile(lines(a)+[seat]+lines(b)),axis,360)
    if bound:return cyl(13,-15,24)-hole
    return blank4()-hole-drill((0,-16,11.5),(0,16,11.5),2.3)
@cache
def shaft4(rig=False):
    r=23 if rig else 26
    a=[(10,0),(r-.35,0),(r,.35),(r,23.75),(r+.25,24)]
    a+=([(33,24),(33,28),(16,28)] if rig else
        [(37.8,24),(38,24.2),(38,30.1),(33,30.1),(33,p.seat),(30,p.seat),(30,p.end),
         (28,p.end),(28,p.end+10),(22,p.end+10),(22,180),(16,180),(16,144),(17,144),(17,141),(16,141)])
    a.extend([(16,24.25),(10,24.25)])
    s=ring(a)-cyl(15.5,-1,1.1)-lobe4(.85,23.5,.035)-cyl(15,23.4,24.26)
    s=s-drill((0,11.52,22.4),(0,r+1,22.4),1.1)
    return s if rig else s-teeth_cut(False)
@cache
def cam4():
    return ring([(1.2,15.75),(7.8,15.75),(7.8,16.43),(4.1+1.2*slope,16.8),
        (4.1-2*slope,20),(2.35,24),(2.35,37),(4.2,42),(4.2,191),(1.2,191)])
@cache
def slider():
    body=Box((8.42,-4.55,32.6),(15.05,4.55,60))-Box((8,-3.19,32),(16,3.19,41.5))
    return body-drill((px,-6,pz),(px,6,pz),1.90)
@cache
def cage():
    block=tube(8.05,15.97,32.5,60)-array(Box((8.405,-4.565,32),(15.065,4.565,61)),6)
    block=block-array(Box((6.9,-3.32,31),(9,3.32,41.2)),6)
    # Rod pilot and light anti-whip bushes adjacent to the ties.
    stem=ring([(5.3,59.8),(8.2,59.8),(8.2,78),(7.9,78),(7.9,93),(4.215,93),(4.215,78),(5.3,78)])
    return block+stem
def tie(offset,stop):
    return cyl(1.30,60+offset,139+stop,px)+cyl(2.33,139+stop,140.95+stop,px)
def guide4():
    return tube(8.35,15.95,95,99)-array(cyl(1.325,94,100,px),6)
def hardware(on):
    parts=fc.assembly('locked' if on else 'milling')
    for key,label,col,k,q in parts[next(i for i,x in enumerate(parts) if x[0]=='shoe'):]:
        if key=='shoe':q=shift(fc.shoe(27),0 if on else -p.travel)
        if key=='front_housing':q=q-cyl(56.80,35,45.4)
        if key=='tooth_piston':q=q-array(cyl(2.05,28,36,44),6)
        if key=='pressure_cup':q=q-array(Box((55.36,-2.02,36.9),(58,2.02,42.2)),2)
        yield key,label,col,k,q
@cache
def outer(on):return list(hardware(on))
def positions(state):
    # Empty is hydraulically held open. Loss of release pressure is not a rated empty spin state.
    return (4.35,7.4,.45,.32) if state in ('released','empty') else (0.,0.,0.,0.)
def assembly4(state):
    rig=state=='rig'
    swing,travel,offset,stop=positions(state)
    parts=[]
    def add(name,q,c,k='estimate',n=1):
        for i in range(n):
            label=name+('_%02d'%(i+1) if n>1 else '')
            part=rot(q,360*i/n)
            assert len(part.solids)==1 and part.mass>0,(name,part.mass,len(part.solids))
            parts.append((name,label,c,k,part))
    env='estimate envelope, selection open'
    add('dummy_head' if rig else 'shaft40',shaft4(rig),'shaft')
    add('index_key',drill((0,11.52,22.4),(0,22.8 if rig else 25.8,22.4),1.1),'steel')
    if state!='empty':add('PSC40_gauge',shift(gauge(),-.65 if travel else 0),'tool','standard inputs, receiver fit open')
    add('jaw_blank',shift(jaw().Rotate(pivot4,swing),offset),'jaw','estimate before crown grind',6)
    add('heel',shift(slider(),offset),'steel','estimate',6)
    add('pin',drill((px,-4.5,pz+offset),(px,4.5,pz+offset),1.9),'draw',env,6)
    add('axial_tie',tie(offset,stop),'carrier','estimate',6)
    add('cam_rod',shift(cam4(),-travel),'draw')
    add('guide_cage',cage(),'carrier')
    add('tie_steady',guide4(),'steel')
    angle=radians(swing)
    rg=px+(10.7-px)*cos(angle)-8.6*sin(angle)
    zg=pz-(10.7-px)*sin(angle)-8.6*cos(angle)+offset
    add('garter',tube(rg+.09,rg+.65,zg-.26,zg+.26),'spring',env)
    yoke=ring([(5,134),(15.75,134),(15.75,139),(7,139),(7,174),(5,174)])-array(cyl(1.36,133,140,px),6)
    add('common_yoke',shift(yoke,stop),'carrier')
    add('yoke_stop',tube(7.2,15.9,139.32,141)-array(cyl(2.55,139,141.1,px),6),'steel')
    add('snap',tube(14.2,16.97,141,144)-Box((0,-1,140),(18,1,145)),'steel',env)
    add('seat',tube(7.25,15.9,144,147),'steel')
    add('common_pack',tube(7.3,15.6,147,170+stop),'spring',env)
    add('pack_nut',tube(7,15.8,170+stop,174+stop),'steel',env)
    if rig:
        add('cell_annular',tube(16.5,32,28,42),'oil',env)
        add('dummy_barrel',ring([(16,42),(34,42),(34,180),(16,180),(16,144),(17,144),(17,141),(16,141)]),'shaft')
        add('reaction',tube(4.6,34,180,184),'steel')
        add('cam_pack',tube(4.5,15.8,184,212),'spring',env)
        add('rod_extension',tube(1.2,4.2,191,220),'draw')
        add('cap_nut',tube(4.2,15.8,212,218),'carrier')
        add('ram_frame',tube(25,34,184,229),'housing')
        add('release_cylinder',cyl(34,229,258),'piston',env)
        add('thrust_pad',cyl(8,220,229),'steel')
    else:
        seal=ring([(26.3,1),(31,1),(31,17),(34,17),(34,19.25),(26.3,19.25),
                   (26.3,13),(28,13),(28,10),(26.3,10),(26.3,7),(28,7),(28,4),(26.3,4)])
        seal=seal-drill((27,0,11.5),(32,0,11.5),.8)-drill((0,-33,5.5),(0,-27,5.5),1.25)
        add('purge_labyrinth',shift(seal,0 if state=='locked' else -p.travel),'housing')
        parts+=outer(state=='locked')
    return parts
if __name__=='__main__':
    for state in ('rig','milling','released'):
        parts=assembly4(state)
        print(state,len(parts),[(a,round(q.mass*.00785,3)) for a,_,_,_,q in parts[:39] if a in ('heel','axial_tie','pin','jaw_blank')][:22:6],flush=True)




