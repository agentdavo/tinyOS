# SPDX-License-Identifier: MIT OR Apache-2.0
"""Adapt the phase 2 Timoshenko solver in memory. All historical files and values preserved."""
from contextlib import contextmanager
from math import pi, tan, radians, ceil
import numpy as np
from scipy.linalg import eigh
import b_inputs as b
import inputs as d
import shaft as s
import layout as L
import clamp

new = [(24,46,b.B),(10,2*b.radius,b.B),(12,66,b.B),(b.L-L.start,60,b.B),
       (L.end-b.L,60,b.bore),(L.step-L.end,56,b.bore),*L.sections[-3:]]
md = b.n*b.m*clamp.t*pi*(clamp.D**2-clamp.di**2)/4*d.rho*1000

@contextmanager
def installed(i):
    originals = (s.ends,s.points,s.bands,L.sections,d.socket,d.ka,s.kr)
    try:
        L.sections = new
        d.socket = ()
        s.ends = np.cumsum([q[0] for q in new])
        assert s.ends[-1]==L.length
        d.ka = 2*b.stiff[i]*d.hybrid
        s.kr = np.repeat([b.stiff[i],d.pair[1]],[4,2])*d.hybrid/(4*tan(radians(d.angle))**2)
        s.bands = [s.bands[0],(s.s0,s.s0+b.pack,md,md*(clamp.D**2+clamp.di**2)/8),s.bands[-1]]
        s.points = sorted(set([0,*s.ends,*s.rows,s.a0,s.a1,s.s0,s.s0+b.pack,30,
                               L.end+d.layout[0]/2,L.r1+d.layout[-1]/2]))
        yield
    finally:
        s.ends,s.points,s.bands,L.sections,d.socket,d.ka,s.kr = originals


def inventory():
    for idx,name,kind,ext,l,r,offset,parts in b.items:
        if l>b.cap:
            continue
        spans = sorted((v['from']-l,min(0,v['to']-l),v['r']) for v in parts
                       if v['from']<l and v['to']>v['from'])
        # Only a volume proxy. Add the hollow shank inside the interface once.
        p = b.psc
        shank = pi/4*(p['dm']**2-p['bore']**2)*p['shank']*d.rho*1000
        m = shank
        j = shank*(p['dm']**2+p['bore']**2)/8
        x = -shank*p['shank']/2
        it = j/2+shank*p['shank']**2/3
        for a,z,R in spans:
            dm = pi*R**2*(z-a)*d.rho*1000
            m += dm
            x -= dm*(a+z)/2
            j += dm*R**2/2
            it += dm*(R**2/4+(z-a)**2/12+(a+z)**2/4)
        tool = (m,x/m,(it-x*x/m)*1e-6,j*1e-6)
        yield (idx,name,kind,ext,l,tool,spans,shank,r)


def bending(base,t,dx,flex=1):
    # Extend from the free tip to the shared face node. Downweight all tool spans for a sensitivity.
    nodes,K,M,J,_ = base
    span,h = t[6:8]
    seg = []
    last = -t[4]
    for a,z,R in span:
        assert abs(last-a)<1e-5 and R>0
        n = ceil((z-a)/dx)
        seg.extend([((z-a)/n,R)]*n)
        last = z
    assert abs(last)<1e-6
    k,m,j = np.zeros((3,len(K)+2*len(seg),len(K)+2*len(seg)))
    v = 2*len(seg)
    for mat,val in zip((k,m,j),(K,M,J)):
        mat[v:,v:] = val
    p = b.psc
    sh = p['shank']
    jp = h*.001*(p['dm']**2+p['bore']**2)/8
    m[v:v+2,v:v+2] += h*.001*np.array([[1,sh/2],[sh/2,sh**2/3]])+np.diag([0,jp/2])
    j[v+1,v+1] += jp
    for i,(l,R) in enumerate(seg):
        a = pi*R*R
        I = a*R**2/4
        EI,S = d.E*I*flex,d.G*d.shear*a*flex
        sl = slice(2*i,2*i+4)
        B = [0,-1,0,1]
        V = [-1,-l/2,1,-l/2]
        k[sl,sl] += EI/l*np.outer(B,B)+np.outer(V,V)/(l/S+l**3/(12*EI))
        shape = l/6*np.array([[2,1],[1,2]])
        m[sl,sl] += d.rho*np.kron(shape,np.diag([a,I]))
        j[sl,sl] += d.rho*np.kron(shape,np.diag([0,2*I]))
    return k,m,j


def crossing(mats,sign=-1):
    # At 2x, spin/w = 1/2. Solve reciprocal generalized eigenproblem.
    K,M,J = mats
    i = len(K)-1
    largest = eigh(M-sign*J/2,K,subset_by_index=(i,i),eigvals_only=True)[0]
    return 30/(2*pi*np.sqrt(largest))


def run():
    alltools = list(inventory())
    pockets = {(p['id'],p['ext']) for p in b.stock if p is not None}
    stocked = [t for t in alltools if (t[0],t[3]) in pockets]
    assert len(stocked)==len(pockets)
    print('GEOMETRY',new,'disc mass kg',md)
    with installed(1):
        for t in (d.tools[0],d.tools[1]):
            model = s.fe(t)
            refs = np.array([s.root(t,1,u) for u in (0,-.5,.5)])
            f = np.array([crossing(model[1:4],u)/30 for u in (0,-1,1)])
            print('kg kr transfer FE, Hz transfer FE, delta %',t[0],s.transfer(t,1,static=True),
                  1/s.stat(model)[0][0],refs,f,(f/refs-1)*100)
            assert max(abs(f/refs-1))<.002
        for group in (stocked,alltools):
            spin = [t for t in group if t[2] in ('mill','drill','skive')]
            print('tools, rotating',len(group),len(spin))
            for kind in ('all','mill','drill','skive','turn'):
                g = [t for t in group if kind=='all' or t[2]==kind]
                print(kind,'longest, heaviest',max(g,key=lambda t:t[4])[:6],max(g,key=lambda t:t[5][0])[:6])
            select = {max(spin,key=lambda t:t[4])[0],max(spin,key=lambda t:t[5][0])[0]}
            for scale in (1,.70):
                base = s.fe(d.tools[0],scale,6)
                cases = [(crossing(bending(base,t,5)),t) for t in spin]
                critical,t = min(cases,key=lambda q:q[0])
                soft,worst = min(((crossing(bending(base,u,5,.5)),u) for u in spin),key=lambda q:q[0])
                print('scale, lowest 2x',scale,critical,t[:6],'soft 2x and id',soft,worst[0],
                      'screen limit rpm',min(d.rpm,soft*(1-b.sep)))
                fine = s.fe(d.tools[0],scale,3)
                for speed,u in cases:
                    if u is t or (u[0] in select and u[3]==max(v[3] for v in spin if v[0]==u[0])):
                        mats = bending(fine,u,2.5)
                        rigid = s.fe(u[5],scale)
                        ref = s.root(u[5],scale,-.5)*30
                        print('id ext rigid FE/reference rest Hz, 2x BW FW, 50% tool stiffness BW',
                              u[0],u[3],crossing(rigid[1:4]),ref,crossing(mats,0)/30,
                              crossing(mats),crossing(mats,1),crossing(bending(fine,u,2.5,.5)))
                        assert abs(crossing(mats)/speed-1)<.003
                        assert abs(crossing(rigid[1:4])/ref-1)<.002
