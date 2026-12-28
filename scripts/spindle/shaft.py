# SPDX-License-Identifier: MIT OR Apache-2.0
"""Independent continuous field transfer and two-node Timoshenko FE.
N, mm, tonne, s. Circular whirl equations K - w^2 M + direction*w*spin*J.
"""
from math import pi, tan, radians, ceil
import numpy as np
from scipy.linalg import expm, eigh, solve
from scipy.optimize import brentq
import inputs as d
import layout as L
import clamp

rows = L.front+L.rear
pitch = [np.mean(v[:2]) for v in d.bearing]
kr = np.repeat(np.array(d.pair)*d.hybrid/(4*tan(radians(d.angle))**2),[4,2])
a0 = L.motor + (d.stator[0]-d.rguess[1])/2
a1 = a0+d.rguess[1]
s0 = d.spring_z[0]
s1 = s0+clamp.height
md = clamp.n*clamp.m*clamp.t*pi*(clamp.D**2-clamp.di**2)/4*d.rho*1000
ends = np.cumsum([v[0] for v in L.sections])
points = sorted(set([0,*ends,*rows,a0,a1,s0,s1,*[v[0] for v in d.socket],
                     L.end+d.layout[0]/2,L.r1+d.layout[-1]/2]))
# effective line masses (kg), polar J (kg mm²), spread on each interval
bands = [(a0,a1,d.rotor[1],d.rotor[2]*1e6),
         (s0,s1,md,md*(clamp.D**2+clamp.di**2)/8),
         (0,L.length,d.extras[0],d.extras[0]*7**2/2)]


def fields(z):
    _,D,b = L.sections[np.searchsorted(ends,z)]
    for limit,bore in d.socket:
        if z<limit:
            b=bore
            break
    A = pi/4*(D*D-b*b)
    I = A*(D*D+b*b)/16
    m,j = d.rho*A, 2*d.rho*I
    for lo,hi,kg,J in bands:
        if lo<=z<hi:
            m += kg*.001/(hi-lo)
            j += J*.001/(hi-lo)
    return d.E*I,d.G*d.shear*A,m,j,d.E*A


def point(z,tool,scale):
    K,M,J = np.zeros((3,2,2))
    if z==0:
        kg,l,it,ip = tool
        M = kg*.001*np.outer([1,-l],[1,-l])
        M[1,1] += it*1000
        J[1,1] = ip*1000
        return K,M,J
    if z in rows:
        i = rows.index(z)
        K[0,0] = kr[i]*scale*1000
        mass,r = d.extras[3+(i>=4)],pitch[i//4]/2
    elif z==L.end+d.layout[0]/2:
        mass,r = d.extras[1],32
    elif z==L.r1+d.layout[-1]/2:
        mass,r = d.extras[2],28
    else:
        return K,M,J
    M[0,0] = mass*.001
    J[1,1] = M[0,0]*r*r
    M[1,1] = J[1,1]/2
    return K,M,J


def transfer(tool,scale,hz=0,direction=0,static=False):
    # Exact homogeneous propagation y, theta, shear, moment on every uniform span
    w = 2*pi*hz
    X = np.vstack((np.eye(2),np.zeros((2,2))))
    if static:
        X = np.column_stack((X,[0,0,-1,0]))
    last = 0
    for z in points:
        if z>last:
            EI,S,m,j,_ = fields((last+z)/2)
            H = np.array([[0,1,1/S,0],[0,0,0,1/EI],[-m*w*w,0,0,0],
                          [0,j*w*w*(direction-.5),-1,0]])
            X = expm((z-last)*H)@X
        K,M,J = point(z,tool,scale)
        X[2:] += (K-w*w*(M-direction*J))@X[:2]
        last = z
    if static:
        return 1e-3/np.linalg.solve(X[2:,:2],-X[2:,2])[0]
    return np.linalg.det(X[2:])


def root(tool,scale,direction):
    # First sign change, frequencies in Hz. Synchronous spin when direction = +/-1.
    fn = lambda f: transfer(tool,scale,f,direction)
    start = fn(0)
    for f in range(25,3001,25):
        if fn(f)*start<=0:
            return brentq(fn,f-25,f)
    raise ArithmeticError('First mode not bracketed')


def fe(tool,scale=1,dx=3):
    nodes = [0]
    for x,y in zip(points,points[1:]):
        nodes.extend(np.linspace(x,y,1+ceil((y-x)/dx))[1:])
    N = len(nodes)
    K,M,J = np.zeros((3,2*N,2*N))
    axial = np.zeros((N,N))
    for i,z in enumerate(nodes):
        sl = slice(2*i,2*i+2)
        for mat,val in zip((K,M,J),point(z,tool,scale)):
            mat[sl,sl] += val
        if z in L.front:
            axial[i,i] += d.ka*scale*1000/4
        if not i:
            continue
        l = z-nodes[i-1]
        EI,S,m,j,EA = fields(z-l/2)
        axial[i-1:i+1,i-1:i+1] += EA/l*np.array([[1,-1],[-1,1]])
        # Bending curvature and chord shear strain, condensed shear flexibility
        sl = slice(2*i-2,2*i+2)
        B = np.array([0,-1,0,1])
        V = np.array([-1,-l/2,1,-l/2])
        K[sl,sl] += EI/l*np.outer(B,B)+np.outer(V,V)/(l/S+l**3/(12*EI))
        shape = l/6*np.array([[2,1],[1,2]])
        M[sl,sl] += np.kron(shape,np.diag([m,j/2]))
        J[sl,sl] += np.kron(shape,np.diag([0,j]))
    return nodes,K,M,J,axial


def stat(model,Fr=1,arm=0):
    nodes,K,_,_,A = model
    F = np.zeros(len(K))
    F[:2] = Fr,-Fr*arm
    y = solve(K,F,assume_a='pos')
    axial_u = solve(A,np.eye(len(A))[0],assume_a='pos')
    R = np.array([y[2*nodes.index(z)] for z in rows])
    # Recover the common scale from axial equilibrium under a unit load.
    scale = 4/(d.ka*1000*sum(axial_u[nodes.index(z)] for z in L.front))
    R *= kr*1000*scale
    assert np.allclose([R.sum(),R@rows],[Fr,-Fr*arm],atol=1e-5)
    return y[:2]*1000,1e-3/axial_u[0],R


def modes(model):
    _,K,M,J,_ = model
    # Transform to rest modal basis and solve the two real circular polarizations.
    lam,U = eigh(K,M,subset_by_index=(0,31))
    g = U.T@J@U
    I = np.eye(len(g))
    out = [np.sqrt(lam[:3])/(2*pi)]
    for sign in (-1,1):
        # Symmetric linearization, eigenvalues are signed whirl angular frequencies.
        a = np.diag(np.sqrt(lam))
        B = np.block([[sign*g*2*pi*d.rpm/60,a],[a,0*I]])
        out.append(np.linalg.eigvalsh(B)[len(I)]/(2*pi))
        inv = (I-sign*g)/np.sqrt(np.outer(lam,lam))
        out.append(60/(2*pi*np.sqrt(np.linalg.eigvalsh(inv)[-1])))
    return out


def run():
    print('SHAFT kr N/um, spring kg',kr,md)
    for scale in d.speed_k:
        for tool in d.tools:
            model = fe(tool,scale)
            u,ka,_ = stat(model)
            freq = modes(model)
            print('scale, kg, kr, ka, rest Hz, BW Hz@15k, BW rpm, FW Hz@15k, FW rpm',
                  scale,tool[0],round(1/u[0],3),round(ka,3),*[np.round(x,3) for x in freq])
            if scale==1:
                radial = transfer(tool,1,static=True)
                roots = np.array([root(tool,1,s) for s in (0,-1,1)])
                diff = np.array([freq[0][0],freq[2]/60,freq[4]/60])/roots-1
                print('transfer kr, rest/BW/FW Hz, FE differences %',radial,roots,100*diff)
                assert abs(radial*u[0]-1)<1e-6 and max(abs(diff))<.002
    u,k,R = stat(fe(d.tools[0]),d.load,d.reach)
    print('if unlocked: face um, slope mrad, bearing reactions N',u,R)
    for db in d.variation:
        # Alter only the socket proxy, then restore it even on failure.
        original = d.socket
        try:
            d.socket = (original[0],(original[1][0],original[1][1]+db))
            u,k,_ = stat(fe(d.tools[0]))
            print('socket ID, radial/axial N/um',d.socket[-1][1],1/u[0],k)
        finally:
            d.socket = original


if __name__ == '__main__':
    run()
