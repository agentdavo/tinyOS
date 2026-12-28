# SPDX-License-Identifier: MIT OR Apache-2.0
"""PSC 40. Keep 4a.5 inside the contact band. Integrate a limited second derivative beyond."""
import c45 as prior
from c45 import np, contact, batch, targets, guards
old=prior.out
out=old.parent/'4a6'
out.mkdir(exist_ok=True,parents=True)
p=np.loadtxt(old/'refined.txt')
v0=.962
ramp=.006
B,k=p[-2:]
b=B/(-np.log1p(-k)-k)
u=k*v0**2
z0=b*(-np.log1p(-u)-u)
s0=2*b*k*v0*u/(1-u)
h0=2*b*k*u*(3-u)/(1-u)**2
def twice(x):
    # Integral twice of smoothstep(0..1), continued with constant second derivative 1.
    t=x/ramp
    return np.where(t<1,ramp**2*(t**4/4-t**5/10),x*x/2-x*ramp/2+.15*ramp**2)
h1=(B-z0-s0*(1-v0)-.5*h0*(1-v0)**2)/twice(1-v0)+h0
def removal(v):
    x=np.maximum(abs(v)-v0,0.)
    u=k*v*v
    return np.where(abs(v)<=v0,b*(-np.log1p(-u)-u),z0+s0*x+.5*h0*x*x+(h1-h0)*twice(x))
def change(v):
    u=k*v*v
    return removal(v)-b*(-np.log1p(-u)-u)
def relief(profile,g,v):
    return prior.relief(profile[:8],g,v)+.001*change(v)
def bind():
    batch.out=out
    contact.profile=p
    batch.relief=contact.surface=relief
bind()
def matrix():
    import c44_population as pop,c44_stats as stats,c44_verify as verify
    pop.out=stats.out=out
    pop.chosen=p
    pop.population(threads=6)
    for own in (10,5):stats.stats(own)
    verify.verify(out)
if __name__=='__main__':matrix()
