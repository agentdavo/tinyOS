# SPDX-License-Identifier: MIT OR Apache-2.0
"""Owner-supplied Annex A guidance. Constant pull sensitivities, not a new spring design."""
from c32_stress import *
def run():
    for P in (10400,10973,11500,12500,13899,15000,16000):
        print('total, face 100% and trial 80%, then 80% with 4.40 Nm',
              P,*[round(face(m,eta*P),3) for m,eta in [(0,1),(0,.8),(4400,.8)]])
    for M in (0,35,4400):
        q=brentq(lambda x:face(M,x)-90,8000,15000)
        print('Nm, face force for 90%, required fraction at 10400, total if 80%',M*.001,q,q/10400,q/.8)
    print('hardness 42 HRC indentation scale GPa',412*9.80665/1000)
    d=cases();K=stiffness(d)
    T,r,z=fe('base')
    for P,extra in [(15000,0),(15000,20/3),(15000,15+20/3),(10400,15+20/3)]:
        F=P/6+K*extra
        S,i,j=bound(T,d,F)
        print('total, differential um, MPa, r z, peak J, peak N',P,extra,S,r[j],z[j],F.max(),(F*d[2]).max())
        a=d[:,(F*d[2]).argmax()]
        contact(max(F*d[2]),a[5],a[1],a[7],a[8],n=48)
if __name__=='__main__':run()
