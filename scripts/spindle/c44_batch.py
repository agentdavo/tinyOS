# SPDX-License-Identifier: MIT OR Apache-2.0
"""Small-cell coupled population solver. Same unknowns as c44_contact, condensed in native code."""
from c44_contact import *
from c44_profile import relief
from c44_run import fine
import ctypes,subprocess,time
here=Path(__file__).resolve().parent
class Sweep:
    def __init__(self,n=18,m=14,threads=12):
        dll=out/f'coupled_{n}_{m}.dll'
        src=here/'c44_batch.cpp'
        if not dll.exists() or dll.stat().st_mtime<src.stat().st_mtime:
            subprocess.run(['g++','-std=c++17','-O3','-march=native','-fno-math-errno','-ffp-contract=fast','-fopenmp','-static','-shared',f'-DMERID={n}',f'-DSIDE={m}',str(src),'-o',str(dll)],check=True)
        self.lib=ctypes.CDLL(str(dll))
        self.lib.batch.restype=None
        self.threads=threads
        self.d=data('fine')
        d=self.d
        self.rows=np.column_stack([d['rows'],d['fr']])
        b=np.deg2rad(d['b']);F=d['F']
        self.seeds=np.stack([b,d['fx']-.83*np.cos(b)-jx,d['fz']-.83*np.sin(b)-jz,
                         -F[:,:,2]+12-114.15*d['rows'][:,1,None]-F[:,:,0],d['P']-F[:,:,1]],axis=2)
        fe=getfe(fine)
        g=Jaw(d,20743,0,fe,n,m,.010)
        A=sp.block_diag([g.S,g.S,sp.eye(4)],format='csr')
        self.D=np.ascontiguousarray(A@(A@fe['D']).T)
        # Constant reference width near 50 deg. Detailed grid uses individual local widths.
        rr=jx+.83*np.cos(np.deg2rad(50))
        dv=2*rr*np.arcsin(width(rr)/(2*rr))/m
        self.K=np.ascontiguousarray(kernel(n,m,g.du,dv)[n:,m:])
        ga=np.repeat(g.g,m);self.deg=np.rad2deg(ga)
        rb=jx+.83*np.cos(ga)
        self.v=2*rb*np.sin(g.az)/width(rb)
        self.grid=np.column_stack([rb,jz+.83*np.sin(ga),g.az,np.cos(ga),np.sin(ga),np.full(n*m,g.du*dv)])
    def run(self,profiles,ids,own=10):
        seq=np.tile(ids,len(profiles))
        which=np.repeat(np.arange(len(profiles),dtype=np.int32),len(ids))
        profiles=np.stack([relief(pr,self.deg,self.v) for pr in profiles])
        result=np.full((len(seq),102),np.nan)
        args=[self.D,self.grid,self.K,self.rows[seq],self.seeds[seq],profiles,which]
        assert all(x.flags.c_contiguous for x in args)
        self.lib.batch(len(seq),self.threads,*[ctypes.c_void_p(x.ctypes.data) for x in args],
                       ctypes.c_double(own*.001),ctypes.c_void_p(result.ctypes.data))
        return result[:,:6].reshape(len(profiles),len(ids),6),result[:,6:].reshape(len(profiles),len(ids),6,16)
if __name__=='__main__':
    test=Sweep()
    ids=[20743,18554,19301,15780,21606]
    p,j=test.run([base,(1,44,11,6,60,22,26,.985)],ids)
    print(p,np.round(j[:,:,:,[0,5,6]].max(2),2))
    st=time.perf_counter()
    v,z=test.run([base],np.arange(0,38894,40))
    print(time.perf_counter()-st,'s',np.unique(v[:,:,0],return_counts=True),flush=True)
