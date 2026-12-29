# SPDX-License-Identifier: MIT OR Apache-2.0
"""3a rotor study and tool-specific screening ceilings. No controller changes or machine release."""
import os
os.environ['OPENBLAS_NUM_THREADS']='1'
import csv
import numpy as np
import b_beam as beam
import shaft as s
import inputs as d
from front_step import dest
import front_data as p

def run():
    dest.mkdir(exist_ok=True,parents=True)
    # Front cartridge, smooth equivalent annuli incl. split-ring grooves. Prior rotor beyond the nut.
    beam.L.start=p.seat
    beam.L.end=p.end
    beam.L.front[:]=[p.seat+6.5+15*i for i in range(4)]
    s.rows[:4]=beam.L.front
    beam.new=[(20.4,46,25.2),(3.6,46,28),(5,76,28),(10,66,28),(3,66,31),(6.4,66,28),
              (24.92,60,28),(2,60,30),(16.68,60,28),(2,60,30),(12.4,60,28),
              (10,56,28),(164-p.recess,44,28.5),*beam.new[-2:]]
    tools=list(beam.inventory())
    pockets={(t['id'],t['ext']):i+1 for i,t in enumerate(p.b.stock) if t is not None}
    with beam.installed(1):
        # Uniform front insert allowance calculated from steel volumes of jaw/cage, hardware and cam.
        # Retain the legacy drawbar allowance aft, removing the first 116.4 mm to avoid double counting.
        s.bands[-1]=(116.4,336,d.extras[0]*(336-116.4)/336,d.extras[0]*(336-116.4)/336*7**2/2)
        s.bands.append((10.85,116.4,p.frontkg,p.frontkg*9**2))
        s.points=sorted(set(s.points+[10.85,116.4]))
        import b_rows as rows
        # Here the through bore is continuous across the group. Include each clip groove.
        p.b.L=73.32
        print('B/A basic life front/rear h',np.round(rows.life(1,0)))
        for approach in (0,-2):
            print('lift-off, weakest row under 1600 N, approach',approach,
                  [(rows.brentq(lambda F:rows.forces(1,F*u,approach)[1],0,8000),
                     min(rows.forces(1,1600*u,approach)[0])) for u in (1,-1)])
        for scale in d.speed_k:
            m=s.fe(d.tools[0],scale)
            u,ax,R=s.stat(m)
            print('scale K radial, axial, unloaded Hz, reference 0.9kg Hz',scale,1/u[0],ax,
                  beam.crossing(m[1:4],0)/30,beam.crossing(s.fe(d.tools[1],scale)[1:4],0)/30)
            if scale==1:
                print('reference radial and first BW1 transfer rpm',s.transfer(d.tools[1],scale,static=True),
                      s.root(d.tools[1],scale,-1)*60)
        base=s.fe(d.tools[0],1,5)
        soft=s.fe(d.tools[0],.7,5)
        cases=[]
        with (dest/'tool_limits.csv').open('w',encoding='utf8',newline='') as stream:
            w=csv.writer(stream)
            w.writerow('id tool extension_mm reach_mm pocket mass_proxy_kg CG_mm first_BW_1x_soft_rpm first_BW_2x_rpm first_BW_2x_soft_rpm review_2x preliminary_limit_rpm release'.split())
            for t in tools:
                i,name,kind,ext,L,tool=t[:6]
                row=[i,name,ext,L,pockets.get((i,ext),''),round(tool[0],4),round(tool[1],2)]
                if kind in ('mill','drill','skive'):
                    normal=beam.bending(base,t,4)
                    weak=beam.bending(soft,t,4,.5)
                    n1=2*beam.crossing(weak,-2)  # 1x uses M+J, while 2x uses M+J/2
                    n2=beam.crossing(normal)
                    n2w=beam.crossing(weak)
                    limit=min(p.rpm,int(.8*n1/100)*100)
                    warning=.8*n2w<limit
                    w.writerow(row+[round(n1),round(n2),round(n2w),'CHECK' if warning else '-',limit,'HOLD'])
                    cases.append((n2w,n1,i,ext,n2,limit,warning,L,tool[0]))
                else:
                    w.writerow(row+['','','','-',0,'stationary'])
        print('rotating, warning count, provisional limits',len(cases),sum(t[6] for t in cases),sorted({t[5] for t in cases}))
        print('2x soft, 1x soft, id, ext, 2x nominal, limit, review, length, kg')
        for row in (min(cases),min(cases,key=lambda t:t[1]),max(cases,key=lambda t:t[7]),max(cases,key=lambda t:t[8])):
            print(row)
if __name__=='__main__':run()
