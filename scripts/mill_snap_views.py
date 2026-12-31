# SPDX-License-Identifier: MIT OR Apache-2.0
"""Offline viewers and checks for snap rib, entrance hardware and measured window fit."""
from pathlib import Path
import numpy as np
import csv,json
from mill_snap_profile import finger,coupon
from mill_snap_pack import OUT
import mill_plates as p

def installation():
    html=Path(__file__).with_name('mill_snap_install.html').read_text(encoding='utf8')
    for n in ['three.min.js','OrbitControls.js']:
        html=html.replace('/*'+n+'*/',(Path('machines/vendor')/n).read_text(encoding='utf8').replace('</script>',r'<\/script>'))
    (OUT/'Install.html').write_text(html.replace('/*DATA*/',(OUT/'install.json').read_text()),encoding='utf8')

def spring():
    with (OUT/'spring.csv').open('w',newline='') as f:
        w=csv.writer(f)
        w.writerow(['XY pitch','through pitch','full voxels','load N','tip X','root max MPa','bend max MPa','total peak MPa'])
        for pitch in [2.,1.,.8]:
            m=np.load(OUT/f'flex-{pitch}.npz')
            c,v=m['cent'],m['vm']
            w.writerow([pitch,m['size'][2],len(c)*2,float(m['force']),float(m['tip']),
                     v[(c[:,1]>110)&(c[:,1]<161)].max(),v[(c[:,1]<50)&(c[:,0]<-50)].max(),v.max()])
    # Show the maximum stress through thickness at each planar cell.
    n=round(6.35/m['size'][2])
    cols=np.column_stack((c[::n,:2],v.reshape(-1,n).max(1)))
    html=Path(__file__).with_name('mill_snap_spring.html').read_text(encoding='utf8')
    (OUT/'Spring.html').write_text(html.replace('/*MAP*/',json.dumps(cols.round(3).tolist())).replace(
        '/*PATH*/',json.dumps([(max(x,-112.25),z) for x,z in coupon()])),encoding='utf8')
    # Slot thickness at full recovery and clearance to upper edge. Stack values
    # are test scenarios for cut/position error, not vendor guarantees.
    with (OUT/'fit.csv').open('w',newline='') as f:
        w=csv.writer(f)
        w.writerow(['wall mm','rib mm','relative Z mm','flex mm','side clearance each','back clearance','upper reserve','normal N linear','peak MPa linear'])
        for t in [12.192,12.7,13.208]:
            for rib in [12.192,13.208]:
                for dz in [-.5,0,.5]:
                    d=1-dz
                    assert min(14.5-rib,14-t,10-4-d*1.2-dz,d)>0
                    w.writerow([t,rib,dz,d,(14.5-rib)/2,14-t,6-1.2*d-dz,float(m['force'])*d,v.max()*d])
    # 1:1 coupon. Same 12.7 stock and shoulder datum as the base.
    import mill_base_pack as pack
    shop=p.Shop()
    # Match the 112.25 wide plate, with a 6.25 mm ligament at the inner edge.
    outline=[(-112.25,-40),(0,-40)]+finger(8)+[(0,177),(-112.25,177)]
    shop.plate('trial','Spring coupon',12.7,'y',-6.35,outline)
    shop.plate('trial','Receiver',12.7,'x',0,[(-48,-40),(48,-40),(48,177),(-48,177)],
               windows=[[(-7.25,-5),(7.25,-5),(7.25,10),(-7.25,10)]])
    for i,q in enumerate(shop.pieces):
        q.slots=q.windows
        pack.dxf(q,791+i,OUT,(-58,83,12) if not i else (-19,83,12))
    assert (shop.pieces[0].solid*shop.pieces[1].solid).mass<.001
if __name__=='__main__':
    installation()
    spring()
