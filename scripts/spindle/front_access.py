# SPDX-License-Identifier: MIT OR Apache-2.0
"""Stage-specific spanner and service envelope checks. Simple rigid tools, no torque capacity claim."""
from front_check import *
def run():
    parts=assembly('milling')
    byname={label:s for name,label,c,k,s in parts}
    # Before installation of the rear tie stop and drawbar. Approach through Ø28.
    tie=byname['tie_nut']
    for i in range(4):
        a=rot(cyl(1.05,70.8,135,10),i*90)
        for name in ('nose_PSC_OPEN','tie_nut','cam_M10x1','cartridge_spacer'):
            test('tie driver',name,a,byname[name])
    # Bearing nut driver through the rear cap.
    for i in range(6):
        a=rot(cyl(1.45,p.end+5.2,135,32),i*60)
        for name in ('nose_PSC_OPEN','nut_M56x1_5','rear_cap'):
            test('nut driver',name,a,byname[name])
    # Front button and turned rear stem as temporary assembly collet lands, tool absent.
    for tag,s in [('button chuck',tube(6.73,7.35,-20,11.4)),('rod chuck',tube(4.21,11,100,135))]:
        for name,label,colour,kind,q in parts:
            if colour=='tool':continue
            if overlap(bbox(s),bbox(q)):test(tag,label,s,q)
    for fil in ('front_snap','tie_stop','rear_snap'):
        z={'front_snap':39,'tie_stop':73.32,'rear_snap':92}[fil]
        for side in (-1,1):
            a=cyl(.50,z+.1,135,12.03,side*5.93)
            for name in ('nose_PSC_OPEN',fil,'cam_M10x1','cartridge_spacer'):
                test('snap reach',name,a,byname[name])
    print('tie 4, nut 6, collet approaches 2, clip tips 6, failures',len(fail))
    assert not fail
if __name__=='__main__':run()
