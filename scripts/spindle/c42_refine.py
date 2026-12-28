# SPDX-License-Identifier: MIT OR Apache-2.0
from c42_contact import *
with open(out/'refine.csv','w') as f:
    print('own,row,jaw,crown_um,n,peak,area,upper,lower,side,extent,offset,res_nm,gapUpper,gapLower',file=f)
    for err,name in [(10,'fine'),(5,'tight')]:
        d=dict(np.load(out/(name+'.npz')))
        for i,j in [(19301,0),(20743,2),(15780,4),(18554,1),(7642,2),(11847,5),(21606,4)]:
            for c,n in [(32,48),(32,72)]:
                print(err,i,j+1,c,n,*patch(d,i,j,c=c*.001,n=n),sep=',',file=f,flush=True)
