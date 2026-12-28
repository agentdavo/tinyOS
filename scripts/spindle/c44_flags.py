# SPDX-License-Identifier: MIT OR Apache-2.0
"""Second resolution on bounded working rows flagged for pressure or edge on the first."""
from c44_population import chosen,Sweep,out,np
from c44_wide import wide
def flags():
    model=Sweep(27,32,threads=5)
    for folder,profile in ((out/'wide',wide),(out,chosen)):
        for own in (10,5):
            a=np.loadtxt(folder/f'cases{own}.csv',delimiter=',',skiprows=1)
            ids=np.where((a[:,2]>0)&(a[:,3]<=.1)&(a[:,5]>=.95)&((a[:,7]>2770)|(a[:,8:11].max(1)>0)))[0]
            v,j=model.run([profile],ids,own)
            r=j[0,:,:,5:9].max(1)
            z=np.column_stack([ids,v[0,:,0],a[ids,7:11],r])
            np.savetxt(folder/f'flags{own}.csv',z,delimiter=',',header='case,iterations,peak1,upper1,lower1,side1,peak2,upper2,lower2,side2',comments='',fmt='%.9g')
            print(folder.name,own,len(z),sum(z[:,1]<=0),sum(r[:,0]>2770),(r[:,1:]>0).sum(0),r[:,0].max(),ids[r[:,0].argmax()],flush=True)
if __name__=='__main__':flags()
