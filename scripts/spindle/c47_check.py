# SPDX-License-Identifier: MIT OR Apache-2.0
"""Cross-check phase, exact case lists, active edges, and output tables."""
from c47_direct import collect,out,np
from c47 import orig,targets
import csv
from c47_phase import period
def read(name):
    with (out/name).open(newline='') as file:return list(csv.DictReader(file))
def save(name,rows):
    with (out/name).open('w',newline='') as f:
        w=csv.DictWriter(f,fieldnames=list(rows[0]))
        w.writeheader();w.writerows(rows)
def check():
    collect()
    direct=read('direct.csv')
    expected=set()
    for own in (10,5):
        a=np.loadtxt(out/'wave39.8863636364'/f'flags{own}.csv',delimiter=',',skiprows=1)
        expected.update((int(i),own) for i in a[(a[:,8]>2770)|(a[:,9:12].max(1)>0),0])
    assert expected=={(int(r['case']),int(r['spread'])) for r in direct if r['source']=='shift'}
    assert len(direct)==18+len(expected)
    assert all(float(r['direct_nm'])<1.6 and float(r['force_N'])<.05 and float(r['torque_Nmm'])<1 for r in direct)
    rows=[]
    prior=np.loadtxt(orig.out/'index.csv',delimiter=',',skiprows=1,dtype=int)
    for tag in ['nominal','wave31.7045454545','wave39.8863636364']:
        for own in (10,5):
            r=np.load(out/tag/f'all_21_20_{own}.npz')
            assert np.array_equal(r['rows'],np.load(orig.out/f'all_21_20_{own}.npz')['rows'])
            assert np.min(r['v'][:,0])>0 and len(r['rows'])==38894
            a=np.loadtxt(out/tag/f'cases{own}.csv',delimiter=',',skiprows=1)
            b=np.loadtxt(out/tag/f'flags{own}.csv',delimiter=',',skiprows=1)
            bound=a[:,2]==1
            op=(a[:,3]<=.100001)&(a[:,5]>=.95)
            flag=(a[:,7]>2770)|(a[:,8:11].max(1)>0)
            assert set(np.where(bound&op&flag)[0])==set(b[b[:,2]==1,0].astype(int))
            assert set(prior[prior[:,0]==own,1])==set(b[b[:,3]==1,0].astype(int))
            assert b[:,1].min()>0
            for kind,mask in [('full',op),('bounded',op&bound),('challenge',(a[:,3]>.100001)&(a[:,5]>=.95)),('10% down',(a[:,3]<=.100001)&(a[:,5]<.95))]:
                c=a[mask]
                rows.append(dict(tag=tag,spread=own,scope=kind,n=len(c),peak=np.max(c[:,7]),
                    case=int(c[c[:,7].argmax(),0]),over=sum(c[:,7]>2770),upper=sum(c[:,8]>0),
                    lower=sum(c[:,9]>0),side=sum(c[:,10]>0),pmin=np.min(c[:,6]),low=sum(c[:,6]<12400),
                    face=np.nanmin(c[:,13]),cam=np.max(c[:,12])))
            rows.append(dict(tag=tag,spread=own,scope='27x32 rechecks',n=len(b),peak=np.max(b[:,8]),
                case=int(b[b[:,8].argmax(),0]),over=sum(b[:,8]>2770),upper=sum(b[:,9]>0),
                lower=sum(b[:,10]>0),side=sum(b[:,11]>0),pmin='',low='',face='',cam=''))
    save('matrix.csv',rows)
    for r in direct:print(r['case'],r['source'],*[round(float(r[k]),3) for k in 'peak edge_N open_um side_um pull'.split()])
    print('residual maxima',*[max(float(r[k]) for r in direct) for k in 'force_N torque_Nmm direct_nm'.split()])
if __name__=='__main__':check()
