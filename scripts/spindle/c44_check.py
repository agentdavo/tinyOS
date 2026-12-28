# SPDX-License-Identifier: MIT OR Apache-2.0
"""Compare two coupled implementations using the same FE reduction and cell count."""
from c44_population import chosen, out, np
from c44_run import fine
import c44_contact as cc
def check():
    cc.profile=chosen
    fe=cc.getfe(fine)
    results=[]
    for own in [10,5]:
        d=cc.data('fine' if own==10 else 'tight')
        native=np.load(out/f'all_21_20_{own}.npz')
        assert np.array_equal(native['rows'],np.column_stack([d['rows'],d['fr']]))
        assert np.array_equal(native['profile'],chosen)
        for i in [20743,18554,19301,22572,21416,6847,21215,16031,7508,29796]:
            j,state,h=cc.coupled(d,i,fe,21,20,own/1000)
            a=native['j'][i]
            peaks=[g.f.max()/g.area for g in j]
            p=[g.f@g.P for g in j]
            results.append([own,i,h[-1,0],h[-1,3],max(peaks),a[:,5].max(),max(abs(a[:,5]-peaks)),sum(p),a[:,0].sum(),max(abs(a[:,0]-p)),np.linalg.norm(state[-2:]-native['v'][i,-2:])*1000])
    np.savetxt(out/'compare.csv',results,delimiter=',',comments='',fmt='%.9g',header='spread,case,iterations,gap_mm,variable_MPa,batch_MPa,max_dMPa,variable_N,batch_N,max_dN,cam_diff_um')
    print('max differences',np.max(results,0)[[6,9,10]])
if __name__=='__main__':check()
