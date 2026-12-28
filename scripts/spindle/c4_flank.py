# SPDX-License-Identifier: MIT OR Apache-2.0
"""Firm projection bound for equal flank spring rates with a per-flank residual cap."""
from c4_lock import *
def run():
    area,R=flank()
    P=np.eye(96)-H@np.linalg.solve(H.T@H,H.T)
    assert np.allclose(np.diag(P),90/96)
    M=2000*hypot(89.5,27)+98000
    D=2*M/R+(4000+54000/R)/sqrt(3)
    for bar in (98,100):
        lo=A*bar/10-drag-2000
        hi=A*bar/10+2000
        assert lo>D
        print('bar, N, N, M Nmm, D N, eccentricity mm',bar,lo,hi,M,D,M/lo)
        for K in (20,100,200,300):
            # q-q0 lies inside the ball centred on -K e/4 of radius K||e||/4.
            # Tangent coordinates after free rigid seating have length sqrt(90/96).
            b=(hi+D)/96
            pressure=2*(b+K/4*(5+1.5*sqrt(90)))/area
            weaker=2*(b+K/4*(5+1.5*sqrt(96)))/area
            print('K, residual cap pressure, raw cap pressure, required fraction at 650 MPa',K,pressure,weaker,pressure/650)
if __name__=='__main__':run()
