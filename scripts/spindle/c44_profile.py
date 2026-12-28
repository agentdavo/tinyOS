# SPDX-License-Identifier: MIT OR Apache-2.0
"""4a.4 offsets along the original blank normal, micrometres. No geometry exports."""
import numpy as np
from c43_contact import out as source
out=source.parent/'4a4'
out.mkdir(exist_ok=True,parents=True)
base=(0.,44.,13.,0.,56.,24.,32.,.985)
def relief(profile,deg,v):
    # Smooth central flattening plus a C2 open-side roll-off and logarithmic end crown.
    bump,centre,sigma,drop,start,span,crown,shape=profile
    z=np.clip((deg-start)/span,0,1)
    return .001*(bump*np.exp(-.5*((deg-centre)/sigma)**2)+drop*z**3*(10-15*z+6*z*z)
                +crown*np.log1p(-shape*v*v)/np.log1p(-shape))
