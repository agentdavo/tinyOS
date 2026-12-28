# SPDX-License-Identifier: MIT OR Apache-2.0
"""Second finalist, chosen against the expanded set after the first full sweep."""
from c44_profile import out,np
wide=(4.,39.,18.,8.,60.,25.,32.,.94)
def sweep():
    import c44_population as pop,c44_stats as stats,c44_check as check,c44_edges as edges
    folder=out/'wide'
    folder.mkdir(exist_ok=True)
    pop.out=stats.out=check.out=edges.out=folder
    pop.chosen=check.chosen=edges.chosen=wide
    pop.population(threads=8)
    for own in (10,5):stats.stats(own)
    check.check()
    edges.edges()
def full():
    from c44_detail import detail,direct
    detail('wide',wide,direct.Full(.52),[18554,20743,22572,21416],36,88)
if __name__=='__main__':sweep()
