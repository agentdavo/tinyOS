# SPDX-License-Identifier: MIT OR Apache-2.0
from c4_cad import *
import front_check as ck
def run():
    ck.assembly=assembly4
    ck.states=('rig','milling','released','locked','empty')
    ck.fail.clear()
    ck.check()
    assert not ck.fail,ck.fail
if __name__=='__main__':run()
