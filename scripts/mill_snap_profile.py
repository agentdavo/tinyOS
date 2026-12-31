# SPDX-License-Identifier: MIT OR Apache-2.0
"""Planar spring detail in the transverse rib. X outward, Z up, mm."""
import math

def arc(x,z,r,a,b,n):
    return [(x+r*math.cos(math.radians(a+(b-a)*i/n)),
             z+r*math.sin(math.radians(a+(b-a)*i/n))) for i in range(1,n+1)]

def finger(n=12):
    # Walk the perimeter from the lower shoulder to the upper one.
    # An 8 mm wide flexure joins two 10 mm wide open-ended slots.
    return ([(0,-14),(-62,-14)] + arc(-62,30,44,-90,-180,n)
            +[(-106,144)] + arc(-101,144,5,180,0,2*n)
            +[(-96,30)] + arc(-62,30,34,180,270,n)
            +[(14,-4),(14,-6),(17,-6),(26,-3),(26,3),(25,4),(-62,4)]
            +arc(-62,30,26,270,180,n)+[(-88,144)]
            +arc(-83,144,5,180,0,2*n)+[(-78,30)]
            +arc(-62,30,16,180,270,n)+[(0,14)])

def coupon(n=12):
    return [(-118.6,-40),(0,-40)]+finger(n)+[(0,177),(-118.6,177)]
