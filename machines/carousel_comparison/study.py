"""Nominal pitch-line sensitivity study. Run from root after:
node scripts/sim_rear_tools_test.js machines/carousel_comparison/tools.json
python machines/carousel_comparison/study.py
"""
from pathlib import Path
from math import *
import json
out=Path(__file__).parent
tools=json.loads((out/'tools.json').read_text())['tools']
p=15.875; P=4*p; D=144-32*p/(2*pi); rtool=40.04
# Geometry from scripts/mill_rear.py
outline=[(-71,-14),(-20,-28),(15,-28),(28,-15),(28,15),(15,28),(-20,28),(-71,14)]
def gap(a,b):
 best=-inf
 for pts in (a,b):
  for j,(x,y) in enumerate(pts):
   nx,ny=pts[j-1][1]-y,x-pts[j-1][0]
   pa=[nx*u+ny*v for u,v in a]
   pb=[nx*u+ny*v for u,v in b]
   best=max(best,(min(pb)-max(pa))/hypot(nx,ny),(min(pa)-max(pb))/hypot(nx,ny))
 return best
def reverse(z,turn):
 """Two sockets straddling a concave arc with the same straight length each side."""
 r=z*p/(2*pi); q=radians(turn/2)
 leg=P/2-r*q
 assert leg>0
 spacing=2*((r-D)*sin(q)+leg*cos(q))
 def plate(sign):
  # Both carriers point toward the same centre of curvature.
  u,v=-sign*sin(q),cos(q)
  return [(sign*spacing/2+i*u-j*v,i*v+j*u) for i,j in outline]
 return dict(teeth=z,turn_deg=turn,axis_mm=spacing,shoulders_mm=spacing-52,
             bracket_separating_axis_mm=gap(plate(-1),plate(1)))
class Layout:
 def __init__(self,n,k,W,z=20,a=50):
  self.n,self.k,self.W,self.z=n,k,W,z
  self.R=R=p*z/(2*pi)
  self.total=n*P
  self.d=d=R+D
  self.Y=540+d
  t=radians(a); q=radians((a+90)/2)
  L2=120 if k==7 else 0
  L1=(W-L2*cos(q))/cos(t); L3=(self.total-z*p)/2-W-L1-L2
  assert min(L1,L3)>R*2+14
  self.spans=[(L1,t)]+([(L2,q)] if L2 else [])+[(L3,pi/2),(W,pi)]
  self.C=[(0,self.Y)]
  self.turns=[]
  b=0
  for i,(s,a) in enumerate(self.spans):
   x,y=self.C[-1]
   self.turns.append((a-b)*(2 if i==0 else 1))
   b=a
   if a<pi:self.C.append((x+s*cos(a),y+s*sin(a)))
  self.rear=self.C[-1][1]+d
 def point(self,s,r=None):
  s=s%self.total
  if r is None:r=self.d
  if s>self.total/2:
   x,y,u,v=self.point(self.total-s,r)
   return -x,y,-u,v
  b=0
  for (x,y),(length,a) in zip(self.C,self.spans):
   arc=(a-b)*self.R
   if s<arc:
    angle=b+s/self.R
    u,v=sin(angle),-cos(angle)
    return x+r*u,y+r*v,u,v
   s-=arc
   if s<=length+1e-7:
    u,v=sin(a),-cos(a)
    return x+r*u-s*v,y+r*v+s*u,u,v
   s-=length
   b=a
  raise ValueError(s)
 def polygon(self,s):
  x,y,u,v=self.point(s)
  return [(x+i*u-j*v,y+i*v+j*u) for i,j in outline]
 def check(self):
  gaps={}
  def keep(k,val):gaps[k]=min(gaps.get(k,1e6),val)
  maxerr=0
  ribs=[self.point(i*P*2,self.d-52) for i in range(self.n//2)]
  for k in range(self.n*128):
   s=k*P/128;x,y,u,v=self.point(s)
   keep('brackets',gap(self.polygon(s),self.polygon(s+P)))
   keep('adjacent_axis',dist((x,y),self.point(s+P)[:2]))
   for j in range(2,self.n//2+1):
    keep('all_nonadjacent_axes',dist((x,y),self.point(s+j*P)[:2]))
   for sign in (-1,1):
    pin=(x-63.35*u-sign*p/2*v,y-63.35*v+sign*p/2*u)
    maxerr=max(maxerr,dist(pin,self.point(s+sign*p/2,self.R)[:2]))
   for a,b,h,l in ribs:
    r=max(0,abs((a-x)*h+(b-y)*l)-5)
    t=max(0,abs((a-x)*l-(b-y)*h)-9)
    keep('posts',hypot(r,t)-rtool)
   for key,X,Y in [('pad',250,700),('foot',234,680),('motor',329,740)]:
    keep(key,hypot(max(X-abs(x),0),max(y-Y,0))-rtool)
   keep('sides',376-abs(x)-rtool)
   keep('rear_shutter',y-493-rtool)
  x,y=self.point(P)[:2]
  # Bounding full-radius cylindrical swing against nearest unselected parked cutter.
  gaps['swing_2x80']=hypot(x,y-388)-152-2*rtool
  gaps['swing_80_and_turn']=hypot(x,y-388)-152-rtool-29.79
  gaps['runway']=46-rtool
  gaps['front_open']=hypot(196,51)-152-rtool
  gaps['rear_open']=hypot(180,94)-152-rtool
  gaps['guide_fit']=.51-maxerr
  gaps['adjacent_inventory']=gaps['adjacent_axis']-max(a['radius']+b['radius'] for a,b in zip(tools,tools[1:]+tools[:1]) if a and b)
  gaps['sprocket_pitch_circles']=min(s for s,a in self.spans[:-1])-2*self.R
  gaps['nonadjacent_tool_gap']=gaps['all_nonadjacent_axes']-2*rtool
  # The single face mill has both neighbours empty and is never stored
  # beside the exchange socket during selection of another loaded position.
  assert min(v for k,v in gaps.items() if k!="swing_2x80")>0,gaps
  return dict(sockets=self.n,sprockets=self.k,teeth=self.z,pitches=self.n*4,pitch_length=self.total,
   centres=self.C,straight_lengths_right_half=[s for s,a in self.spans],wrap_deg=[degrees(a) for a in self.turns],
   wrap_teeth=[self.z*a/(2*pi) for a in self.turns],rear_axis=self.rear,
   swept_rear=self.rear+rtool,swept_width=2*(self.W+self.d+rtool),guard_Y_if_shortened=ceil((self.rear+rtool+8)/5)*5,
   samples=self.n*128,gaps_mm=gaps,pin_mismatch=maxerr)
variants=[Layout(*v) for v in [(28,7,214),(28,5,215),(26,7,192),(26,5,212),(24,7,167),(24,5,189)]]
if __name__=='__main__':
 result=[v.check() for v in variants]
 (out/'study.json').write_text(json.dumps(result,indent=2))
 (out/'reverse.json').write_text(json.dumps([reverse(z,t) for z in (20,32) for t in (3,5,6,10,20,40)],indent=2))
 for q in result: print(q['sockets'],q['sprockets'],q['guard_Y_if_shortened'],q['gaps_mm'])
