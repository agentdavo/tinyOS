from study import *
data=json.loads((out/'study.json').read_text())
a=['<svg xmlns="http://www.w3.org/2000/svg" width="1610" height="895" viewBox="0 0 1610 895"><rect width="1610" height="895" fill="#f8f9f5"/>']
def emit(s): a.append(s)
dark='#173548';green='#00736e';gold='#b04a1c';blue='#435e77'
def text(x,y,value,size=18,colour=dark,bold=False,anchor="start"):
 weight=700 if bold else 400
 emit(f'<text x="{x}" y="{y}" fill="{colour}" font-family="Segoe UI, Arial, sans-serif" font-size="{size}" font-weight="{weight}" text-anchor="{anchor}">{value}</text>')
def line(x,y,X,Y,col,width=2,dash='none'):
 emit(f'<path d="M{x} {y}L{X} {Y}" fill="none" stroke="{col}" stroke-width="{width}" stroke-dasharray="{dash}"/>')
def circle(x,y,r,col,width,fill):
 emit(f'<circle cx="{x:.2f}" cy="{y:.2f}" r="{r:.2f}" stroke="{col}" stroke-width="{width}" fill="{fill}"/>')
def box(x,y,width,height,col):
 emit(f'<rect x="{x:.2f}" y="{y:.2f}" width="{width:.2f}" height="{height:.2f}" fill="{col}"/>')
def trace(c,r,width,col,dash='none'):
 pts=' '.join(f'{x:.2f},{y:.2f}' for x,y,_,_ in [c.point(c.total*i/520,r) for i in range(520)])
 emit(f'<polygon points="{pts}" fill="none" stroke="{col}" stroke-width="{width}" stroke-dasharray="{dash}"/>')
text(28,45,'C4 carousel    /    Rear depth and capacity',34,dark,True)
text(28,78,'Plan view in mm   ·   20-tooth sprockets   ·   10B-2 chain   ·   4 pitches per pocket   ·   Nose station X0 Y540   ·   Rearward ↓',20,blue)
line(28,99,1582,99,'#adbcc5')
for j,idx in enumerate([0,1,3,5]):
 c=variants[idx]; q=data[idx];g=q['guard_Y_if_shortened']
 xx=209+397*j
 text(xx,134,f'{c.k} sprockets   /   {c.n} pockets',22,dark,True,'middle')
 text(xx,161,f'{c.n-2} tools with Ø80   ·   {4*c.n} pitches',17,blue,False,'middle')
 emit(f'<g transform="translate({xx} 15) scale(.464)">')
 box(-378,700,756,580,'#edf1f0')
 for sign in [-1,1]:
  box(-391 if sign==-1 else 250,450,141,250,'#d2dbdf')
  box(-417 if sign==-1 else 329,617,88,123,'#abbac5')
  box(-322 if sign==-1 else 234,450,88,230,'#bfced4')
  line(sign*377,793,sign*377,g,green,5)
 line(-378,1280,378,1280,'#a56348',3,'12 9')
 line(-378,g,378,g,green,5)
 line(0,380,0,1280,'#9cb1bb',1.5,'12 8')
 path=' '.join(f'{x:.2f},{y:.2f}' for x,y,_,_ in [c.point(c.total*i/340,c.d) for i in range(340)])
 emit(f'<polygon points="{path}" fill="none" stroke="#cde7de" stroke-width="80.08" stroke-linejoin="round"/>')
 trace(c,c.d+40.04,1.8,green)
 trace(c,c.d,1.8,green,'5 5')
 for i,(x,y) in enumerate(c.C):
  for s in ([1] if i==0 else [-1,1]):
   circle(s*x,y,c.R-4,blue,3.8,'#dce5eb')
   circle(s*x,y,16,blue,3,'#f8f9f5')
 trace(c,c.R,8,dark)
 trace(c,c.R,2.5,'#edf0f2','7.94 7.94')
 for i in range(c.n):
  x,y,u,v=c.point(i*P)
  line(x,y,x-u*D,y-v*D,blue,11)
  circle(x,y,25,dark,2.8,'#ffffff')
  circle(x,y,15,blue,2,'#e1ecef')
 emit('<path d="M-192.04 388 A192.04 192.04 0 0 0 192.04 388" stroke="#b04a1c" stroke-width="3.5" stroke-dasharray="9 8" fill="none"/>')
 line(0,388,0,540,gold,16)
 circle(0,388,19,gold,5,'#f8f9f5')
 circle(0,540,40.04,gold,4,'#f8e1c9')
 circle(0,540,18,gold,4,'#ffffff')
 emit('</g>')
 text(xx,647,f'Guard Y{g}   ·   saves {1280-g} mm',20,green,True,'middle')
 text(xx,675,f'Swept width {q["swept_width"]:.1f}   ·   rear Y{q["swept_rear"]:.1f}',16,blue,False,'middle')
 text(xx,702,f'Shoulder wrap {q["wrap_deg"][1]:.0f}°   ·   {q["wrap_teeth"][1]:.2f} teeth',16,blue,False,'middle')
line(28,724,1582,724,'#adbcc5')
for x,col,t,dash in [(28,dark,'Chain pitch line','none'),(265,green,'Ø80.08 tool sweep','none'),(555,gold,'Arm and tool sweep','7 4'),(883,'#a56348','Existing guard Y1280','7 4'),(1220,green,'Proposed guard','none')]:
 line(x,752,x+40,752,col,4,dash)
 text(x+52,758,t,18)
text(28,801,'The second shoulder wheel on each side halves the wrap and uses more depth. Five wheels give the shorter loop envelope at each capacity.',19,dark,True)
text(28,836,'One Ø80 face mill requires two empty neighbours. The shaded sweep allows it to pass every station. Guard positions allow at least 6 mm inside the sheet.',17,blue)
text(28,866,'Nominal pitch-line study only. Wheel engagement, pin fits, drive sizing, tensioning and support redesign need separate checks.',17,blue)
emit('</svg>')
(out/'plan.svg').write_text(''.join(a),encoding='utf-8')
