// SPDX-License-Identifier: MIT OR Apache-2.0
// Stationary round edge, dimensions in mm. All coordinates here are local to
// one tooth space until the post rotates them onto the machine.
"use strict";
const SimShape = ((Gear) => {
  const rad = Math.PI/180, tau = 2*Math.PI, tool = 2.010, step = .020, width = 4;
  const cache = new Map();
  const distance = (p,q) => Math.hypot(p.x-q.x,p.y-q.y);
  function plan(helix) {
    if (cache.has(helix)) return cache.get(helix);
    const w=Gear.gear({teeth:20,module:4,helix:helix?6*rad:0});
    const crown=helix?.008:0, path=[];
    // Offset the flank inward by the button radius along the local normal.
    // t is the involute roll parameter. Its tangent turns by t radians.
    function flank(t,sign,extra) {
      const a=w.half(w.rb)+t-Math.atan(t), b=a+Math.atan(t);
      const r=w.rb*Math.hypot(1,t), d=tool+extra;
      return {x:r*Math.cos(a)+d*Math.sin(b),y:sign*(r*Math.sin(a)-d*Math.cos(b))};
    }
    function corner(sign,e) {
      const p=flank(0,sign,e), r=w.root+tool+e;
      // Intersection of the radial base-circle tangent and the offset root.
      const a=w.half(w.rb), u=p.x*Math.cos(a)+sign*p.y*Math.sin(a);
      const length=u-Math.sqrt(r*r-(tool+e)**2);
      return {x:p.x-length*Math.cos(a),y:p.y-sign*length*Math.sin(a)};
    }
    // Each point holds positions at the ends and middle of the face.
    const add=(phase,fn) => path.push({phase,end:fn(0),mid:fn(crown)});
    const count=Math.round((w.tip-w.root)/step);
    for (let i=1;i<=count;i++) add("Slot",e=>({x:w.tip+tool-i*(step-e/count),y:0}));
    for (const sign of [1,-1]) {
      const phase=sign===1?"Left flank":"Right flank";
      const arc=e=>Math.atan2(corner(sign,e).y,corner(sign,e).x);
      const n=Math.ceil(Math.abs(arc(0))*(w.root+tool+crown)/step);
      for (let i=1;i<=n;i++) add("Root",e=>{
        const a=arc(e)*i/n, r=w.root+tool+e;
        return {x:r*Math.cos(a),y:r*Math.sin(a)};
      });
      const m=Math.ceil(Math.max(...[0,crown].map(e=>distance(corner(sign,e),flank(0,sign,e))))/step);
      for (let i=1;i<=m;i++) add("Base tangent",e=>{
        const p=corner(sign,e),q=flank(0,sign,e);
        return {x:p.x+(q.x-p.x)*i/m,y:p.y+(q.y-p.y)*i/m};
      });
      // Arc length along the offset involute is rb*t²/2 + d*t.
      const limit=Math.sqrt((w.tip/w.rb)**2-1), d=tool+crown;
      const length=w.rb*limit*limit/2+d*limit, parts=Math.ceil(length/step);
      for(let i=1;i<=parts;i++) {
        const t=(Math.sqrt(d*d+2*w.rb*length*i/parts)-d)/w.rb;
        add(phase,e=>flank(t,sign,e));
      }
    }
    const result={w,path,crown,count,total:path.length*w.z,helix};
    cache.set(helix,result);
    return result;
  }
  function centre(p,h) {
    const u=Math.max(-1,Math.min(1,1+2*h/width)), f=1-u*u;
    return {x:p.end.x+(p.mid.x-p.end.x)*f,y:p.end.y+(p.mid.y-p.end.y)*f};
  }

  // Kienzle integration across the active edge. The preceding cut overlaps
  // this one by all but <=20 um. Intersect the inward normal with that disc,
  // clip away the OD and the previously opened centre slot on the two sides.
  function engagement(job, h, mc=.25, samples=720) {
    const {path,w,count}=job, da=tau/samples;
    const edge=Array.from({length:samples},(_,i)=>[Math.cos((i+.5)*da),Math.sin((i+.5)*da)]);
    const strokes=[], floor=centre(path[count-1],h).x;
    let prev={x:w.tip+tool,y:0}, peak=0, sum=0, area=0, maxStep=0;
    for(let i=0;i<path.length;i++){
      if(i===(path.length+count)/2) prev=centre(path[count-1],h);
      const p=centre(path[i],h), dx=p.x-prev.x, dy=p.y-prev.y, dd=dx*dx+dy*dy;
      maxStep=Math.max(maxStep,Math.sqrt(dd));
      let force=0, chip=0;
      for(const [nx,ny] of edge) {
        const x=p.x+tool*nx, y=p.y+tool*ny;
        if(x*x+y*y>w.tip*w.tip) continue;
        const v=dx*nx+dy*ny;
        let thick=v+tool-Math.sqrt(tool*tool-dd+v*v);
        if(thick<=0) continue;
        const inside=w.tip*w.tip-x*x-y*y;
        if(inside<2*w.tip*thick) {
          const proj=x*nx+y*ny;
          thick=Math.min(thick,proj+Math.sqrt(proj*proj+inside));
        }
        if(i>=count){
          const gap=Math.hypot(Math.min(0,x-floor),y);
          if(gap<=tool) continue;
          if(gap<tool+thick){
            const cx=Math.min(0,x-floor);
            const proj=cx*nx+y*ny, disc=proj*proj-(gap*gap-tool*tool);
            if(proj>0 && disc>=0) thick=Math.min(thick,proj-Math.sqrt(disc));
          }
        }
        chip+=thick*(tool-thick/2)*da;
        force+=Math.pow(thick,1-mc)*tool*da;
      }
      strokes.push(force);
      area+=chip; sum+=force; peak=Math.max(peak,force); prev=p;
    }
    return {strokes,peak,mean:sum/path.length,area,maxStep};
  }
  function loads(job,material) {
    if(!job.curve || job.curve.mc!==material.mc){
      const end=engagement(job,0,material.mc);
      const mid=job.helix?engagement(job,-2,material.mc):end;
      job.curve={end,mid,mc:material.mc};
    }
    const {end,mid}=job.curve;
    return {peak:material.kc*Math.max(end.peak,mid.peak),
      mean:material.kc*(end.mean+2*mid.mean)/3,
      volume:job.w.z*width*(end.area+2*mid.area)/3,
      stroke:i=>material.kc*Math.max(end.strokes[i],mid.strokes[i])};
  }

  // Normal, top-centred G54. A pivots 25 mm below the work. The controller's
  // positive A and C angles rotate the part in the negative direction.
  const marker="(INSERT FULL XY STROKES HERE)";
  function post(job,template,selection) {
    const [begin,end]=template.replace(/\r/g,"").replace("M30 (UNEXPANDED TEMPLATE)\n","").split(marker);
    if(!end || !begin.includes("M85 P1")) throw Error("Missing shaping setup");
    const {w,path,helix}=job, clear=w.tip+tool+2;
    const f=v=>Number(v.toFixed(5)), lines=[begin.trimEnd()];
    const spaces=selection || Array.from({length:w.z},(_,k)=>({k,indices:path.keys()}));
    for(const {k,indices} of spaces) {
      const phi=tau*k/w.z, co=Math.cos(phi), si=Math.sin(phi);
      function point({x,y},h) {
        const a=(helix?.04:0)*Math.max(-1,Math.min(1,1+2*h/width))*rad;
        const Y=x*si+y*co, Z=25+h;
        const xyz="X"+f(x*co-y*si)+" Y"+f(Y*Math.cos(a)+Z*Math.sin(a))+" Z"+f(Z*Math.cos(a)-Y*Math.sin(a)-25);
        return helix?xyz+" A"+f(a/rad)+" C"+f(h*w.twist/rad):xyz;
      }
      const escape={x:clear,y:0}, up="G0 "+point(escape,1), out="G1 "+point(escape,-5)+" F900";
      lines.push("(Space "+(k+1)+")",up);
      for(const i of indices) {
        const p=path[i], at=h=>point(centre(p,h),h);
        lines.push("G0 "+at(1),"M85","G1 "+at(0)+" F360");
        const segments=helix?8:1;
        for(let j=1;j<=segments;j++) lines.push("G1 "+at(-width*j/segments));
        lines.push("G1 "+at(-5));
        // The button has fully exited. Return the relieved neck through
        // the opened centre slot before lifting outside the blank.
        if(p.end.y!==0) lines.push("G1 "+point({x:p.end.x,y:0},-5)+" F900");
        lines.push(out,up);
      }
    }
    lines.push(end.trimStart());
    return lines.join("\n");
  }
  // Each radial sample stores both sides of the opened space. The central
  // plunge comes first, so each further disc intersects the existing void.
  function section(job,n=180) {
    return {lo:new Float64Array(n+1),hi:new Float64Array(n+1),
      floor:job.w.tip, tip:job.w.tip, dr:(job.w.tip-job.w.root)/n,n};
  }
  function cut(s,p) {
    const R=Math.hypot(p.x,p.y), phi=Math.atan2(p.y,p.x);
    s.floor=Math.min(s.floor,R-tool);
    let area=0;
    const from=Math.max(0,Math.ceil((s.tip-R-tool)/s.dr));
    const last=Math.min(s.n,Math.floor((s.tip-R+tool)/s.dr));
    for(let i=from;i<=last;i++){
      const r=s.tip-i*s.dr;
      const a=Math.acos(Math.min(1,(R*R+r*r-tool*tool)/(2*R*r)));
      const low=Math.min(s.lo[i],phi-a), high=Math.max(s.hi[i],phi+a);
      area+=(high-low-s.hi[i]+s.lo[i])*r*s.dr*(i===0||i===s.n?.5:1);
      s.hi[i]=high; s.lo[i]=low;
    }
    return area;
  }
  // Milliseconds between first feed blocks, sampled by scripts/shape_time.js
  // on the simulated controller. Interpolate each branch separately. Index
  // and opposite-side changes have different approaches from ordinary cuts.
  function seconds(job) {
    const ix=[0,56,112,168,224,280,336,392,449,450,468,490,540,590,640,690,740,790,840,890,909];
    const t=job.helix
      ? [1456,1548,1632,1716,1800,1884,1968,2048,2128,2136,2160,2128,2064,2012,1964,1924,1888,1860,1836,1820,1820]
      : [1384,1472,1560,1644,1728,1812,1892,1976,2056,2064,2088,2052,1988,1936,1892,1852,1816,1784,1760,1748,1748];
    if(job.path.length!==1370) throw Error("Resample controller timing for this post");
    let space=0;
    for(let i=0,k=1;i<909;i++){
      while(i>ix[k]) k++;
      const u=(i-ix[k-1])/(ix[k]-ix[k-1]);
      space+=(t[k-1]+u*(t[k]-t[k-1]))*(i<450?1:2);
    }
    const change=job.helix?1880:1804, index=job.helix?1976:1900;
    const stop=(job.helix?3836:3740)-t[0];
    return (36048+job.w.z*(space+change)+(job.w.z-1)*index+t.at(-1)+stop)/1000;
  }
  return {seconds,section,cut,plan,centre,post,loads,engagement,tool,step,width,marker};
})(typeof SimGear!=="undefined"?SimGear:require("./sim_gear.js"));
if(typeof module!=="undefined") module.exports=SimShape;
