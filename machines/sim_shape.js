// SPDX-License-Identifier: MIT OR Apache-2.0
// Stationary round edge, dimensions in mm. All coordinates here are local to
// one tooth space until the post rotates them onto the machine.
"use strict";
const SimShape = ((Gear) => {
  const rad = Math.PI/180, tau = 2*Math.PI, tool = 2.010, step = .080, width = 4;
  const stock=.020, roughFeed=3600, finishFeed=3000, lead=.55, bottom=-4.65;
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
    // Offset 20 µm into the gap on the rough contour. The second contour
    // removes this stock normal to both flanks, independently of point pitch.
    const add=(phase,fn,finish) => path.push({phase,end:fn(0),mid:fn(crown),finish});
    const count=Math.ceil((w.tip-w.root-stock)/step);
    for(let i=1;i<=count;i++)
      add("Slot",e=>({x:w.tip+tool-i*(w.tip-w.root-stock-e)/count,y:0}),false);
    const starts=[0];
    for(const finish of [false,true]){
      const pitch=finish?.090:step, leave=finish?0:stock;
      if(finish) {
        starts.push(path.length);
        add("Floor",e=>({x:w.root+tool+e,y:0}),true);
      }
      for(const sign of [1,-1]){
        starts.push(path.length);
        const phase=sign===1?"Left flank":"Right flank";
        const arc=e=>Math.atan2(corner(sign,e).y,corner(sign,e).x);
        const n=Math.ceil(Math.abs(arc(leave))*(w.root+tool+crown+leave)/pitch);
        for(let i=1;i<=n;i++) add("Root",extra=>{
          const e=extra+leave,a=arc(e)*i/n,r=w.root+tool+e;
          return {x:r*Math.cos(a),y:r*Math.sin(a)};
        },finish);
        const m=Math.ceil(Math.max(...[leave,crown+leave].map(e=>distance(corner(sign,e),flank(0,sign,e))))/pitch);
        for(let i=1;i<=m;i++) add("Base tangent",extra=>{
          const e=extra+leave,p=corner(sign,e),q=flank(0,sign,e);
          return {x:p.x+(q.x-p.x)*i/m,y:p.y+(q.y-p.y)*i/m};
        },finish);
        const limit=Math.sqrt((w.tip/w.rb)**2-1), d=tool+crown+leave;
        const length=w.rb*limit*limit/2+d*limit, parts=Math.ceil(length/pitch);
        for(let i=1;i<=parts;i++){
          const t=(Math.sqrt(d*d+2*w.rb*length*i/parts)-d)/w.rb;
          add(phase,e=>flank(t,sign,e+leave),finish);
        }
      }
    }
    const result={w,path,crown,count,starts,total:path.length*w.z,helix};
    cache.set(helix,result);
    return result;
  }
  function centre(p,h) {
    const u=1+2*h/width;
    // Extrapolate the first and last chords into air. At either face
    // the interpolated offset is exactly zero without an extra stop.
    const f=Math.abs(u)<=.625?1-.625*Math.abs(u):(1-Math.abs(u))*1.625;
    return {x:p.end.x+(p.mid.x-p.end.x)*f,y:p.end.y+(p.mid.y-p.end.y)*f};
  }

  // Distance along each inward edge normal to the first prior disc or
  // outside diameter. Both rough flanks matter on the finishing contour.
  function engagement(job,h,mc=.25,samples=720) {
    const {path,w}=job, da=tau/samples;
    const edge=Array.from({length:samples},(_,i)=>[Math.cos((i+.5)*da),Math.sin((i+.5)*da)]);
    const strokes=[], prior=[], R2=tool*tool;
    let peak=0, sum=0, area=0, maxStep=0, maxFinish=0, finishPeak=0;
    for(const q of path){
      const p=centre(q,h);
      // Any point in the disc is at most 'nearest' outside an old disc.
      // Cull distant circles before sampling. The first step starts at OD.
      const near=[];
      let nearest=w.tip+tool-Math.hypot(p.x,p.y);
      for(let i=prior.length-1;i>=0;i--){
        const x=prior[i].x-p.x,y=prior[i].y-p.y,d=x*x+y*y;
        if(d>4*R2) continue;
        nearest=Math.min(nearest,Math.sqrt(d));
        near.push({x,y,d});
      }
      prior.push(p);
      let force=0, chip=0;
      sample: for(const [nx,ny] of edge){
        const x=p.x+tool*nx,y=p.y+tool*ny, inside=w.tip*w.tip-x*x-y*y;
        if(inside<=0) continue;
        const v=x*nx+y*ny;
        let thick=v+Math.sqrt(v*v+inside);
        for(let i=0;i<near.length;i++){
          const c=near[i], dot=c.x*nx+c.y*ny, gap=c.d-2*tool*dot;
          if(gap<=0) continue sample;
          const proj=tool-dot;
          if(proj<=0 || gap>2*proj*Math.min(thick,nearest+.01)) continue;
          const disc=proj*proj-gap;
          if(disc>=0) thick=Math.min(thick,proj-Math.sqrt(disc));
        }
        if(thick>nearest+.01) throw Error("Unopened cutting path");
        maxStep=Math.max(maxStep,thick);
        if(q.finish) maxFinish=Math.max(maxFinish,thick);
        chip+=thick*(tool-thick/2)*da;
        force+=Math.pow(thick,1-mc)*tool*da;
      }
      strokes.push(force);
      area+=chip;sum+=force;peak=Math.max(peak,force);
      if(q.finish) finishPeak=Math.max(finishPeak,force);
    }
    return {strokes,peak,finishPeak,maxFinish,mean:sum/path.length,area,maxStep};
  }
  function loads(job,material) {
    if(!job.curve || job.curve.mc!==material.mc){
      const end=engagement(job,0,material.mc);
      const mid=job.helix?engagement(job,-2,material.mc):end;
      job.curve={end,mid,mc:material.mc};
    }
    const {end,mid}=job.curve;
    return {peak:material.kc*Math.max(end.peak,mid.peak),
      finishPeak:material.kc*Math.max(end.finishPeak,mid.finishPeak),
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
    const {w,path,helix}=job, clear=w.tip+tool+.55;
    const f=v=>Number(v.toFixed(5)), lines=[begin.trimEnd()];
    const spaces=selection || Array.from({length:w.z},(_,k)=>({k,indices:path.keys()}));
    for(const {k,indices} of spaces) {
      const phi=tau*k/w.z, co=Math.cos(phi), si=Math.sin(phi);
      function point({x,y},h) {
        const a=(helix?.04:0)*(1+2*h/width)*rad;
        const Y=x*si+y*co, Z=25+h;
        const xyz="X"+f(x*co-y*si)+" Y"+f(Y*Math.cos(a)+Z*Math.sin(a))+" Z"+f(Z*Math.cos(a)-Y*Math.sin(a)-25);
        return helix?xyz+" A"+f(a/rad)+" C"+f(h*w.twist/rad):xyz;
      }
      const escape={x:clear,y:0}, up="G0 "+point(escape,lead);
      lines.push("(Space "+(k+1)+")",up);
      for(const i of indices) {
        const p=path[i], at=h=>point(centre(p,h),h);
        const feed=p.finish?finishFeed:roughFeed;
        lines.push("G0 "+at(lead),"M85");
        if(helix){
          lines.push("G1 "+at(-.75)+" F"+feed,"G1 "+at(-2),"G1 "+at(-3.25));
          lines.push("G1 "+at(bottom));
        }else lines.push("G1 "+at(bottom)+" F"+feed);
        // Exit the 0.25 mm edge below the blank. The 1 mm neck goes to
        // centre first on wider offsets. Always lift clear of the OD.
        if(Math.abs(p.end.y)>.40) lines.push("G0 "+point({x:p.end.x,y:0},bottom));
        lines.push("G0 "+point(escape,bottom),up);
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
  // Milliseconds between feed blocks at quarter points of each branch.
  // scripts/shape_time.js uses the same indices. Count the last interval
  // separately since it can include a flank change or an 18 degree index.
  function seconds(job) {
    const sample=job.helix?[
      [486,554,598,636,654],[638,650,630,630,672],[638,650,630,630,672],
      [654],[638,650,630,632,672],[638,650,630,632,748]
    ]:[
      [370,436,480,520,536],[522,534,512,514,554],[522,532,512,514,554],
      [550],[534,546,524,526,568],[534,546,524,526,642]
    ];
    if(job.path.length!==(job.helix?554:552)) throw Error("Resample timing for this post");
    let space=0;
    for(let i=0;i<sample.length;i++){
      const n=(job.starts[i+1]||job.path.length)-job.starts[i];
      const t=sample[i];
      if(n===1){space+=t[0];continue;}
      for(let k=0;k<4;k++){
        const a=Math.round(k*(n-1)/4), b=Math.round((k+1)*(n-1)/4);
        const last=k===3&&i>0?t[k]:t[k+1];
        space+=(b-a)*t[k]+(b-a-1)*(last-t[k])/2;
      }
      space+=t[4];
    }
    const stop=(job.helix?2874:2734)-sample[0][0];
    return (36022+job.w.z*space-sample[5][4]+sample[5][3]+stop)/1000;
  }
  return {roughFeed,finishFeed,lead,bottom,stock,seconds,section,cut,plan,centre,post,loads,engagement,tool,step,width,marker};
})(typeof SimGear!=="undefined"?SimGear:require("./sim_gear.js"));
if(typeof module!=="undefined") module.exports=SimShape;
