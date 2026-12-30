// SPDX-License-Identifier: MIT OR Apache-2.0
"use strict";
// SI time, N, mm and tonnes, response in microns. A mode is mass-normalised.
// shape = static + sum(phi * participation/w² * (dynamic factor - 1)).
const Assembly = (()=>{
  const defaultLoss={steel:.002,fill:.012,joints:.03,feet:0};
  function material(tag){
    if(tag==="upper"||tag==="lower")return "fill";
    if(tag==="feet")return "feet";
    if(/slides|journals|bearing|Spindle joint/.test(tag))return "joints";
    return "steel";
  }
  function model(row,axis,shaft,loss=defaultLoss){
    const modes=row.modes.map(({hz,p,energy},index)=>{
      const z=Object.entries(energy).reduce((s,[key,fraction])=>{
        const ratio=key==="zmotor"?.01:key==="spindle"||key==="table"?.75*loss.steel:loss[material(key)];
        return s+ratio*fraction;
      },0);
      const omega=2*Math.PI*hz, scale=p[axis]/(omega*omega);
      return {index,hz,p,z,energy,scale,peak:1e6*scale*p[axis]/(2*z),decay:Math.log(10)/(omega*z)};
    });
    const limit=Math.floor(.8*modes.at(-1).hz);
    const extra=1/(axis===2?shaft.along:shaft.side);
    function at(f){
      const re=row.static.map((r,j)=>r[axis]+(j===axis?extra:0)),im=[0,0,0];
      for(const m of modes){
        const q=f/m.hz,a=1-q*q,b=2*m.z*q,d=a*a+b*b;
        for(let j=0;j<3;j++){
          const c=1000*m.p[j]*m.scale;
          re[j]+=c*(a/d-1);im[j]-=c*b/d;
        }
      }
      return {f,re,im,value:1000*Math.hypot(re[axis],im[axis]),phase:Math.atan2(im[axis],re[axis])*180/Math.PI};
    }
    function sweep(end=limit){
      const points=Array.from({length:801},(_,i)=>at(end*i/800));
      for(const m of modes)if(m.hz<=end*1.1)for(let j=-30;j<=30;j++){
        const f=m.hz*(1+j*m.z/6);
        if(f>=0&&f<=end)points.push(at(f));
      }
      points.sort((a,b)=>a.f-b.f);
      const sampled=points.reduce((a,b)=>a.value>b.value?a:b);
      const i=points.indexOf(sampled);
      let lo=points[Math.max(0,i-1)].f,hi=points[Math.min(i+1,points.length-1)].f;
      for(let j=0;j<24;j++){
        const d=(hi-lo)/3;
        if(at(lo+d).value>at(hi-d).value)hi-=d;else lo+=d;
      }
      const nearby=at((hi+lo)/2);
      return {points,peak:nearby.value>sampled.value?nearby:sampled};
    }
    function weights(f,force,thermal,index=-1){
      const w=new Float64Array((8+modes.length)*2);
      if(index>=0){w[2*(8+index)]=1;return w;}
      w[2*axis]=force;
      if(f===0)thermal.forEach((x,i)=>w[2*(3+i)]=x);
      for(const m of modes){
        const q=f/m.hz,a=1-q*q,b=2*m.z*q,d=a*a+b*b;
        w[2*(m.index+8)]=force*m.scale*(a/d-1);
        w[2*(m.index+8)+1]=-force*m.scale*b/d;
      }
      return w;
    }
    return {modes,at,limit,sweep,weights};
  }
  function combine(n,fields,w){
    const out=new Float32Array(n*8);
    for(let k=0;k<w.length/2;k++){
      const a=w[2*k],b=w[2*k+1];
      if(!a&&!b)continue;
      for(let i=0;i<n;i++)for(let j=0;j<3;j++){
        const v=fields[(k*n+i)*3+j];
        out[i*8+j]+=a*v;
        out[i*8+4+j]+=b*v;
      }
    }
    return out;
  }
  return {model,material,combine,defaultLoss};
})();
if(typeof module!=="undefined")module.exports=Assembly;
