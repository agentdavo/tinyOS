// SPDX-License-Identifier: MIT OR Apache-2.0
// Mechanics audit independent of the CG residual and the rendered samples.
"use strict";
const assert=require("node:assert/strict");
const V=require("../machines/voxel"),M=require("../machines/voxel_materials"),bed=require("../machines/voxel_fork");
function near(a,b,err=1e-9){assert.ok(Number.isFinite(a)&&Math.abs(a-b)<=err, a+" expected "+b);}
const bit=(n,j)=>n>>j&1;
const element=Array.from({length:24},(_,i)=>Array.from({length:24},(_,j)=>{
  const u=Math.floor(i/3),v=Math.floor(j/3);
  const n=13+[1,3,9].reduce((s,d,k)=>s+d*(bit(v,k)-bit(u,k)),0);
  return V.K[(27*(1<<u)+n)*12+4*(i%3)+j%3];
}));
// Full-integration H8 has six rigid modes. Eliminate positive pivots and
// require a zero final Schur complement, excluding extra hourglass modes.
const S=element.map(r=>r.slice());
let rank=0;
for(let k=0;k<24;k++){
  const p=S[k][k];
  if(p<1e-11){
    for(let j=k;j<24;j++)near(S[k][j],0);
    continue;
  }
  rank++;
  for(let i=k+1;i<24;i++)for(let j=k+1;j<24;j++)S[i][j]-=S[i][k]*S[k][j]/p;
}
assert.equal(rank,18);
for(const [i,row] of element.entries())for(const [j,v] of row.entries())near(v,element[j][i]);
const mu=.5/(1+V.nu),lambda=2*mu*V.nu/(1-2*V.nu);
for(const h of [5,2.5,2]){
  const m=V.mesh("bar",h);
  m.inv.fill(1); // Free all nodes so the patch includes boundary reactions.
  const set=fn=>{
    const u=new Float64Array(m.F.length);
    for(let i=1;i<m.N;i++){
      const k=m.info[2*i];u.set(fn([m.X(k),m.Y(k),m.Z(k)]),4*i);
    }
    return u;
  };
  const mul=u=>{const r=new Float64Array(u.length);V.multiply(m,u,r);return r;};
  for(let i=0;i<3;i++){
    const j=(i+1)%3,k=(i+2)%3;
    for(const displacement of [()=>[0,1,2].map(l=>Number(l===i)),r=>{
      const v=[0,0,0];v[j]=-r[k];v[k]=r[j];return v;
    }]){
      const x=set(displacement);
      near(Math.max(...mul(x).map(Math.abs)),0,1e-10);
      const f=V.field({...m,probe:x},{x,norm:0});
      near(f.peak,0,1e-9);
      const spin=displacement([0,0,0])[i]===1?0:1e6/(V.E*h);
      for(let t=0;t<f.rotation.length;t++)near(f.rotation[t],t%3===i?spin:0,1e-7);
    }
    for(const shear of [false,true]){
      const strain=.0001;
      const x=set(r=>{
        const v=[0,0,0];v[i]=strain*V.E*h*r[shear?j:i];return v;
      });
      const load=mul(x);
      // Physical work u.K.u in N mm. The JS solver scales x by E*h.
      near(V.dot(x,load)/(V.E*h),24000*strain**2*V.E*(shear?mu:lambda+2*mu),1e-7);
      const field=V.field({...m,probe:x},{x,norm:0});
      near(field.peak,mu*strain*V.E*(shear?Math.sqrt(3):2),2e-5);
    }
  }
  // Spatially varying field checks all cross and triple derivative terms.
  const mode=set(([a,b,c])=>[a*b*c,a*b+b*c,c*a-b*c]);
  const energy=V.field({...m,probe:mode},{x:mode,norm:0}).energyNmm;
  near(2*energy*V.E*h/V.dot(mode,mul(mode)),1,1e-9);
  const x=set(([a,b,c])=>[a+c,b-a,c]);
  const y=set(([a,b,c])=>[b,c+a,c-b]);
  near(V.dot(x,mul(y)),V.dot(y,mul(x)),1e-7);
}

// Pure end moment. Set nu=0 so that full clamping at z=0 admits the
// continuum solution without Poisson restraint. A consistent linear end
// traction has nodal moments proportional to the integrated shape functions.
function bend(h,axis){
  const m=V.mesh("bar",h,null,0,{steel:{...M.steel,nu:0}});
  const I=20**4/12;
  m.F.fill(0);
  for(let i=1;i<m.N;i++){
    const k=m.info[2*i],z=m.Z(k);
    for(let j=0;j<3;j++)m.inv[4*i+j]=z===0?0:1/m.kernel[m.info[2*i+1]*324+13*12+j*5];
    if(z!==60)continue;
    const r=[m.X(k)-10,m.Y(k)-10];
    const arm=r[axis],edge=Math.abs(arm)===10;
    m.F[4*i+2]=h*h/I*(Math.abs(r[1-axis])===10?.5:1)*(edge?(arm-Math.sign(arm)*h/3)/2:arm);
  }
  const result=V.cpu(m,undefined,1e-8);
  near(result.norm,0,1.05e-8);
  const field=V.field(m,result);
  near(2*field.energyNmm*1000/field.flex,1,1e-7);
  return field.flex/(1000*60/(V.E*I));
}
let previous=0;
for(const h of [5,2.5,2]){
  const ratio=bend(h,0);
  near(bend(h,1),ratio,1e-7);
  assert.ok(ratio>previous&&ratio<=1.00001);
  console.log(h,"mm end rotation / beam theory",ratio);
  previous=ratio;
}
assert.ok(previous>.994);

// Halving E must double displacement without changing stress for force control.
// Uniform heating of an unrestrained bar must give alpha*dT and zero stress.
for(const E of [105000,210000]){
  const steel={...M.steel,E};
  const bar=V.mesh("bar",5,null,0,{steel});
  const mech=V.field(bar,V.cpu(bar,undefined,1e-9));
  near(1/mech.flex,400*E/(60*1000),1e-5);
  near(mech.peak,1/400);
  const hot=V.mesh("bar",5,null,0,{steel,thermal:true,force:0});
  const free=V.field(hot,V.cpu(hot,undefined,1e-10));
  near(free.flex,60*steel.alpha*steel.delta*.001,1e-6);
  near(free.peak,0,1e-6);
  near(free.energyNmm,0,1e-10);
}

for(const axis of [0,1]){
  const m=V.mesh("bed-fork",5,bed,axis,{fill:M.fill.matched});
  assert.equal(m.dofs,3*(m.N-1));
  let force=0,vertical=0,moment=0,steel=0,fill=0;
  const x=new Float64Array(m.F.length);
  for(let i=1;i<m.N;i++){
    const k=m.info[2*i];
    force+=m.F[4*i+axis];vertical+=m.F[4*i+2];
    moment-=m.F[4*i+2]*(axis?m.Y(k):m.X(k));
    x[4*i+axis]=1;
  }
  near(force,1);near(vertical,0);near(moment,210);
  for(const k of m.cells){
    if(m.grid[k]===1)steel+=125;
    else {fill+=125;assert.ok(m.Z(k)>=-470);}
  }
  near(steel/bed.steelVolume,1,.03);near(fill/bed.fillVolume,1,.03);
  const q=new Float64Array(x.length);V.multiply(m,x,q);
  const spring=m.spring.reduce((a,b)=>a+b)*25/(4*Math.PI*45**2)*1000*bed.footRate;
  near(V.dot(q,x)*V.E*5/spring,1,1e-7);
}
console.log("H8 rank, rigid body motion, strain, shear, reciprocity, bending, fork geometry, moments and springs pass.");
