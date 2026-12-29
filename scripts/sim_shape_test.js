// SPDX-License-Identifier: MIT OR Apache-2.0
// Fast replay of all programmed transverse sections. These are ideal poses,
// independent of the encoder stream used in wasm_shape_test.js.
"use strict";
const Shape=require('../machines/sim_shape.js'), assert=require('node:assert/strict');
global.THREE=require('../machines/vendor/three.min.js');
const {ShapeBlank}=require('../machines/sim_stock.js');
const s={lock_state:3,lock_ring:1000}, t={item:{button:true},solids:[{r:2.010}]};
for(const helix of [false,true]){
 const b=new ShapeBlank(new THREE.Scene(),helix), job=b.job;
 for(let k=0;k<20;k++)for(const q of job.path){
   let prev;
   for(const h of helix?[Shape.lead,-.75,-2,-3.25,Shape.bottom]:[Shape.lead,Shape.bottom]){
     const u=k*Math.PI/10+h*job.w.twist, c=Math.cos(u),d=Math.sin(u);
     const {x,y}=Shape.centre(q,h);
     const pose={p:[x*c-y*d,y*c+x*d,50+h]};
     if(prev){const e=b.stroke(prev,pose,s,t);if(e)throw Error(e+" at "+b.strokes)}
     prev=pose;
   }
 }
 console.log({helix,strokes:b.strokes,error:b.error,volume:b.removed,vertices:b.pos.count});
 assert.equal(b.strokes,job.total);
 assert(b.error<.002);
 assert(b.visits.every(v=>v===job.path.length));
 assert(b.pos.array.every(Number.isFinite));
 assert(Math.abs(b.removed/Shape.loads(job,{kc:1700,mc:.25}).volume-1)<.005);
 b.renew();assert.equal(b.strokes,0);assert.equal(b.removed,0);
}
