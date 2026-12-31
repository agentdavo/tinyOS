// SPDX-License-Identifier: MIT OR Apache-2.0
// Run both menu entries on the same controller and stock used by sim.html.
// Pass --full locally for the complete double traverse.
"use strict";
const assert=require("node:assert/strict"),fs=require("node:fs");
global.THREE=require("../machines/vendor/three.min.js");
const MiniOS=require("../machines/minios"), Mill=require("../machines/sim_mill"),
      Hob=require("../machines/sim_hob"), Tools=require("../machines/sim_tools");
const wasm=fs.readFileSync("machines/miniOS.wasm"),html=fs.readFileSync("machines/sim.html","utf8");
async function check(helix){
  const kind=helix?"hob_helix":"hob", name="demo_"+kind+".ngc";
  const nc=fs.readFileSync("machines/"+name,"utf8").replace(/\r/g,"");
  assert(html.includes('value="'+name+'" data-stock="'+kind+'"'));
  const job=Hob.study(helix,{kc:1700,mc:.25},Hob.demo);
  assert.equal(nc,Hob.program(job));
  const os=await MiniOS.load(wasm,()=>{});os.reset();os.step(800);
  const mill=Mill.build(new THREE.Scene(),null);
  mill.stock(kind);
  const blank=mill.block;
  assert.equal(Tools.pockets[17].ext+Tools.library[Tools.pockets[17].id].length,120);
  blank.under.geometry.computeBoundingBox();
  assert.equal(blank.under.geometry.boundingBox.max.z,Hob.fixture.height+3);
  assert.equal(blank.top-blank.width,Hob.fixture.height);
  let gap=Infinity;
  const minima={};
  assert(os.loadProgram(nc));os.start();
  let feeds=0,s,active=false;
  for(let ms=0;ms<510000;ms+=40){
    os.step(40);s=os.state();
    assert(!s.changer_crash && s.program_state!==7,os.faultText()+" line "+s.program_line);
    const clear=Hob.platterGaps(s.pos_a/1e4,s.pos_y/1e4,s.pos_z/1e4);
    const trial=Hob.platterGaps(s.pos_a/1e4,s.pos_y/1e4,s.pos_z/1e4,0,170,Hob.projection.lift);
    for(const [key,value] of Object.entries({...trial,stockRail:clear.rail})){
      minima[key]=Math.min(minima[key]??Infinity,value);
      assert(value>=5,JSON.stringify({kind,key,value,ms}));
    }
    for(const diameter of [250,260]){
      const bounds=Hob.platterGaps(s.pos_a/1e4,s.pos_y/1e4,s.pos_z/1e4,0,diameter/2);
      const value=Math.min(...Object.values(bounds));
      minima[diameter]=Math.min(minima[diameter]??Infinity,value);
      assert(value>=5,JSON.stringify({kind,diameter,value,ms}));
    }
    gap=Math.min(gap,...Object.values(clear));
    assert(gap>=5,JSON.stringify({kind,ms,clear,a:s.pos_a,y:s.pos_y,z:s.pos_z}));
    const bad=mill.run(s);
    if(bad)throw Error(JSON.stringify({bad,p:mill.tip.lathe,step:s.gear_step,ms}));
    const feed=s.gear_step===6;
    if(feed){
      assert(s.sync_on && s.tool_held===18 && !s.gear_lost && s.gear_model===1);
      if(!active)console.log(kind,++feeds,ms,s.pos_a,s.spindle_rpm,blank.removed);
      if(!process.argv.includes("--full") && blank.removed>0)return;
    }
    active=feed;
    if(s.program_state===6)break;
  }
  assert.equal(s.program_state,6);assert.equal(feeds,2);
  assert(Math.max(...blank.left)<.005);
  assert(blank.pos.array.every(Number.isFinite));
  assert.equal(Math.abs(blank.phase[0]-blank.phase.at(-1))>0,helix);
  assert(Math.abs(blank.removed/job.volume-1)<.05);
  console.log(kind,"trial and reference (mm)",minima);
  console.log(kind,"min projected gap",gap,"mm, finished",s.time_ms,blank.removed,"mm3",s.gear_phase_nm,"nm");
}
(async()=>{for(const h of [false,true])await check(h)})().catch(e=>{console.error(e);process.exitCode=1;});
