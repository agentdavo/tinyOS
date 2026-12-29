// SPDX-License-Identifier: MIT OR Apache-2.0
// Sample the controller motion on an empty table for timing. Never use this
// sparse selection for cutting. Absolute setup and shutdown are included once.
"use strict";
const fs=require("node:fs"), assert=require("node:assert/strict");
const generate=require("./shape_demo.js"), Shape=require("../machines/sim_shape.js");
const MiniOS=require("../machines/minios.js");
const wasm=fs.readFileSync("machines/miniOS.wasm");
async function time(helix) {
  const j=Shape.plan(helix);
  const indices=[0,56,112,168,224,280,336,392,449,450,468,490,540,590,640,690,740,790,840,890,909,910,1369];
  const program=generate(helix,[{k:0,indices},{k:1,indices:[0]}]);
  const cuts=[];
  program.split("\n").forEach((line,i)=>{if(line.endsWith(" F360"))cuts.push(i+1);});
  const os=await MiniOS.load(wasm,()=>{});
  os.reset();os.step(800);assert(os.loadProgram(program));os.start();
  let ms=0,t=[],s;
  for(;ms<160000;ms+=4){
    os.step(4);s=os.state();
    if(s.program_state===7||s.changer_crash) throw Error(os.faultText());
    if(s.program_line>=cuts[t.length]) t.push(ms);
    if(s.program_state===6)break;
  }
  assert.equal(s.program_state,6);
  assert.equal(t.length,cuts.length);
  const durations=indices.map((v,i)=>[v,t[i+1]-t[i]]);
  console.log({helix,ms,setup:t[0],shutdown:ms-t.at(-1),durations});
}
(async()=>{for(const h of [false,true]) await time(h);})().catch(e=>{console.error(e);process.exitCode=1;});
