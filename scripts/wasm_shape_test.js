// SPDX-License-Identifier: MIT OR Apache-2.0
// Run the posted programs on miniOS, then reconstruct the individual strokes
// from the measured axes, not the G-code text. No motor torque assumptions.
"use strict";
const fs=require("node:fs"), path=require("node:path"), assert=require("node:assert/strict");
const at = name => path.resolve(__dirname,"../machines",name);
global.THREE=require(at("vendor/three.min.js"));
const MiniOS=require(at("minios.js")), Mill=require(at("sim_mill.js")), Tools=require(at("sim_tools.js"));
const wasm=fs.readFileSync(at("miniOS.wasm"));
async function run(kind) {
  const os=await MiniOS.load(wasm,()=>{}), mill=Mill.build(new THREE.Scene(),null);
  for(let n=1;n<mill.tools.length;n++){
    const t=os.tool(n,Tools.ZERO_LENGTH);
    if(t){mill.setTool(n,t.id,t.ext);mill.tune(n,t.length,t.side);}
  }
  mill.stock(kind);
  os.reset();os.step(800);
  const text=fs.readFileSync(at("demo_"+kind+".ngc"),"utf8");
  const blocks=text.split(/\r?\n/).filter(l=>l && !l.startsWith("("));
  assert.equal(blocks[0],"M85 P1","native controllers must refuse the demo before setup");
  assert.equal(blocks.filter(l=>l==="M85").length,41);
  assert.equal(mill.tools[19].solids[0].r,2.010);
  assert(os.loadProgram(text));os.start();
  let s, ms, angle=0, a=0, c=0, locked=false;
  for(ms=0;ms<250000;ms+=4) {
    os.step(4);s=os.state();
    const err=mill.run(s);
    if (err || s.changer_crash || s.program_state===7)
      throw Error(JSON.stringify({kind,err,fault:os.faultText(),crash:s.changer_crash,line:s.program_line,ms,xyz:mill.tip.p,tool:s.tool_held,ring:s.lock_ring,rpm:s.spindle_rpm}));
    if(s.lock_state===3){
      if(!locked) angle=s.enc_s;
      locked=true;
      assert.equal(s.enc_s,angle,"spindle moved while locked");
      a=Math.max(a,Math.abs(s.pos_a/10000)); c=Math.max(c,Math.abs(s.pos_c/10000));
    }
    if(s.program_state===6)break;
  }
  const b=mill.block;
  const max=Math.max(...b.depth), min=Math.min(...b.depth), err=Math.max(...Array.from(b.errors,Math.abs));
  console.log(kind,{ms,state:s.program_state,a,c,min,max,err,removed:b.removed,visits:[Math.min(...b.visits),Math.max(...b.visits)]});
  assert.equal(s.program_state,6);assert(locked && !s.lock_ring && !s.table_turning);
  assert(b.visits.every(n=>n===2));
  assert(err<.001 && Math.abs(max-.040)<.001 && b.removed>0);
  if(kind==="shape_helix"){
    assert(a>.03 && a<.05 && c>.6 && c<.9 && Math.abs(min-.032)<.001);
    for(let k=0;k<b.w.z;k++){
      const mid=b.depth[k+b.w.z*((b.layers-1)/2)];
      assert(Math.abs(b.depth[k]-mid-.008)<.004);
    }
  } else assert(a<.001 && c<.001 && max-min<.001);
  mill.stock("block");
  assert(!mill.tools[19].item.button);
}
(async()=>{
  const os=await MiniOS.load(wasm,()=>{});
  os.reset();os.step(800);assert(os.loadProgram("M85\nM30\n"));os.start();os.step(500);
  assert.match(os.faultText(),/M85.*confirmed spindle lock/);
  console.log("M85 refuses an open lock");
  for (const kind of ["shape","shape_helix"]) await run(kind);
})().catch(e=>{console.error(e);process.exitCode=1;});
