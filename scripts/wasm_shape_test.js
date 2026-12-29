// SPDX-License-Identifier: MIT OR Apache-2.0
// Actual miniOS stream and encoder test. The exhaustive geometric audit is
// scripts/shape_demo.js --check. This test does not wait 15+ hours per job.
"use strict";
const fs=require("node:fs"), path=require("node:path"), assert=require("node:assert/strict");
const at=f=>path.resolve(__dirname,"../machines",f);
global.THREE=require(at("vendor/three.min.js"));
const MiniOS=require(at("minios.js")), Mill=require(at("sim_mill.js")), Tools=require(at("sim_tools.js"));
const generate=require("./shape_demo.js"), wasm=fs.readFileSync(at("miniOS.wasm"));
async function run(helix) {
  const os=await MiniOS.load(wasm,()=>{}), mill=Mill.build(new THREE.Scene(),null);
  for(let n=1;n<mill.tools.length;n++){
    const t=os.tool(n,Tools.ZERO_LENGTH);
    if(t){mill.setTool(n,t.id,t.ext);mill.tune(n,t.length,t.side);}
  }
  mill.stock(helix?"shape_helix":"shape");
  const b=mill.block;
  assert.equal(b.other,0);
  assert.equal(b.removed,0);
  assert.equal(mill.tools[19].solids[0].r,2.010);
  os.reset();os.step(800);
  const file=generate(helix);
  assert.equal(file.split("\n").find(v=>v&&!v.startsWith("(")),"M85 P1");
  assert(os.loadGenerated(new TextEncoder().encode(file)));
  assert.equal(os.file.size,file.length);
  os.start();
  let s, ms=0, angle=0, a=0, c=0, locked=false;
  for(;ms<70000;ms+=4){
    os.step(4);await os.feedFile();s=os.state();
    const err=mill.run(s);
    if(err||s.changer_crash||s.program_state===7)
      throw Error(JSON.stringify({helix,err,fault:os.faultText(),line:s.program_line,ms,xyz:mill.tip.p,ring:s.lock_ring}));
    if(s.lock_state===3){
      if(!locked) angle=s.enc_s;
      locked=true;
      assert.equal(s.enc_s,angle,"spindle moved while locked");
      a=Math.max(a,Math.abs(s.pos_a/10000));c=Math.max(c,Math.abs(s.pos_c/10000));
    }
    if(b.visits[0]===5) break;
  }
  console.log({helix,ms,strokes:b.strokes,a,c,error:b.error,removed:b.removed});
  assert(locked && b.strokes===5 && b.removed>0 && b.error<.003);
  assert(b.visits.every((v,i)=>v===(i%b.w.z===0?5:0)));
  assert(helix?Math.abs(a-.053)<.001&&Math.abs(c-.6962)<.002:a<.001&&c<.001);
  os.estop();
  mill.stock("block");
  assert(!mill.tools[19].item.button);
}
(async()=>{
  const os=await MiniOS.load(wasm,()=>{});
  os.reset();os.step(800);assert(os.loadProgram("M85\nM30\n"));os.start();os.step(500);
  assert.match(os.faultText(),/M85.*confirmed spindle lock/);
  for(const helix of [false,true]) await run(helix);
})().catch(e=>{console.error(e);process.exitCode=1;});
