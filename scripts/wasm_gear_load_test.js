// SPDX-License-Identifier: MIT OR Apache-2.0
// node scripts/wasm_gear_load_test.js [gear ring gear_both hob hob_helix air overload]
// Run the shipped programs with C45 in the same controller as the panel.
"use strict";
const fs=require("fs"), assert=require("node:assert/strict"), MiniOS=require("../machines/minios.js");
const wasm=fs.readFileSync(process.env.GEAR_WASM||"machines/miniOS.wasm");
async function run(name) {
  const air=name==="air", overload=name==="overload";
  const id=air||overload?"gear":name;
  const os=await MiniOS.load(wasm,()=>{});
  os.reset(); os.step(800);
  assert.equal(os.x.sim_gear_model(1700,air?0:overload?500:100,overload?30:160,80,15),1);
  let program=fs.readFileSync("machines/demo_"+id+".ngc","utf8");
  assert(os.loadProgram(program)); os.start();
  let prev=0,passes=0,active=false,s,ms=0,seen=false,last;
  for(;ms<1250000;ms+=50){
    os.step(50);s=os.state();
    if(s.gear_step===5||s.gear_step===6){
      if(!active){assert.equal(os.x.sim_gear_model(1700,0,160,80,15),0);passes++;console.log(name,passes,ms,s.gear_phase_nm,s.gear_drop,s.gear_s_peak,s.gear_c_peak);}
      active=true;
      if(!overload) assert(s.sync_on && !s.lock_ring && !s.changer_crash);
      if(s.gear_now_s && s.gear_now_c)seen=true;
      if(last && s.gear_now_s && Math.abs(s.gear_now_drop)>1)prev++;
      last=s;
    }else active=false;
    if(s.program_state===7||s.program_state===6||s.changer_crash)break;
  }
  const result={name,seconds:ms/1000,passes,state:s.program_state,alarm:os.faultText(),
    peakS:s.gear_s_peak/1000,peakC:s.gear_c_peak/1000,cutS:s.gear_s_cut/1000,cutC:s.gear_c_cut/1000,
    droop:s.gear_drop/1000,phase:s.gear_phase_nm/1000,limit:s.gear_limit_nm/1000,overload:s.gear_overload,lost:s.gear_lost};
  console.log(JSON.stringify(result));
  if(overload) {
    assert.equal(s.program_state,7);
    assert.match(os.faultText(),/out of step/);
    assert(s.gear_lost && s.gear_phase_nm>s.gear_limit_nm);
    return;
  }
  assert.equal(s.program_state,6);
  assert(!s.gear_lost && !s.gear_overload && !s.sync_on && !s.changer_crash);
  assert.equal(passes,id==="gear_both"?18:id==="gear"?10:id==="ring"?5:2);
  assert(s.gear_phase_nm<s.gear_limit_nm);
  if(air)assert(!s.gear_drop&&!s.gear_s_cut&&!s.gear_c_cut);
  else assert(seen && prev && s.gear_drop && s.gear_s_cut && s.gear_c_cut);
}
(async()=>{for(const n of process.argv.length>2?process.argv.slice(2):["gear","ring","gear_both","hob","hob_helix","air","overload"])await run(n);})().catch(e=>{console.error(e);process.exitCode=1;});
