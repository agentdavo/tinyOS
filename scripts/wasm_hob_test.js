// SPDX-License-Identifier: MIT OR Apache-2.0
// Feed begins under spindle and table encoder lock. Check ratio and lead
// without waiting for two complete production-length traverses.
"use strict";
const fs=require("fs"),assert=require("node:assert/strict");
const Hob=require("../machines/sim_hob.js"),MiniOS=require("../machines/minios.js");
const wasm=fs.readFileSync("machines/miniOS.wasm");
async function run(j,invalid,disconnect,measure=false){
 const os=await MiniOS.load(wasm,()=>{});os.reset();os.step(800);
 const program=invalid||Hob.program(j);
 if(measure) assert(program.includes("T18 M6"));
 assert(os.loadProgram(measure?program.replace("T18 M6","T18 M6\nM37"):program));os.start();
 let first=null,s,ms;
 for(ms=0;ms<60000;ms+=10){
   os.step(10);s=os.state();
   if(s.program_state===7||s.changer_crash){
     if(invalid && s.program_state===7) return console.log("Rejected",os.faultText());
     throw Error(JSON.stringify({fault:os.faultText(),line:s.program_line,step:s.gear_step,ms,crash:s.changer_crash,xyz:[s.pos_x,s.pos_y,s.pos_z],a:s.pos_a,x:s.pos_x,y:s.pos_y,z:s.pos_z}));
   }
   if(s.gear_step===6&&s.sync_on){
     if(!first)first={s,ms};
     if(ms-first.ms>3000)break;
   }
 }
 console.log({ms,state:s.program_state,line:s.program_line,a:s.pos_a,step:s.gear_step,rpm:s.spindle_rpm,c:s.table_rpm,sync:s.sync_on,ring:s.lock_ring,enc_s:s.enc_s,enc_c:s.enc_c,dy:first?(s.pos_y-first.s.pos_y)/1e4:null});
 assert.equal(s.tool_held,18);
 const [,radius,,measured]=new Int32Array(os.x.memory.buffer,os.x.sim_test_offset(18),4);
 if(measure) assert(measured && Math.abs(radius/1e4-os.tool(18,0).side)<.003);
 const radiusCorrection=measure?radius/1e4-25:0;
 console.log({radiusCorrection,x:s.pos_x/1e4,nominal:j.w.r+j.pitch+j.allowance});
 assert(Math.abs(s.pos_x/1e4-j.w.r-j.pitch-j.allowance-radiusCorrection)<.001);
 assert(first && !invalid && ms<60000);
 assert(Math.abs(s.pos_a/1e4-j.tilt)<.01 && Math.abs(s.spindle_rpm)===j.rpm && !s.lock_ring);
 const ds=(s.enc_s-first.s.enc_s)/s.cpr_s,dc=(s.enc_c-first.s.enc_c)/s.cpr_c;
 const distance=(-(s.pos_y-first.s.pos_y)*Math.cos(j.delta)+(s.pos_z-first.s.pos_z)*Math.sin(j.delta))/1e4;
 const phase=dc+ds*j.starts/j.w.z-distance*j.w.twist/(2*Math.PI);
 console.log({ds,dc,distance,phase});
 assert(Math.abs(ds)>5 && Math.abs(dc)>.15 && distance<-.05);
 assert(Math.abs(-distance/dc-j.cfg.rough)<.002, "feed per actual table revolution");
 assert(Math.abs(phase)*2*Math.PI*j.w.r*1000<j.cfg.sync*2);
 if (disconnect) {
   os.x[disconnect](0);
   os.step(20);
   const fault=os.state();
   assert.equal(fault.program_state,7);
   assert.match(os.faultText(),/ring|encoder/);
   assert(fault.gear_lost);
   console.log(disconnect,os.faultText());
 }
 os.estop();
}
(async()=>{
 await run(null,"M82 Z-2 R2 S120 F0.5 J0.3 I0.020\nM30\n");
 await run(null,"M81 I20 K2 J0 P14 R20 Q10\nM30\n");
 for(const m of [2.01,4])await run(null,"M81 I20 K"+m+" J0 P1 R20 Q10\nM30\n");
 await run(null,"M81 I20 K2 J0 P1 R20 Q10\nM30\n"); // wrong tool
 await run(Hob.study(true,{kc:1700,mc:.25},{module:1.5,beta:-6}),null,null,true);
 for(const h of [true,false])await run(Hob.study(h,{kc:1700,mc:.25}),null,h?"sim_test_ring":"sim_test_spindle_ring");
})().catch(e=>{console.error(e);process.exitCode=1;});
