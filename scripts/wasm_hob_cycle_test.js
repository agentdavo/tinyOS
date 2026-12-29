// SPDX-License-Identifier: MIT OR Apache-2.0
// Shortest supported simulation case to exercise the reversal and M83.
"use strict";
const fs=require("fs"),assert=require("node:assert/strict");
const MiniOS=require("../machines/minios.js"),Hob=require("../machines/sim_hob.js");
(async()=>{
 const j=Hob.study(true,{kc:1700,mc:.25},0,{teeth:18,starts:2,vc:84.8,rough:1,finish:.9});
 const os=await MiniOS.load(fs.readFileSync("machines/miniOS.wasm"),()=>{});
 os.reset();os.step(800);assert(os.loadProgram(Hob.program(j)));os.start();
 let prev=0,passes=0,s,t;
 for(t=0;t<280000;t+=40){
   os.step(40);s=os.state();
   if(s.program_state===7||s.changer_crash)throw Error(JSON.stringify({reason:os.faultText(),t,step:s.gear_step,line:s.program_line}));
   if(s.gear_step===6){
     assert(s.sync_on && !s.lock_ring && Math.abs(s.spindle_rpm)===j.rpm);
     if(prev!==6){passes++;console.log("pass",passes,t,s.pos_x,s.pos_y,s.pos_z);}
   }
   prev=s.gear_step;if(s.program_state===6)break;
 }
 console.log({t,passes,state:s.program_state,sync:s.sync_on,rpm:s.spindle_rpm,table:s.table_rpm});
 assert.equal(passes,2);assert.equal(s.program_state,6);
 assert(!s.sync_on && !s.spindle_rpm && !s.table_rpm);
})().catch(e=>{console.error(e);process.exitCode=1;});
