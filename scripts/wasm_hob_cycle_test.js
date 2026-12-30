// SPDX-License-Identifier: MIT OR Apache-2.0
// Short two-start test by default. Pass spur or helix to run a full C45 example.
"use strict";
const fs=require("fs"),assert=require("node:assert/strict");
const MiniOS=require("../machines/minios.js"),Hob=require("../machines/sim_hob.js");
(async()=>{
 const example=process.argv[2];
 assert(!example||["spur","helix"].includes(example));
 const j=example?Hob.study(example==="helix",require("../machines/sim_physics.js").MATERIAL.steel)
   :Hob.study(true,{kc:1700,mc:.25},{teeth:18,starts:2,vc:47.1,rough:1,finish:.9});
 const os=await MiniOS.load(fs.readFileSync("machines/miniOS.wasm"),()=>{});
 os.reset();os.step(800);assert(os.loadProgram(Hob.program(j)));os.start();
 let prev=0,passes=0,s,t,feedMs=0,unloaded=0,loaded=0;
 for(t=0;t<j.minutes*60000+90000;t+=40){
   os.step(40);s=os.state();
   if(s.program_state===7||s.changer_crash)throw Error(JSON.stringify({reason:os.faultText(),t,step:s.gear_step,line:s.program_line}));
   if(s.gear_step===6){
     feedMs+=40;
     assert(s.tool_held===18 && s.sync_on && !s.lock_ring && Math.abs(s.spindle_rpm)===j.rpm);
     if(prev!==6){passes++;console.log("pass",passes,t,s.pos_x,s.pos_y,s.pos_z);}
     const axial=-(s.pos_y/1e4)*Math.cos(j.delta)+(s.pos_z/1e4-5)*Math.sin(j.delta)-(Hob.fixture.height+2-25);
     if(passes===1 && axial>16)unloaded=Math.abs(s.trq_s);
     if(passes===1 && axial>0 && axial<15)loaded=Math.max(loaded,Math.abs(s.trq_s));
     assert(!s.gear_lost && !s.gear_overload);
   }
   prev=s.gear_step;if(s.program_state===6)break;
 }
 console.log({t,passes,feedMs,unloadedPermille:unloaded,loadedPermille:loaded,state:s.program_state,sync:s.sync_on,rpm:s.spindle_rpm,table:s.table_rpm});
 assert(loaded>unloaded && unloaded>0,"the simulated spindle responds to the cut");
 assert(Math.abs(feedMs-j.minutes*60000)<500, "two traverses must match the HMI feed time");
 assert.equal(passes,2);assert.equal(s.program_state,6);
 assert(!s.sync_on && !s.spindle_rpm && !s.table_rpm);
})().catch(e=>{console.error(e);process.exitCode=1;});
