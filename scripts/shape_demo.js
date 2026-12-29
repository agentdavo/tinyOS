// SPDX-License-Identifier: MIT OR Apache-2.0
// node scripts/shape_demo.js [--check] generates both miniOS demonstration programs.
// Use the simulation's relieved round edge and pre-slotted blanks, never a slot mill.
"use strict";
const fs = require("node:fs"), path = require("node:path");
const { gear } = require("../machines/sim_gear.js");
const deg = Math.PI/180;
function program({teeth=20, module=4, helix=0, crown=0, rock=0, width=4, allowance=.040, step=.020}={}) {
  if (![teeth,module,helix,crown,rock,width,allowance,step].every(Number.isFinite) ||
      !Number.isInteger(teeth) || teeth<16 || teeth>48 || module<4 || module>5 ||
      width<2 || width>5 || Math.abs(helix)>6 || Math.abs(rock)>.05 ||
      crown<0 || crown>=allowance || allowance>.08 || step<.005 || step>.020)
    throw Error("Outside the axial finishing study");
  const w = gear({teeth,module,helix:helix*deg});
  const button=2.010, escape=w.tip+button+2, height=50, pivot=25;
  const lines=[
    "(SIMULATION ONLY - round axial button in T19. Never run with a slot mill.)",
    "(Pre-slotted external gear. G54 centre of top. Finish roots only.)",
    `(${teeth} spaces M${module} face ${width} helix ${helix} deg radial stock ${allowance} step <=${step} mm)`,
    "(XY goes around blank. T19 measured radius 2.010. C follows lead only.)",
    "M85 P1","G90 G21 G17 G54 G94 G40 G49 G80 G61","M5","G28","T19 M6","M37","M19 R0","M85","G43 H19","G0 X50 Y0 A0 C0","G0 Z12"
  ];
  const f = n => Number(n.toFixed(5));
  for(let k=0;k<teeth;k++){
    const phi=2*Math.PI*k/teeth;
    function point(r,h) {
      const u=Math.max(-1,Math.min(1,1+2*h/width)), a=rock*u*deg;
      // The table turns about -X then, in local coordinates, about -Z.
      const y=r*Math.sin(phi), z=height+h-pivot;
      const Y=y*Math.cos(a)+z*Math.sin(a), Z=pivot-y*Math.sin(a)+z*Math.cos(a)-height;
      return `X${f(r*Math.cos(phi))} Y${f(Y)} Z${f(Z)} A${f(a/deg)} C${f(h*w.twist/deg)}`;
    }
    lines.push(`(Space ${k+1})`, "G0 "+point(escape,3));
    const passes=Math.ceil(allowance/step);
    for(let i=1;i<=passes;i++){
      const at=h=>{
        const u=Math.max(-1,Math.min(1,1+2*h/width));
        const remaining=allowance-i/passes*(allowance-crown*(1-u*u));
        return point(w.root+button+remaining,h);
      };
      // Position above the face, feed through, retract radially below,
      // then lift in air before changing azimuth or returning for another pass.
      lines.push("G0 "+at(1),"M85","G1 "+at(0)+" F360");
      const n=rock||crown?8:1;
      for(let j=1;j<=n;j++) lines.push("G1 "+at(-j*width/n));
      lines.push("G1 "+at(-width-1),"G1 "+point(escape,-width-1)+" F900","G0 "+point(escape,3));
    }
  }
  return [...lines,"G0 Z12","G0 A0 C0","M18","G49","G28","M30",""].join("\n");
}
if(require.main===module) for(const [name,settings] of Object.entries({shape:{},shape_helix:{helix:6,crown:.008,rock:.04}})){
  const file=path.resolve(__dirname,"../machines/demo_"+name+".ngc"), text=program(settings);
  if(process.argv.includes("--check")) require("node:assert/strict").equal(fs.readFileSync(file,"utf8").replace(/\r/g,""),text);
  else fs.writeFileSync(file,text);
}
module.exports=program;
