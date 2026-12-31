// SPDX-License-Identifier: MIT OR Apache-2.0
// Screening model only. No outputs to the machine or controller.
"use strict";
const CAxis = (() => {
  const spec = Object.freeze({ drive:"AX8540-0120-0080", standardHz:599, driveHz:1600,
    readRpm:7400, motorRpm:4000, bearingRpm:4300, machineRpm:3000, pairs:18 });
  function speed(rpm, highFrequency=true) {
    const hz=Math.abs(rpm)*spec.pairs/60, limit=highFrequency?spec.driveHz:spec.standardHz;
    const ceiling=Math.min(spec.readRpm,spec.motorRpm,spec.bearingRpm,spec.machineRpm,60*limit/spec.pairs);
    return {hz,limit,ceiling,within:Number.isFinite(rpm) && Math.abs(rpm)<=ceiling};
  }
  function clamp(bar,mu,force,radius=130) {
    if (![bar,mu,force,radius].every(Number.isFinite) || bar<0 || bar>12 || mu<0 ||
        force<0 || radius<0 || radius>130) throw RangeError("Invalid static load case");
    const area=Math.PI*(120**2-108**2), thrust=Math.max(0,bar*.1*area-1000);
    const hold=mu*thrust*.1115, demand=force*radius/1000;
    return {thrust,hold,demand,margin:demand ? hold/demand : null};
  }
  function panel(root) {
    const get=id=>root.querySelector("#"+id);
    const show=()=>{
      const p=+get("cBar").value, mu=+get("cMu").value, f=+get("cForce").value;
      const r=clamp(p,mu,f), out=get("cHold");
      get("cBarOut").textContent=p.toFixed(1)+" bar";
      get("cForceOut").textContent=f+" N";
      const status=!r.thrust?"No net thrust":r.margin<1?"Slip risk":r.margin<2?"Below 2× target":"Meets 2× static target";
      out.textContent=status+" · "+r.hold.toFixed(1)+" N·m available / "+r.demand.toFixed(1)+" N·m required · "+
        r.margin.toFixed(2)+"× · "+(r.thrust/1000).toFixed(2)+" kN axial";
      out.style.color=r.margin>=2?"#126450":"#ab4019";
    };
    root.addEventListener("input",show);
    show();
  }
  return {spec,speed,clamp,panel};
})();
if (typeof module!=="undefined") module.exports=CAxis;
