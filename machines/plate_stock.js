// SPDX-License-Identifier: MIT OR Apache-2.0
"use strict";
// Stock envelopes only. Keep the actual cut geometry, machining and mass separate.
const PlateStock = (() => {
  function layout(q) {
    const [u, v] = [0, 1].map(i => {
      const a = q.flat.map(p => p[i]);
      return +(Math.max(...a) - Math.min(...a)).toFixed(6);
    });
    const finish = [q.t, u, v];
    if (!finish.every(x => Number.isFinite(x) && x > 0)) throw Error("Invalid plate " + q.id);
    const stock = finish.map(x => 2 * Math.ceil(x / 2));
    return {finish, stock};
  }
  function csv(lines) {
    const records = [["Part", "Assembly", "Description", "Qty", "Stock t mm", "Stock U mm", "Stock V mm",
      "Design t mm", "Profile U mm", "Profile V mm", "Excess thickness mm", "Basis"]];
    for (const q of lines) {
      if (q.kind !== "plate") continue;
      const {stock, finish} = layout(q);
      records.push([q.id, q.part, q.name, q.n, ...stock, ...finish, stock[0] - q.t,
        "Minimum envelope only. Check stock tolerances, facing, trim and kerf. Use original profile."]);
    }
    return "\ufeff" + records.map(row => row.map(x => '"' + String(x).replace(/"/g, '""') + '"').join(",")).join("\r\n") + "\r\n";
  }
  /** DXF R12: outline, slots and holes on the layer CUT, fold lines on BEND, the part's number on MARK. */
  function dxf(q, design = {}) {
    const out = ["0", "SECTION", "2", "HEADER", "9", "$ACADVER", "1", "AC1009", "0", "ENDSEC", "0", "SECTION", "2", "ENTITIES"];
    const line = (a, b, layer) => out.push("0", "LINE", "8", layer, "10", a[0], "20", a[1], "30", 0, "11", b[0], "21", b[1], "31", 0);
    for (const loop of [q.flat, ...q.slots]) loop.forEach((p, i) => line(p, loop[(i + 1) % loop.length], "CUT"));
    if (q.mark) out.push("0", "TEXT", "8", "MARK", "10", q.mark[0], "20", q.mark[1], "30", 0, "40", q.mark[2], "1", q.id);
    const ear = design.nut_relief && q.name === "Nut plate", foot = design.nut_relief && q.name === "Foot";
    for (const [u, v, r] of q.holes) {
      const circle = (layer, radius) => out.push("0", "CIRCLE", "8", layer, "10", u, "20", v, "30", 0, "40", radius);
      circle(ear || foot || (q.part === "base" && ["Seat plate","Seat","Foot rail","End wall","Sole","Outer skin"].includes(q.name)) ? "MACHINE_REFERENCE" : "CUT", r);
      if (foot) circle("CBORE_20_DEEP",7.5);
    }
    if (ear) {
      const sign = q.flat[0][0]<0 ? -1 : 1;
      const depth = design.joint_mount ? 14 : 8;
      line([296*sign,400],[322*sign,438],"MILL_FRONT_"+depth+"_DEEP");
      line([296*sign,438],[322*sign,400],"MILL_FRONT_"+depth+"_DEEP");
      if (design.joint_mount) {
        line([322*sign,337],[342*sign,438],"MILL_FRONT_6_DEEP");
        line([322*sign,438],[342*sign,337],"MILL_FRONT_6_DEEP");
      }
    }
    if (design.joint_mount && q.part==="ram" && q.name==="Nose") {
      for (const sign of [-1,1]) for (const [x,y] of [[68,-46],[68,-16],[68,16],[68,44],[42,52],[32,-68]])
        out.push("0","CIRCLE","8","TAP_M8_REFERENCE","10",sign*x,"20",y,"30",0,"40",4);
    }
    const us = q.flat.map((p) => p[0]);
    for (const [v] of q.folds) line([Math.min(...us), v], [Math.max(...us), v], "BEND");
    return out.concat("0", "ENDSEC", "0", "EOF").join("\r\n") + "\r\n";
  }
  return {layout, csv, dxf};
})();
if (typeof module !== "undefined") module.exports = PlateStock;
