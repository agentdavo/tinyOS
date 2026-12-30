// SPDX-License-Identifier: MIT OR Apache-2.0
// Run after mill_ram_review.py, using the frame viewer's DXF writer.
"use strict";
const fs = require("node:fs");
const path = require("node:path");
const plates = require("../machines/plate_stock.js");
const parts = JSON.parse(fs.readFileSync(require.resolve("../machines/sim_parts.js"), "utf8")
  .split("const Parts = ")[1].trim().slice(0,-1));
const root = path.join(__dirname,"..","build");
fs.writeFileSync(path.join(root,"mill_stock_2mm.csv"),plates.csv(parts.lines));
for (const t of [12,15,16]) {
  const folder = path.join(root,"review_ram_"+t);
  const lines = JSON.parse(fs.readFileSync(path.join(folder,"patterns.json"),"utf8"));
  fs.mkdirSync(path.join(folder,"dxf"),{recursive:true});
  for (const q of lines) {
    q.n = 1;
    q.kind = "plate";
    fs.writeFileSync(path.join(folder,"dxf",q.id+"_"+q.t+"mm.dxf"), plates.dxf(q));
  }
  fs.writeFileSync(path.join(folder,"stock_2mm.csv"),plates.csv(lines));
}
