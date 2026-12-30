// SPDX-License-Identifier: MIT OR Apache-2.0
// First run python scripts/mill_carrier.py. 1 kN per side, linear elastic.
const V = require("../machines/voxel.js");
for (const h of [2.5, 2]) for (const [variant, shape] of Object.entries(require("../build/carriers.json"))) {
  if(process.argv.length>2 && !process.argv.slice(2).includes(variant))continue;
  const big = variant !== "m8", bolts = (big ? [242,262] : [241,256]).flatMap(y => (variant==="deep" ? [377,420] : variant==="six" ? [377,400,420] : big ? [400,420] : [401,421]).map(z => [y,z]));
  const m = V.mesh("carrier",h,{shapes:[shape]},1,{bolts,radius:big ? 10 : 8});
  const f = V.field(m,V.cpu(m,undefined,0.00025,4000));
  const stress = f.stress.slice().sort();
  console.log({variant,h,kg:f.mass,um:f.flex*1000,peak:f.peak*1000,p99:stress[Math.floor(stress.length*.99)]*1000,residual:f.norm});
}
