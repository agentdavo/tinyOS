// SPDX-License-Identifier: MIT OR Apache-2.0
// First run python scripts/mill_carrier.py. 1 kN per side, linear elastic.
const V = require("../machines/voxel.js"), assert=require("node:assert/strict");
const results=[];
for (const h of [2.5, 2]) for (const [variant, shape] of Object.entries(require("../build/carriers.json"))) {
  if(process.argv.length>2 && !process.argv.slice(2).includes(variant))continue;
  const m = V.mesh("carrier",h,{shapes:[shape]},1,{bolts:shape.bolts,radius:variant==="m8"?8:10});
  const resultant=[0,0,0];
  for(let i=1;i<m.N;i++){
    const k=m.info[2*i],w=m.F[4*i+1];
    if(!w)continue;
    assert.ok(w>0 && m.Y(k)===231);
    resultant[0]+=w;resultant[1]+=w*(m.X(k)-373);resultant[2]+=w*(m.Z(k)-378);
  }
  assert.ok(Math.abs(resultant[0]-1)<1e-10 && Math.hypot(...resultant.slice(1))<1e-9);
  const f = V.field(m,V.cpu(m,undefined,0.000025,4000));
  // Linear work check independent of the solver residual. The local
  // model uses fixed nodes, so all stored energy is in the solid.
  assert.ok(Math.abs(2*f.energyNmm/(f.flex/1000)-1)<1e-4);
  if(h===2 && ["deep","spread36"].includes(variant)){
    const map=Array.from({length:m.nz},()=>Array(m.ny).fill(0));
    for(let i=0;i<m.cells.length;i++){
      const k=m.cells[i],y=Math.floor(k/m.nx)%m.ny,z=Math.floor(k/(m.nx*m.ny));
      map[z][y]=Math.max(map[z][y],f.stress[i]*1000);
    }
    require("node:fs").writeFileSync("build/carrier_"+variant+".json",
      JSON.stringify({map,origin:m.origin,h,bolts:shape.bolts}));
  }
  const stress = f.stress.slice().sort();
  const row={variant,h,kg:shape.kg,voxelKg:f.mass,um:f.flex*1000,peak:f.peak*1000,
    p99:stress[Math.floor(stress.length*.99)]*1000,residual:f.norm};
  if(["deep","spread36"].includes(variant)){
    // Differential heating only. Hold the surrounding bridge at its
    // reference position. Free uniform machine growth is a separate case.
    const hot=V.mesh("carrier",h,{shapes:[shape]},1,{bolts:shape.bolts,radius:10,
      thermal:true,force:0,steel:{...require("../machines/voxel_materials.js").steel,delta:10}});
    const thermal=V.field(hot,V.cpu(hot,undefined,1e-6,4000));
    row.hot10K={um:thermal.flex,peak:thermal.peak,residual:thermal.norm};
  }
  results.push(row);
  console.log(JSON.stringify(row));
}
assert.ok(results.length);
require("node:fs").writeFileSync("build/carrier_results.json",JSON.stringify(results,null,2)+"\n");
