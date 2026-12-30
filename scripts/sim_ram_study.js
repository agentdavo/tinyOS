// SPDX-License-Identifier: MIT OR Apache-2.0
"use strict";
const V=require("../machines/voxel"),parts=require("../machines/voxel_ram");
for(const name of Object.keys(parts)){
  for(const axis of [0,1]){
    const m=V.mesh("ram-"+name,Number(process.argv[2]||5),{base:parts[name]},axis);
    const field=V.field(m,V.cpu(m));
    if(!(field.flex>0&&field.norm<.00105))throw Error("Unconverged ram study");
    console.log(name,axis,parts[name].kg,field.mass,field.flex*1000,field.norm);
  }
}
