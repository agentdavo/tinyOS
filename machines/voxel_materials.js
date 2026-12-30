// SPDX-License-Identifier: MIT OR Apache-2.0
"use strict";
// E in MPa, density in kg/m³, alpha in micrometres per metre per K.
// zeta is an assumed damping ratio. These are screening inputs only.
const VoxelMaterials = {
  steel:{E:210000,nu:.30,rho:7850,alpha:11.5,zeta:.002,delta:10},
  fill:{
    mineral:{E:35000,nu:.22,rho:2350,alpha:12,zeta:.012,delta:10},
    matched:{E:42500,nu:.22,rho:2350,alpha:12,zeta:.012,delta:10},
    epoxy:{E:35000,nu:.22,rho:2300,alpha:17,zeta:.005,delta:10},
    elastomer:{E:50,nu:.43,rho:1100,alpha:140,zeta:.05,delta:10}
  },
  validate(m) {
    for(const [key,low,high] of [["E",1,400000],["nu",0,.475],["rho",10,30000],
        ["alpha",0,400],["zeta",0,.5],["delta",-80,80]]){
      if(!Number.isFinite(m[key])||m[key]<low||m[key]>high)throw Error("Check material input "+key);
    }
  }
};
if(typeof module!=="undefined")module.exports=VoxelMaterials;
