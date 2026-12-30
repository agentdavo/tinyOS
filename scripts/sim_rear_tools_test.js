// SPDX-License-Identifier: MIT OR Apache-2.0
// Read the default inventory without changing the live controller.
"use strict";
const A=require("node:assert/strict"), fs=require("node:fs");
global.THREE=require("../machines/vendor/three.min.js");
const T=require("../machines/sim_tools.js");
const mat=new THREE.MeshBasicMaterial(), maker=T.meshes(new Proxy({},{get:()=>mat}));
A.equal(T.PSC.flange,40);
A.equal(T.pockets.length,28);
const tools=T.pockets.map((q,i)=>{
  if(!q)return null;
  const item=T.library[q.id],g=maker.build(item,q.ext);
  g.updateMatrixWorld(true);
  let radius=0,length=0,left=0,right=0;
  const a=3*Math.PI/4;
  g.traverse(o=>{
    if(!o.isMesh)return;
    const p=o.geometry.attributes.position;
    for(let j=0;j<p.count;j++){
      const v=new THREE.Vector3().fromBufferAttribute(p,j).applyMatrix4(o.matrixWorld);
      const along=v.x*Math.cos(a)-v.y*Math.sin(a);
      left=Math.max(left,-along);right=Math.max(right,along);
      radius=Math.max(radius,Math.hypot(v.x,v.y));
      length=Math.max(length,-v.z);
    }
  });
  return {left,right,slot:i+1,name:item.name,extension:q.ext,gauge:item.length+q.ext,
    depth:Math.ceil(Math.max(length,item.length+q.ext)*100)/100,
    radius:Math.ceil(radius*100)/100};
});
const result={tools,loaded:tools.filter(Boolean).length};
A.equal(result.loaded,26);
A.equal(tools[24],null); A.equal(tools[26],null);
for(let i=0;i<tools.length;i++){
  const t=tools[i];
  if(!t)continue;
  const a=tools[(i+27)%28],b=tools[(i+1)%28];
  if(t.radius*2>60)A.ok(!a&&!b,'isolate '+t.name);
  t.tangentGap=+(63.5-t.right-(b?.left||0)).toFixed(2);
  // Empty pockets still have their sleeves above the gauge plane.
  t.sideGap=+(63.5-t.radius-Math.max(a?.radius||0,b?.radius||0)).toFixed(2);
  A.ok(t.sideGap>0 && t.tangentGap>=5);
  A.ok(t.depth<230);
  if(t.sideGap<5)t.review="Check orientation and runout";
  A.ok(t.radius+98+5<=144);
}
console.log(result.loaded,Math.max(...tools.map(t=>t?.depth||0)),tools.filter(t=>t?.review).map(t=>t.slot));
if(process.argv[2])fs.writeFileSync(process.argv[2],JSON.stringify(result,null,2));
