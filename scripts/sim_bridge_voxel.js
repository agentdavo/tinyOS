// SPDX-License-Identifier: MIT OR Apache-2.0
// One YZ web. Compare a knee and bore variations at identical mesh pitch.
const V=require("../machines/voxel.js"), assert=require("node:assert/strict");
function prism(path,t=12) {
  // Triangulate each face, including the aperture. Units are tenths of mm.
  const T=require("../machines/vendor/three.min.js"), p=new T.Shape();
  path.forEach(([y,z],i)=>i?p.lineTo(y,z):p.moveTo(y,z));
  const hole=new T.Path();
  hole.absarc(366,552,r,0,Math.PI*2,true);
  p.holes.push(hole);
  const a=new T.ExtrudeGeometry(p,{depth:t,bevelEnabled:false,curveSegments:36}).attributes.position;
  return {p:Array.from(a.array,(_,i)=>10*a.array[i-i%3+[2,0,1][i%3]]),t:Array.from({length:a.count},(_,i)=>i)};
}
let r;
// The diagonal is an upper bound. The step and upper backing plate would
// need matching changes to clear it. Test a deeper central bay separately.
const maps=[];
const lower = process.argv.includes("--lower");
const cases = lower ? [[30,0,0,0],[30,0,8,0],[30,20,8,0],[30,20,8,12],[30,0,0,12]] :
  [[38,0],[30,0],[38,20],[42,0]];
for (const h of lower ? [2] : [5,2]) for (const [radius,knee,rise=0,drop=0] of cases) {
  r=radius;
  const shape=prism([[235,458-drop],[426,458-drop],[426,642+rise],[305,642+rise],...(knee?[[305,482+knee],[305-knee,482]]:[[305,482]]),[235,482]]);
  const m=V.mesh("web",h,{shapes:[shape]},1,{lower});
  const f=V.field(m,V.cpu(m,undefined,.0003,3500));
  console.log({h,r,knee,rise,drop,cells:m.cells.length,kg:f.mass,flex:f.flex,peak:f.peak,residual:f.norm});
  if(lower && (!rise || drop))maps.push({m,f,rise,knee,drop});
  assert.ok(f.flex>0 && f.norm<.001);
}

// Project maximum cell-centre von Mises stress through the web, one scale.
if(lower){
  const palette=["#132644","#164368","#116581","#118691","#29a496","#91c879","#edda63","#ffa24d","#e5493c"];
  let svg='<svg xmlns="http://www.w3.org/2000/svg" width="1440" height="670" viewBox="0 0 1440 670"><rect width="1440" height="670" fill="#f3f6f8"/><g font-family="Segoe UI,Arial,sans-serif" fill="#19354a">';
  const label=(x,y,size,t,w=400)=>svg+='<text x="'+x+'" y="'+y+'" font-size="'+size+'" font-weight="'+w+'">'+t+'</text>';
  label(48,56,32,"Lower X rail • YZ web under 1 kN",700);
  label(48,92,20,"Peak stress through 12 mm of steel   /   2 mm voxels   /   rear edge fixed   /   force along Y");
  for(const [i,{m,f,rise,knee,drop}] of maps.entries()){
    const x=48+i*466;
    label(x,150,23,["Current web","Deeper + chamfer + taller","12 mm deeper only"][i],600);
    const cells=new Map(),paths=palette.map(()=>"");
    m.cells.forEach((k,j)=>{
      const key=[Math.round(m.Y(k)),Math.round(m.Z(k))].join(",");
      cells.set(key,Math.max(cells.get(key)||0,1000*f.stress[j]));
    });
    for(const [key,v] of cells){
      const [y,z]=key.split(",").map(Number);
      paths[Math.min(8,Math.floor(v))]+="M"+(x+(y-235)*1.8).toFixed(1)+" "+(176+(650-z-2)*1.8).toFixed(1)+"h3.65v3.65h-3.65Z";
    }
    paths.forEach((d,j)=>svg+='<path d="'+d+'" fill="'+palette[j]+'" shape-rendering="crispEdges"/>');
    label(x,586,20,(f.flex*1000).toFixed(2)+" µm   /   "+(1000*f.peak).toFixed(2)+" MPa peak",600);
  }
  label(48,644,18,"von Mises  ·  MPa");
  palette.forEach((c,j)=>{svg+='<rect x="'+(215+j*47)+'" y="624" width="47" height="26" fill="'+c+'"/>';label(220+j*47,619,14,j);});
  label(700,644,17,"Isolated rib estimates. Plate joints and weld stresses excluded.");
  require("node:fs").writeFileSync("machines/gantry_web.svg",svg+"</g></svg>\n");
}
