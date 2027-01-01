// SPDX-License-Identifier: MIT OR Apache-2.0
"use strict";
(() => {
  const stamp=new URL(document.currentScript.src).search;
  const $=id=>document.getElementById(id);
  const seat="Right A seat, four load patches with a 210 mm lever. ";
  const bay=seat+"Cut faces fixed at Y −150, +120 and Z −300. Compare bays at equal pitch.";
  const bed=seat+"Six fixed Ø90 footprints. Optional bonded fill. No foot springs. Use a seat bay for 2 or 2.5 mm.";
  const notes={
    "bed-fork":seat+"500 mm fork bed. Six compliant supports at X +/-340 and Y -260, 185, 630 mm. The nominal spring is 1,000 N/µm per full disk per axis. The optional fill follows the actual cavities above the fork lanes.",
    "bed-fork-bay":bay+" 500 mm integrated fork bed.",
    "bed-bay":bay,"bed-r15-bay":bay,"bed-r15":bed,"bed-old-bay":bay,bed,"bed-old":bed,
    coupon:"One quarter of a 120 × 120 × 200 mm box, 15 mm walls. Axial load and mass shown for the quarter. Symmetry at X0 and Y0. Z0 fixed axially.",
    ram:"Nose end loaded within R72. Two 30 mm rail lands fixed over the four 131.5 mm block footprints. Housing, rails and fastener compliance excluded.",
    floor:"C seat loaded directly in shear within R100. Both long edges fixed at Y ±65. No bearing overturning moment or rotary drive.",
    backer:"One slotted backer. Saddle face fixed, force shared over both guide block lands. No individual bolt loads.",
    bar:"20 × 20 × 60 mm in Z tension. Symmetry constraints on X0 and Y0, Z0 restrained axially. At 210 GPa expect 1,400 N/µm."
  };
  for(const model of ["ram-mounted","ram-feed","ram-stock","ram-thick","ram-solid","ram-even","ram-trial"])notes[model]=notes.ram+" Merged solid. Compare the welded shapes at identical pitch.";
  const labels={E:"E · MPa",nu:"Poisson ratio",rho:"Density · kg/m³",alpha:"CTE · µm/m·K",zeta:"Damping ratio",delta:"ΔT · °C"};
  const hasCore=()=>["coupon","bed-fork","bed","bed-old","bed-r15"].includes($("kind").value);
  const coupled=()=>$("study").value!=="load";
  function inputs(group,values){
    const root=$(group+"Inputs");
    root.replaceChildren(group==="steel"?"Steel":"Fill");
    for(const [key,title] of Object.entries(labels)){
      const label=document.createElement("label"), input=document.createElement("input");
      input.type="number";input.step="any";input.id=group+key;input.value=values[key];
      input.oninput=reset;
      label.append(title,input);root.append(label);
    }
  }
  function options(){
    const read=group=>Object.fromEntries(Object.keys(labels).map(k=>[k,$(group+k).valueAsNumber]));
    return {steel:read("steel"),fill:hasCore()&&$("fill").value?read("fill"):null,
      pocket:$('pocket').value,thermal:coupled(),force:$("study").value==="thermal"?0:+$("force").value};
  }
  function properties(){
    const {steel,fill}=options();
    $("core").hidden=!hasCore();
    $("fillInputs").hidden=!fill;
    $("forceRow").hidden=$("study").value==="thermal";
    $("steeldelta").parentNode.hidden=$("filldelta").parentNode.hidden=!coupled();
    const whole=$("kind").value!=="coupon";
    $("region").hidden=!fill||!whole||$("kind").value==="bed-fork";
    const length=whole?{all:.593,front:.249,rear:.199,both:.46}[$("pocket").value]:.2;
    const gap=fill?(fill.alpha*fill.delta-steel.alpha*steel.delta)*length:0;
    $("mismatch").textContent=fill&&$("kind").value!=="bed-fork"&&coupled()&&Number.isFinite(gap)?
      "Free differential growth over "+Math.round(1000*length)+" mm  ·  "+gap.toFixed(2)+" µm (fill minus steel)":"";
    $("rateName").textContent=coupled()?"Max cell motion":"Local stiffness";
  }
  inputs("steel",VoxelMaterials.steel);
  inputs("fill",VoxelMaterials.fill.mineral);
  const canvas=$("scene"), renderer=new THREE.WebGLRenderer({canvas,antialias:true});
  renderer.setPixelRatio(Math.min(devicePixelRatio,2));
  const scene=new THREE.Scene(),camera=new THREE.PerspectiveCamera(33,1,1,15000);
  camera.up.set(0,0,1);
  const orbit=new THREE.OrbitControls(camera,canvas);
  scene.background=new THREE.Color(0xe6ecec);
  scene.add(new THREE.HemisphereLight(0xffffff,0xbac9ce,.95));
  const sun=new THREE.DirectionalLight(0xffffff,.45);
  sun.position.set(500,-600,1000);scene.add(sun);
  const palette=["#303438","#785039","#ff870e","#ffe52b","#ee1a11"].map(c=>new THREE.Color(c));
  const fixture=[0x9ba9b3,0x164277,0xf2772d,0x157a77].map(c=>new THREE.Color(c));
  let model,field,worker,mesh,cellIds,picked,cut=100;
  const material=new THREE.MeshLambertMaterial({vertexColors:true,side:THREE.DoubleSide});
  const render=()=>renderer.render(scene,camera);
  orbit.addEventListener("change",render);
  function resize(){
    const w=canvas.clientWidth,h=canvas.clientHeight;
    renderer.setSize(w,h,false);camera.aspect=w/h;camera.updateProjectionMatrix();render();
  }
  new ResizeObserver(resize).observe($("stage"));resize();
  function fit(){
    if(!model)return;
    const {origin,nx,ny,nz,h}=model;
    const size=new THREE.Vector3(nx,ny,nz).multiplyScalar(h);
    orbit.target.copy(size).multiplyScalar(.5).add(new THREE.Vector3(...origin));
    const dir=$("kind").value.startsWith("bed")?[1,-.26,.28]:$("kind").value==="backer"?[.45,-1,.27]:[.9,-1.4,.9];
    camera.position.set(...dir).normalize().multiplyScalar(size.length()*2.08/Math.min(camera.aspect,1)).add(orbit.target);
    orbit.update();render();
  }
  function clear(){
    if(mesh){scene.remove(mesh);mesh.geometry.dispose();mesh=null;}
    picked=null;render();
  }
  function position(k) {
    const {origin:o,nx,ny,h}=model;
    return [k%nx,Math.floor(k/nx)%ny,Math.floor(k/(nx*ny))].map((v,j)=>o[j]+h*v);
  }
  // Only exposed quads are uploaded. A section reveals interior cell values.
  function surface() {
    clear();
    if(!model)return;
    const {cells,grid,nx,ny,h}=model,step=[1,nx,nx*ny];
    const axis=$("kind").value.startsWith("bed")?0:1;
    const last=Math.max(2,Math.ceil(((axis?ny:nx)-4)*cut/100)+1);
    const faces=[];
    for(let i=0;i<cells.length;i++) {
      const k=cells[i],y=axis?Math.floor(k/nx)%ny:k%nx;
      if(y>last)continue;
      for(let a=0;a<3;a++)for(let s=0;s<2;s++) {
        if(!grid[k+step[a]*(2*s-1)] || (a===axis && s===1 && y===last))faces.push(i*6+a*2+s);
      }
    }
    const g=new THREE.BufferGeometry(),points=new Float32Array(faces.length*18);
    cellIds=new Uint32Array(faces.length);
    faces.forEach((q,i)=>{
      const cell=Math.floor(q/6),a=Math.floor(q%6/2),s=q%2;
      const p=position(cells[cell]);cellIds[i]=cell;
      const order=s?[0,1,3,0,3,2]:[0,2,3,0,3,1];
      order.forEach((v,j)=>{
        const t=i*18+3*j;
        points[t+a]=p[a]+s*h;
        points[t+(a+1)%3]=p[(a+1)%3]+(v&1)*h;
        points[t+(a+2)%3]=p[(a+2)%3]+(v>>1)*h;
      });
    });
    g.setAttribute("position",new THREE.BufferAttribute(points,3));
    g.setAttribute("color",new THREE.BufferAttribute(new Float32Array(points.length),3));
    g.computeVertexNormals();mesh=new THREE.Mesh(g,material);scene.add(mesh);paint();
  }
  const showing=()=>field && !["fixtures","materials"].includes($("display").value);
  const displacement=()=>$("display").value==="motion";
  const specific=()=>$("display").value==="specific";
  const factor=()=>field?.thermal?1:+$("force").value;
  const bound=()=>field && (specific()?field.energy99:displacement()?field.maxMotion:+$("redMPa").value>0?+$("redMPa").value/factor():$("display").value==="peak"?field.peak:field.p99);
  function paint(){
    if(!mesh)return;
    const col=mesh.geometry.attributes.color, c=new THREE.Color();
    for(let i=0;i<cellIds.length;i++){
      const id=cellIds[i];
      if(showing()){
        const t=Math.min(4,4*(specific()?field.specific:displacement()?field.motion:field.stress)[id]/(bound()||1)),j=Math.min(3,Math.floor(t));
        c.copy(palette[j]).lerp(palette[j+1],t-j);
      }else {
        const mark=$("display").value==="materials"?0:model.marks[id];
        c.copy(fixture[mark || (model.grid[model.cells[id]]===2?3:0)]);
      }
      for(let j=0;j<6;j++)col.setXYZ(i*6+j,c.r,c.g,c.b);
    }
    col.needsUpdate=true;render();readout();
  }
  function readout(){
    const f=+$("force").value;
    $("load").textContent=f+" N";$("cutLabel").textContent=cut+"%";
    $("extra").textContent=field?"Grid mass "+field.mass.toFixed(2)+" kg"+(field.thermal?" · signed motion at the load point":
      " · energy-weighted damping "+(100*field.damping).toFixed(2)+"% · static strain weighting only"):"";
    $("redMPa").parentElement.hidden=specific()||displacement();
    $("legendTitle").textContent=specific()?"Elastic energy per mass · J/kg":displacement()?"Cell-centre displacement · µm":"Cell-centre von Mises stress · MPa";
    $("key").textContent=$("display").value==="materials"?"Grey steel · teal fill":"Dark blue supports · orange reference patches · grey steel · teal fill";
    $("motion").textContent=field?(field.flex*factor()).toPrecision(4)+" µm":"—";
    $("rate").textContent=field?(field.thermal?field.maxMotion.toPrecision(4)+" µm":(1/field.flex).toPrecision(4)+" N/µm"):"—";
    $("peak").textContent=field?(field.peak*factor()).toPrecision(4)+" MPa":"—";
    $("key").hidden=!!showing();$("stressKey").hidden=!showing();
    if(field)$("limit").textContent=(bound()*factor()**(specific()?2:1)).toPrecision(3)+($("display").value==="stress"?" +":"");
    $("probe").textContent=picked==null?"Drag to rotate · scroll to zoom · click a cell to inspect":
      position(model.cells[picked]).map((v,j)=>"XYZ"[j]+" "+(v+model.h/2).toFixed(1)).join("  ")+
      " mm · "+(model.grid[model.cells[picked]]===2?"fill":"steel")+
      (field?" · "+(field.stress[picked]*factor()).toPrecision(4)+" MPa · "+(field.motion[picked]*factor()).toPrecision(3)+" µm · "+(field.specific[picked]*factor()**2).toPrecision(3)+" J/kg"+
      " · rotation XYZ "+[0,1,2].map(j=>(field.rotation[3*picked+j]*factor()).toPrecision(3)).join(" / ")+" µrad":"");
  }
  let down;
  canvas.addEventListener("pointerdown",e=>{down=[e.clientX,e.clientY];});
  canvas.addEventListener("pointerup",e=>{
    if(!mesh||!down||Math.hypot(e.clientX-down[0],e.clientY-down[1])>4)return;
    const r=canvas.getBoundingClientRect(),ray=new THREE.Raycaster();
    ray.setFromCamera({x:(e.clientX-r.left)/r.width*2-1,y:1-(e.clientY-r.top)/r.height*2},camera);
    const hit=ray.intersectObject(mesh,false)[0];
    picked=hit?cellIds[Math.floor(hit.faceIndex/2)]:null;readout();
  });
  function stop(){
    worker?.terminate();worker=null;$("stop").disabled=true;$("run").disabled=false;
  }
  function reset(){
    stop();clear();model=null;field=null;
    const kind=$("kind").value;
    properties();
    $("axis").disabled=kind==="bar"||kind==="coupon";
    $("pitch").disabled=kind.startsWith("bed")&&!kind.endsWith("-bay");
    if($("pitch").disabled)$("pitch").value="5";
    $("sliceAxis").textContent=kind.startsWith("bed")?"X":"Y";
    $("fixture").textContent=notes[kind];$("error").textContent="";
    $("name").textContent=$("kind").selectedOptions[0].text;
    $("grid").textContent="";$("progress").textContent="Ready to solve";
    readout();
  }
  function run(){
    reset();$("stop").disabled=false;$("run").disabled=true;
    $("progress").textContent="Building the grid…";
    const fail=msg=>{stop();$("error").textContent=msg;$("progress").textContent="No solution";};
    try{worker=new Worker("voxel_worker.js"+stamp);}
    catch(e){fail("Serve via HTTP or HTTPS to start the worker. "+e.message);return;}
    worker.onerror=e=>fail(e.message||"The worker could not load.");
    worker.onmessage=({data:d})=>{
      if(d.error){fail(d.error);return;}
      if(d.cells){
        model=d;$("grid").textContent=d.h+" mm · "+d.cells.length.toLocaleString()+" cells · "+(d.N-1).toLocaleString()+" nodes · "+d.dofs.toLocaleString()+" free DOF";
        $("progress").textContent=d.backend+" · solving…";
        surface();fit();return;
      }
      $("progress").textContent=d.backend+" · "+d.it+" iterations · relative residual "+d.norm.toExponential(2);
      if(d.stress){
        field=d;const density=d.specific.slice().sort();field.energy99=density[Math.floor(.99*density.length)]||density.at(-1);
        const sorted=d.stress.slice().sort();field.p99=sorted[Math.floor(.99*sorted.length)]||field.peak;
        stop();paint();
      }
    };
    worker.postMessage({kind:$("kind").value,h:+$("pitch").value,axis:+$("axis").value,engine:$("backend").value,options:options()});
  }
  for(const id of ["kind","axis","pitch","backend","study"])$(id).onchange=reset;
  $("run").onclick=run;$("stop").onclick=()=>{stop();$("progress").textContent="Cancelled";};
  $("reset").onclick=fit;$("display").onchange=paint;$("redMPa").oninput=paint;$("force").oninput=()=>coupled()?reset():+$("redMPa").value>0?paint():readout();
  $("pocket").onchange=reset;
  $("fill").onchange=()=>{if($("fill").value)inputs("fill",VoxelMaterials.fill[$("fill").value]);reset();};
  $("cut").oninput=()=>{cut=+$("cut").value;readout();};
  $("cut").onchange=surface;
  const query=new URLSearchParams(location.search);
  if(Object.hasOwn(notes,query.get("part")))$("kind").value=query.get("part");
  if($("kind").value==="coupon"){
    $("properties").open=true;$("fill").value="mineral";$("study").value="thermal";
  }
  if(["2","2.5"].includes(query.get("pitch")))$("pitch").value=query.get("pitch");
  if(query.get("axis")==="Y")$("axis").value="1";
  if(["CPU","WebGPU"].includes(query.get("engine")))$("backend").value=query.get("engine");
  run();
})();
