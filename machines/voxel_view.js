// SPDX-License-Identifier: MIT OR Apache-2.0
"use strict";
(() => {
  const stamp=new URL(document.currentScript.src).search;
  const $=id=>document.getElementById(id);
  const notes={
    ram:"Nose end loaded within R72. Two 30 mm rail lands fixed over the four 131.5 mm block footprints. Housing, rails and fastener compliance excluded.",
    floor:"C seat loaded directly in shear within R100. Both long edges fixed at Y ±65. No bearing overturning moment or rotary drive.",
    backer:"One slotted backer. Saddle face fixed, force shared over both guide block lands. No individual bolt loads.",
    bar:"20 × 20 × 60 mm in Z tension. Symmetry constraints on X0 and Y0, Z0 restrained axially. Exact stiffness 1,400 N/µm."
  };
  const canvas=$("scene"), renderer=new THREE.WebGLRenderer({canvas,antialias:true});
  renderer.setPixelRatio(Math.min(devicePixelRatio,2));
  const scene=new THREE.Scene(),camera=new THREE.PerspectiveCamera(33,1,1,15000);
  camera.up.set(0,0,1);
  const orbit=new THREE.OrbitControls(camera,canvas);
  scene.background=new THREE.Color(0xe6ecec);
  scene.add(new THREE.HemisphereLight(0xffffff,0xbac9ce,.95));
  const sun=new THREE.DirectionalLight(0xffffff,.45);
  sun.position.set(500,-600,1000);scene.add(sun);
  const palette=["#224a88","#138fa4","#6fbf85","#f7c448","#db4c30"].map(c=>new THREE.Color(c));
  const fixture=[0x9ba9b3,0x164277,0xf2772d].map(c=>new THREE.Color(c));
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
    const dir=$("kind").value==="backer"?[.45,-1,.27]:[.9,-1.4,.9];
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
    const last=Math.max(2,Math.ceil((ny-4)*cut/100)+1);
    const faces=[];
    for(let i=0;i<cells.length;i++) {
      const k=cells[i],y=Math.floor(k/nx)%ny;
      if(y>last)continue;
      for(let a=0;a<3;a++)for(let s=0;s<2;s++) {
        if(!grid[k+step[a]*(2*s-1)] || (a===1 && s===1 && y===last))faces.push(i*6+a*2+s);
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
  const showing=()=>field && $("display").value!=="fixtures";
  const bound=()=>field && ($("display").value==="peak"?field.peak:field.p99);
  function paint(){
    if(!mesh)return;
    const col=mesh.geometry.attributes.color, c=new THREE.Color();
    for(let i=0;i<cellIds.length;i++){
      const id=cellIds[i];
      if(showing()){
        const t=Math.min(4,4*field.stress[id]/bound()),j=Math.min(3,Math.floor(t));
        c.copy(palette[j]).lerp(palette[j+1],t-j);
      }else c.copy(fixture[model.marks[id]]);
      for(let j=0;j<6;j++)col.setXYZ(i*6+j,c.r,c.g,c.b);
    }
    col.needsUpdate=true;render();readout();
  }
  function readout(){
    const f=+$("force").value;
    $("load").textContent=f+" N";$("cutLabel").textContent=cut+"%";
    $("motion").textContent=field?(field.flex*f).toPrecision(4)+" µm":"—";
    $("rate").textContent=field?(1/field.flex).toPrecision(4)+" N/µm":"—";
    $("peak").textContent=field?(field.peak*f).toPrecision(4)+" MPa":"—";
    $("key").hidden=!!showing();$("stressKey").hidden=!showing();
    if(field)$("limit").textContent=(bound()*f).toPrecision(3)+($("display").value==="stress"?" +":"");
    $("probe").textContent=picked==null?"Drag to rotate · scroll to zoom · click a cell to inspect":
      position(model.cells[picked]).map((v,j)=>"XYZ"[j]+" "+(v+model.h/2).toFixed(1)).join("  ")+
      (field?" mm · "+(field.stress[picked]*f).toPrecision(4)+" MPa":" mm");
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
    $("axis").disabled=kind==="bar";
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
        model=d;$("grid").textContent=d.h+" mm · "+d.cells.length.toLocaleString()+" cells · "+(d.N-1).toLocaleString()+" nodes";
        $("progress").textContent=d.backend+" · solving…";
        surface();fit();return;
      }
      $("progress").textContent=d.backend+" · "+d.it+" iterations · relative residual "+d.norm.toExponential(2);
      if(d.stress){
        field=d;const sorted=d.stress.slice().sort();field.p99=sorted[Math.floor(.99*sorted.length)]||field.peak;
        stop();paint();
      }
    };
    worker.postMessage({kind:$("kind").value,h:+$("pitch").value,axis:+$("axis").value,engine:$("backend").value});
  }
  for(const id of ["kind","axis","pitch","backend"])$(id).onchange=reset;
  $("run").onclick=run;$("stop").onclick=()=>{stop();$("progress").textContent="Cancelled";};
  $("reset").onclick=fit;$("display").onchange=paint;$("force").oninput=readout;
  $("cut").oninput=()=>{cut=+$("cut").value;readout();};
  $("cut").onchange=surface;
  const query=new URLSearchParams(location.search);
  if(Object.hasOwn(notes,query.get("part")))$("kind").value=query.get("part");
  if(query.get("pitch")==="2.5")$("pitch").value="2.5";
  if(query.get("axis")==="Y")$("axis").value="1";
  if(["CPU","WebGPU"].includes(query.get("engine")))$("backend").value=query.get("engine");
  run();
})();
