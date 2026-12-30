// SPDX-License-Identifier: MIT OR Apache-2.0
"use strict";
(()=>{
  const revision=new URL(document.currentScript.src).search;
  const $=id=>document.getElementById(id),num=id=>Number($(id).value);
  const labels={mounted:"16 mm · joints · indexed",free:"16 mm · joints · A released",full:"12 mm · bonded reference",released:"12 mm · bonded · A released",empty:"R20T · empty",upper:"R20T · upper only",
    lower:"R20T · lower only",fine:"R20T · finer mesh",r15:"R15 · both levels",raised:"R20T · Z +185",trial:"Ram · upper ports",solid:"Ram · solid 15 mm",even:"16 mm · bonded reference"};
  const {rows,reference}=MillStudy,shaft=reference.psc40;
  const td=values=>values.map(v=>"<td>"+v+"</td>").join("");
  const fmt=(x,n=2)=>x.toFixed(n),pct=x=>fmt(100*x)+"%";
  const option=(id,value,label)=>$(id).add(new Option(label,value));
  for(const r of rows)option("case",r.case,labels[r.case]);
  const focusCase=new URLSearchParams(location.search).get("case");
  if(rows.some(r=>r.case===focusCase))$("case").value=focusCase;
  let row,model,mode,axis,study,f,thermal,active,serial=0;
  function update(resetMode=false){
    const loss=Object.fromEntries(Object.keys(Assembly.defaultLoss).map(k=>[k,num(k)/100]));
    axis=num("axis");study=$("study").value;f=num("frequency");
    thermal=["gravity","base","head","table","offset"].map(num);
    const models=rows.map(r=>Assembly.model(r,axis,shaft,loss));
    const common=Math.min(...models.map(m=>m.limit));
    row=rows[$("case").selectedIndex];model=models[$("case").selectedIndex];
    const {peak,points}=model.sweep();
    if(resetMode){
      $("mode").replaceChildren();
      for(const m of model.modes)option("mode",m.index,"#"+(1+m.index)+" · "+fmt(m.hz,1)+" Hz");
      $("mode").value=model.modes.filter(m=>m.hz<=model.limit).sort((a,b)=>b.peak-a.peak)[0].index;
    }
    mode=model.modes[num("mode")];
    if(study==="frequency")mode=model.modes.reduce((best,m)=>Math.abs(m.hz-f)<Math.abs(best.hz-f)?m:best);
    $("modeRow").hidden=study!=="mode";
    $("thermal").open=study==="static";
    $("stiff").textContent=fmt(1000/model.at(0).value)+" N/µm";
    const q=["mounted","free"].includes(row.case)?reference[row.case==="free"?"released":"clamped"]["120"][axis]:row.quadratic?.[axis];
    $("ref").textContent=q?fmt(1/(1/q+1/(axis===2?shaft.along:shaft.side)))+" N/µm":"—";
    $("first").textContent=fmt(model.modes[0].hz,1)+" Hz";
    $("weak").textContent=fmt(1000/peak.value)+" N/µm";
    $("meta").textContent=row.dofs.toLocaleString()+" degrees of freedom · "+row.elements.toLocaleString()+" elements · "+
      row.size+" mm mesh limit · "+fmt(Object.values(row.kg).reduce((s,v)=>s+v),1)+" kg in solid parts. Reaction height "+(120+row.lift)+" mm.";
    const at=model.at(f);
    $("response").textContent="Peak "+fmt(peak.value,1)+" µm/kN at "+fmt(peak.f,1)+" Hz. "+
      (f>model.limit?"Selected order exceeds the reliable plotting band.":fmt(f,1)+" Hz gives "+fmt(at.value,1)+" µm/kN, "+
      fmt(at.phase,1)+"° phase and "+fmt(at.value*Math.abs(num("force"))/1000)+" µm amplitude.");
    const offset=row.static.map(r=>thermal.reduce((s,x,i)=>s+x*r[3+i],0));
    $("drift").textContent=study==="static"?"Gravity and thermal drift XYZ "+offset.map(x=>fmt(x)).join(" / ")+
      " µm. With force "+offset.map((x,i)=>fmt(x+model.at(0).re[i]*num("force"))).join(" / ")+" µm.":"";
    $("budget").textContent="20 N/µm static goal = 50 µm/kN. Current linear estimate "+fmt(model.at(0).value,1)+" µm/kN. The quadratic check takes precedence for design decisions.";
    const energy=study==="static"?row.parts[axis]:mode.energy;
    const ranked=Object.entries(energy).sort((a,b)=>b[1]-a[1]);
    $("energyTitle").textContent=study==="static"?"Static strain energy · force only":"Mode "+(mode.index+1)+" · strain energy";
    $("energy").innerHTML=ranked.filter(([,v])=>v>=.001).map(([name,v])=>'<div class="energy"><span>'+name+
      '</span><b style="width:'+100*v/ranked[0][1]+'%"></b><span>'+pct(v)+'</span></div>').join("");
    $("decay").textContent=study==="static"?"Structural load path only, excluding the shaft spring.":fmt(mode.hz,1)+" Hz · ζ "+pct(mode.z)+
      " · "+fmt(mode.decay,3)+" s to 10% amplitude. Bars relative to the largest contribution.";
    $("cases").innerHTML=rows.map((r,i)=>{
      const m=models[i],p=m.sweep(common).peak,n=m.modes.reduce((a,b)=>Math.abs(a.hz-p.f)<Math.abs(b.hz-p.f)?a:b);
      return '<tr class="'+(r===row?"active":"")+'">'+td(['<button data-case="'+r.case+'">'+labels[r.case]+'</button>',
        fmt((r.kg.lower||0)+(r.kg.upper||0),1),fmt(m.modes[0].hz,1),fmt(1000/m.at(0).value),r.quadratic?fmt(1/(1/r.quadratic[axis]+1/(axis===2?shaft.along:shaft.side))):
        ["mounted","free"].includes(r.case)?fmt(1/(1/reference[r.case==="free"?"released":"clamped"][120][axis]+1/(axis===2?shaft.along:shaft.side))):"—",fmt(p.value,1),fmt(p.f,1),fmt(100*n.z,3),fmt(n.decay,3)])+"</tr>";
    }).join("");
    $("common").textContent="Common comparison band 0–"+common+" Hz. ¹ Damping and decay for the nearest mode. Full chart uses 80% of the highest solved frequency in each case. Raised Z changes the table lever as well as the ram position.";
    $("orders").innerHTML=Array.from({length:7},(_,k)=>{
      const hz=num("rpm")*(k?k*num("edges"):1)/60;
      const label=k?k+"× edges":"1× spindle";
      if(hz>model.limit)return "<tr>"+td([label,fmt(hz)])+'<td colspan="4">Outside analysis band</td></tr>';
      const near=model.modes.reduce((a,b)=>Math.abs(a.hz-hz)<Math.abs(b.hz-hz)?a:b);
      const response=model.at(hz).value;
      return '<tr class="'+(study==="frequency"&&Math.abs(hz-f)<.001?"active":"")+'">'+td([label,
        '<button data-hz="'+fmt(hz,3)+'">'+fmt(hz)+'</button>',fmt(near.hz),fmt(Math.abs(hz-near.hz)),fmt(response),fmt(response/100,3)])+"</tr>";
    }).join("");
    $("modes").innerHTML=model.modes.map(m=>'<tr class="'+(m===mode?"active":"")+'">'+td(['<button data-mode="'+m.index+'">#'+(m.index+1)+'</button>',
      fmt(m.hz,2),fmt(100*m.z,3),fmt(m.decay,3),fmt(m.peak,2),Object.entries(m.energy).sort((a,b)=>b[1]-a[1])[0][0],
      Math.round(60*m.hz/num("edges")/num("order"))])+"</tr>").join("");
    const hi=Math.ceil(Math.log10(Math.max(10,peak.value))),x=h=>55+690*h/model.limit,y=v=>15+205*(hi-Math.log10(Math.max(.1,v)))/(hi+1);
    let paths="";
    for(let j=-1;j<=hi;j++)paths+='<path d="M55 '+y(10**j)+'h690"/><text x="47" y="'+(y(10**j)+5)+'" text-anchor="end">'+10**j+'</text>';
    for(let j=0;j<=model.limit;j+=Math.ceil(model.limit/400)*50)paths+='<path d="M'+x(j)+' 15v205"/><text x="'+x(j)+'" y="242" text-anchor="middle">'+j+'</text>';
    const line=(h,c)=>h<=model.limit?'<path stroke="'+c+'" stroke-width="2" stroke-dasharray="5 4" d="M'+x(h)+' 15v205"/>':"";
    $("chart").innerHTML='<g stroke="#d8e2e3">'+paths+'</g><polyline fill="none" stroke="#007674" stroke-width="2" points="'+
      points.map(p=>fmt(x(p.f))+","+fmt(y(p.value))).join(" ")+'"/>'+line(num("target"),"#667b91")+line(f,"#d36522");
    if(!row.field){
      const ref=models[0].sweep(model.limit);
      const compare=$("chart").cloneNode(true);
      compare.removeAttribute("id");
      compare.querySelector("polyline").insertAdjacentHTML("beforebegin",'<polyline fill="none" stroke="#8b9bb5" stroke-width="2" points="'+
        ref.points.filter(p=>p.f<=models[0].limit).map(p=>fmt(x(p.f))+","+fmt(Math.max(15,y(p.value)))).join(" ")+'"/>');
      $("compare").replaceChildren(compare);
      const caption=document.createElement("p");
      caption.textContent="Teal · "+labels[row.case]+"   /   Grey · 16 mm with joints. Relative compliance in µm/kN vs Hz. "+$("response").textContent;
      $("compare").append(caption);
    }
    requestField();
  }
  $("orders").onclick=e=>{
    if(e.target.dataset.hz===undefined)return;
    $("frequency").value=e.target.dataset.hz;
    $("study").value="frequency";
    update();
  };
  $("cases").onclick=e=>{if(e.target.dataset.case){$("case").value=e.target.dataset.case;update(true);}};
  $("modes").onclick=e=>{if(e.target.dataset.mode!==undefined){$("mode").value=e.target.dataset.mode;$("study").value="mode";update();}};
  function order(){ $("frequency").value=fmt(num("rpm")*num("edges")*num("order")/60,3);$("study").value="frequency"; }
  for(const id of ["hob","mill"])$(id).onclick=()=>{
    $("rpm").value=id==="hob"?216:7500;$("edges").value=id==="hob"?14:4;$("order").value=1;order();update();
  };
  $("chart").onclick=e=>{
    const pt=new DOMPoint(e.clientX,e.clientY).matrixTransform($("chart").getScreenCTM().inverse());
    $("frequency").value=fmt(Math.max(0,Math.min(1,(pt.x-55)/690))*model.limit,2);$("study").value="frequency";update();
  };
  for(const el of document.querySelectorAll("input,select")){
    el.onchange=()=>{
      if(el.type==="number")el.value=Math.min(+el.max,Math.max(+el.min,+el.value));
      if(["rpm","edges","order"].includes(el.id))order();
      if(el.id==="frequency")$("study").value="frequency";
      if(el.id==="mode")$("study").value="mode";
      if(["gravity","base","head","table","offset"].includes(el.id))$("study").value="static";
      if(["pitch","focus","backend","display","cut"].includes(el.id)){requestField();return;}
      update(["case","axis"].includes(el.id));
    };
  }
  $("run").onclick=()=>requestField();
  const scene=new THREE.Scene(),camera=new THREE.PerspectiveCamera(30,1,1,20000);
  const renderer=new THREE.WebGLRenderer({canvas:$("scene"),antialias:true});
  renderer.setPixelRatio(Math.min(1.6,window.devicePixelRatio||1));
  scene.background=new THREE.Color(0xe5ebed);
  camera.up.set(0,0,1);
  const orbit=new THREE.OrbitControls(camera,$("scene"));
  let cubes,anim=true,phase=0,previous=0,bounds,grid,gridKey,gpu,queue=Promise.resolve(),busy=false;
  const render=()=>renderer.render(scene,camera);
  function fit(){
    if(!bounds)return;
    const size=bounds.getSize(new THREE.Vector3());
    bounds.getCenter(orbit.target);
    camera.position.set(1,-1.8,.69).normalize().multiplyScalar(2.21*size.length()/Math.min(1,camera.aspect)).add(orbit.target);
    orbit.update();render();
  }
  $("fit").onclick=fit;
  orbit.addEventListener("change",render);
  new ResizeObserver(()=>{
    const w=$("stage").clientWidth,h=$("stage").clientHeight;
    renderer.setSize(w,h,false);camera.aspect=w/h;camera.updateProjectionMatrix();render();
  }).observe($("stage"));
  function animate(t){
    if(cubes&&anim&&study!=="static"&&t-previous>42){
      phase=t*.003;
      cubes.material.uniforms.phase.value.set(Math.cos(phase),-Math.sin(phase));previous=t;render();
    }
    if(anim&&cubes&&study!=="static")requestAnimationFrame(animate);else busy=false;
  }
  function start(){if(!busy){busy=true;requestAnimationFrame(animate);}}
  $("play").onclick=()=>{anim=!anim;$("play").textContent=anim?"Pause":"Play";start();};
  function clear(){
    if(cubes){scene.remove(cubes);cubes.geometry.dispose();cubes.material.dispose();cubes=null;render();}
  }
  function show(values,mesh,grid,refit){
    clear();
    const {cells,elements,h}=grid,kind=$("display").value;
    const palette=[0x184794,0x038a99,0x9bcc77,0xffbc46,0xbc352b].map(v=>new THREE.Color(v));
    const samples=[],order=[],lookup=new Set(),ids=[];
    let max=0,left=Infinity,right=-Infinity;
    for(let i=0;i<elements.length;i++){
      const x=cells[3*i];left=Math.min(left,x);right=Math.max(right,x);
      max=Math.max(max,values[i*8+7]);
    }
    const limit=left+(right-left)*num("cut")/100;
    for(let i=0;i<elements.length;i++)if(cells[3*i]<=limit){
      const code=Math.round(cells[3*i]/h-.5)+2048*(Math.round(cells[3*i+1]/h-.5)+2048*Math.round(cells[3*i+2]/h-.5));
      lookup.add(code);order.push(i);ids.push(code);
    }
    const visible=order.filter((_,i)=>[1,2048,4194304].some(s=>!lookup.has(ids[i]-s)||!lookup.has(ids[i]+s)));
    for(const i of visible)samples.push(values[8*i+(kind==="3"?3:7)]);
    samples.sort((a,b)=>a-b);
    const cap=samples[Math.floor(samples.length*.99)]||samples.at(-1)||1;
    const geometry=new THREE.InstancedBufferGeometry(),box=new THREE.BoxGeometry(h*.98,h*.98,h*.98);
    geometry.index=box.index;geometry.setAttribute("position",box.attributes.position);geometry.setAttribute("normal",box.attributes.normal);
    const arrays=Array.from({length:4},()=>new Float32Array(visible.length*3));
    const c=new THREE.Color(),pt=new THREE.Vector3();bounds=new THREE.Box3();
    visible.forEach((i,k)=>{
      pt.fromArray(cells,3*i);bounds.expandByPoint(pt);pt.toArray(arrays[0],3*k);
      for(let a=0;a<3;a++){
        arrays[1][3*k+a]=values[8*i+a];
        arrays[2][3*k+a]=values[8*i+4+a];
      }
      const tag=mesh.tags[elements[i]],name=mesh.names[tag];
      if(kind==="part")c.setHSL((tag*.413)%1,.5,.48);
      else if(kind==="3"&&Assembly.material(name)==="joints")c.setHex(0x657985);
      else{
        const t=4*Math.min(1,values[8*i+Number(kind)]/cap),lo=Math.min(3,Math.floor(t));
        c.copy(palette[lo]).lerp(palette[lo+1],t-lo);
      }
      c.toArray(arrays[3],3*k);
    });
    ["centre","cosine","sine","shade"].forEach((key,i)=>geometry.setAttribute(key,new THREE.InstancedBufferAttribute(arrays[i],3)));
    geometry.instanceCount=visible.length;
    const gain=max>0?Math.min(10000000,bounds.getSize(pt).length()*16/max):0;
    const mat=new THREE.ShaderMaterial({uniforms:{phase:{value:new THREE.Vector2(1,0)},gain:{value:gain}},
      vertexShader:`attribute vec3 centre,cosine,sine,shade; uniform vec2 phase;uniform float gain;varying vec3 tint;
        void main(){
          vec3 p=position+centre+gain*(phase.x*cosine+phase.y*sine);
          tint=shade*(.65+.35*dot(normal,normalize(vec3(.4,-.7,1.))));
          gl_Position=projectionMatrix*modelViewMatrix*vec4(p,1.);
        }`,
      fragmentShader:`varying vec3 tint;void main(){gl_FragColor=vec4(tint,1.);}`});
    cubes=new THREE.Mesh(geometry,mat);cubes.frustumCulled=false;scene.add(cubes);
    $("legend").textContent=kind==="part"?"Colour by component":(study==="mode"?"Relative mode field":("0 – "+cap.toPrecision(3)+(kind==="3"?" MPa":" µm")+" · motion ×"+gain.toPrecision(3)))+
      " · clipped at p99"+(kind==="3"?" · grey joint layers excluded":"");
    if(refit)fit();render();start();
  }
  async function load(key){
    const {info,encoded}=await new Promise((resolve,reject)=>{
      const s=document.createElement("script");
      globalThis.machineField=(info,encoded)=>resolve({info,encoded});
      s.src="assembly_"+key+".js"+revision;s.onerror=()=>reject(Error("Missing field for "+key));
      s.onload=()=>{s.remove();delete globalThis.machineField;};document.head.append(s);
    });
    if(info.key!==key)throw Error("Mismatched assembly field");
    const bytes=Uint8Array.from(atob(encoded),c=>c.charCodeAt(0));
    const stream=new Blob([bytes]).stream().pipeThrough(new DecompressionStream("gzip"));
    const data=await new Response(stream).arrayBuffer();
    const {n,ne,count}=info,total=n*3*count,base=n*24+ne*16;
    if(data.byteLength!==base+total*4+ne)throw Error("Truncated assembly basis");
    const raw=new Uint8Array(data,base,total*4),fields=new Float32Array(total),to=new Uint8Array(fields.buffer);
    for(let c=0;c<4;c++)for(let j=0;j<total;j++)to[4*j+c]=raw[c*total+j];
    const ordered=new Float32Array(total);
    for(let k=0;k<count;k++)for(let j=0;j<n;j++)for(let c=0;c<3;c++)ordered[(k*n+j)*3+c]=fields[(k*3+c)*n+j];
    return {...info,xyz:new Float64Array(data,0,3*n),tets:new Uint32Array(data,24*n,ne*4),
      fields:ordered,tags:new Uint8Array(data,base+total*4,ne)};
  }
  function requestField(){
    const id=++serial;
    $("error").textContent="";$("status").textContent="Preparing field…";
    clear();
    $("compare").hidden=row.field;
    for(const id of ["focus","pitch","backend","display","cut","fit","play","run"])$(id).disabled=!row.field;
    $("stageLabel").textContent=labels[row.case]+" · "+(study==="mode"?"mode "+(mode.index+1)+" at "+fmt(mode.hz,1)+" Hz":
      study==="static"?"static + thermal":fmt(f,1)+" Hz");
    if(!row.field||study==="frequency"&&f>model.limit){
      const msg=row.field?"Frequency outside the solved band.":"Numerical comparison only. Select either joint model or the bonded 16 mm reference for 3D fields.";
      $("stageLabel").textContent=msg;$("legend").textContent="";$("status").textContent=msg;return;
    }
    queue=queue.then(async()=>{
      if(id!==serial)return;
      if(!active||active.key!==row.case){
        gpu?.close();gpu=null;grid=null;active=null;
        $("status").textContent="Loading nodal fields…";
        const caption=$("stageLabel").textContent;
        $("stageLabel").textContent="Loading 3D basis · "+caption;
        active=await load(row.case);
        if(id===serial)$("stageLabel").textContent=caption;
        $("focus").replaceChildren();option("focus","","Whole structure");
        for(const name of active.names)option("focus",name,name);
      }
      if(id!==serial)return;
      const focus=$("focus").value;
      if(!focus&&num("pitch")<10)$("pitch").value=10;
      const key=active.key+focus+num("pitch"),refit=!grid||key!==gridKey;
      if(refit){grid=AssemblyGrid.raster(active,num("pitch"),focus);gridKey=key;}
      const w=model.weights(study==="frequency"?f:0,num("force"),thermal,study==="mode"?mode.index:-1);
      let field,backend="CPU",fallback="";
      if($("backend").value!=="CPU")try{
        if(!gpu)gpu=await assemblyGPU(active.n,active.fields);
        field=await gpu.run(w);
        const cpu=Assembly.combine(active.n,active.fields,w);
        let err=0,scale=0;
        for(let i=0;i<field.length;i++){err=Math.max(err,Math.abs(cpu[i]-field[i]));scale=Math.max(scale,Math.abs(cpu[i]));}
        if(!(err<=Math.max(1e-12,1e-4*scale)))throw Error("GPU verification failed");
        backend="WebGPU · CPU check "+(err/(scale||1)).toExponential(1);
      }catch(e){
        gpu?.close();gpu=null;field=null;
        if($("backend").value==="WebGPU")throw e;fallback=" · "+e.message;
      }
      if(id!==serial)return;
      if(!field)field=Assembly.combine(active.n,active.fields,w);
      show(AssemblyGrid.project(active,grid,field),active,grid,refit);
      $("status").textContent=backend+" · "+grid.elements.length.toLocaleString()+" sampled cubes · "+grid.h+" mm"+fallback;
    }).catch(e=>{if(id===serial){$("error").textContent=e.message;$("status").textContent="Field unavailable";}});
  }
  update(true);
})();
