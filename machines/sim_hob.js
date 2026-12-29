// SPDX-License-Identifier: MIT OR Apache-2.0
// Independent rotating-hob kinematics. No controller output. Gear-local Z
// points along the work axis. The hob axis is (0,cos(delta),sin(delta)).
"use strict";
const SimHob=((Gear)=>{
  const tau=2*Math.PI, rad=tau/360;
  // Fixed tool family. Thread starts and work teeth determine the signed
  // electronic gearing. Cutting edges determine only the engagement rate.
  function study(helix,material,volume,opts={}){
    const cfg={teeth:20,beta:helix?6:0,starts:1,vc:34,rough:.5,finish:.3,sync:10,...opts};
    const {teeth,beta,starts,vc,rough,finish,sync}=cfg;
    if(!Number.isInteger(teeth)||teeth<18||teeth>32||![1,2].includes(starts)||
       ![vc,rough,finish,sync,beta].every(Number.isFinite)||Math.abs(beta)>10||
       vc<17||vc>84.8||Math.min(rough,finish)<.05||Math.max(rough,finish)>1||
       sync<.5||sync>200) throw Error("Check teeth, starts, speed, helix, feed and sync limit.");
    const w=Gear.gear({teeth,module:4,helix:beta*rad});
    const gashes=14,od=90,bore=32,length=107,pitch=40;
    const leadAngle=Math.asin(w.m*starts/(2*pitch)),delta=leadAngle-w.b;
    const rpm=Math.round(1000*vc/(Math.PI*od)),base=rpm*starts/w.z,allowance=.020/Math.sin(w.an);
    const travel=62,r=od/2;
    const minimumHeight=travel/2+r*Math.cos(delta)+length/2*Math.abs(Math.sin(delta));
    const passes=[rough,finish].map((f,i)=>{
      const speed=f*base,minutes=travel/speed;
      return {speed,minutes,leave:i?0:allowance};
    });
    const minutes=passes[0].minutes+passes[1].minutes;
    if(teeth!==20 || beta!==(helix?6:0) || !volume){
      volume=0;
      for(let i=0;i<900;i++){
        const radius=w.root+.01*(i+.5);
        volume+=2*w.half(Math.max(w.rb,radius))*radius*.01*teeth*4;
      }
    }
    // Charge all removal to the rough traverse at an equivalent 20 µm
    // thickness. No peak gash load or holding torque is inferred.
    const energy=material.kc*Math.pow(.020,-material.mc)*volume/1000;
    const power=energy/(60*passes[0].minutes),torque=power/(tau*rpm/60);
    return {w,starts,gashes,od,bore,length,pitch,rpm,base,leadAngle,delta,cfg,
      tilt:-90+delta/rad,travel,passes,minutes,minimumHeight,allowance,torque,force:torque*1000/r};
  }
  function program(j){
    const v=j.cfg;
    return ["(WASM ONLY - virtual RH hob and elevated fixture)","M85 P1",
      "G90 G21 G54 G94 G49 G80","M5","G28","M18",
      "M81 I"+v.teeth+" K4 J"+v.beta+" R20 P"+v.starts+" Q"+v.sync,
      "M82 Z-2 R2 S"+j.rpm+" F"+v.rough+" J"+v.finish+" I0.020",
      "M83","G28","M30",""].join("\n");
  }
  function state(j,minutes){
    // The feed-time preview excludes the retracted return and setup.
    const t=Math.min(j.minutes,Math.max(0,minutes)),first=j.passes[0].minutes;
    const pass=t<first?0:1,p=j.passes[pass];
    const axial=j.travel/2-(t-pass*first)*p.speed;
    const spindle=t*tau*j.rpm, c=spindle*j.starts/j.w.z+axial*j.w.twist;
    return {pass,axial,spindle,c,tableRPM:j.base-p.speed*j.w.twist/tau,
      x:j.w.r+j.pitch+p.leave};
  }
  function open(job,material,volume,wasm,opts){
    const j=study(job.helix,material,volume,opts), w=j.w, $=id=>document.getElementById(id);
    const dialog=$("hob"), slider=$("hobPosition"), play=$("hobRun");
    $("hobName").textContent=j.cfg.beta?j.cfg.beta+"° helical gear":"Spur gear";
    $("hobInfo").textContent="S "+j.rpm+" rpm · C "+Number(j.base.toFixed(4))+" rpm nominal · A "+j.tilt.toFixed(2)+"° · "+j.starts+" start(s) · 14 gashes";
    $("hobTime").textContent="Two traverses · "+j.minutes.toFixed(1)+" min feed only · "+
      material.name+" · rough traverse mean ≈ "+j.force.toFixed(0)+" N tangential / "+j.torque.toFixed(2)+" N·m";
    $("hobFit").textContent="The Ø22 Sandvik arbor cannot carry this Ø32 bore. The 50 mm fixture also overlaps the table envelope. Allow more than "+
      j.minimumHeight.toFixed(1)+" mm to the blank centre for the hob body alone. The arbor, head and trunnion still need a fit check.";
    const inputs=$("hobSettings");
    for(const [key,value] of Object.entries(j.cfg))inputs.elements.namedItem(key).value=value;
    const nc=program(j);
    $("hobCode").value=nc;
    $("hobCalc").textContent="Pitch Ø"+(2*w.r).toFixed(3)+" mm · OD "+(2*w.tip).toFixed(3)+
      " mm · hob lead "+(j.leadAngle/rad).toFixed(3)+"° · edge rate "+(j.gashes*j.rpm/60).toFixed(1)+
      " Hz · C correction "+(w.twist/rad).toFixed(5)+"°/mm · feeds "+j.passes.map(p=>p.speed.toFixed(3)).join(" / ")+" mm/min";
    $("hobError").textContent="";
    $("hobSave").onclick=()=>{
      const a=document.createElement("a");a.download="hob_"+w.z+"T_sim.ngc";
      a.href=URL.createObjectURL(new Blob([nc],{type:"text/plain"}));a.click();
      setTimeout(()=>URL.revokeObjectURL(a.href),1000);
    };
    inputs.onsubmit=e=>{
      e.preventDefault();
      const cfg=Object.fromEntries(Array.from(new FormData(inputs),([k,v])=>[k,Number(v)]));
      try{study(job.helix,material,volume,cfg);}
      catch(err){$("hobError").textContent=err.message;return;}
      dispose();
      open(job,material,volume,wasm,cfg);
    };
    inputs.oninput=()=>{
      $("hobError").textContent="Apply changes to calculate a new program.";
      $("hobStart").disabled=$("hobSave").disabled=true;
    };
    $("hobStart").disabled=$("hobSave").disabled=false;
    $("hobTelemetry").textContent="Preview only. Run miniOS uses a separate simulated controller.";
    if(!dialog.open)dialog.showModal();
    const canvas=$("hobView"), renderer=new THREE.WebGLRenderer({canvas,antialias:true});
    renderer.setSize(960,520,false);
    const scene=new THREE.Scene(), camera=new THREE.OrthographicCamera(-160,160,86.67,-86.67,1,900);
    scene.background=new THREE.Color(0x112432);
    camera.up.set(0,0,1);camera.position.set(165,-203,312);camera.lookAt(39,0,0);
    scene.add(new THREE.HemisphereLight(0xffffff,0x587291,1.1));
    const key=new THREE.DirectionalLight(0xffffff,1.25);
    key.position.set(-1,-2,4);scene.add(key);
    const work=new THREE.Group(), housing=new THREE.Group(), spindle=new THREE.Group();
    scene.add(work,housing);housing.add(spindle);housing.rotation.x=j.delta-Math.PI/2;
    function solid(parent,g,col){
      const o=new THREE.Mesh(g,new THREE.MeshStandardMaterial({color:col,metalness:.24,roughness:.48,flatShading:true,side:THREE.DoubleSide}));
      parent.add(o);return o;
    }
    function rod(parent,r,h,z,col){
      const g=new THREE.CylinderGeometry(r,r,h,80);
      g.rotateX(Math.PI/2);g.translate(0,0,z);return solid(parent,g,col);
    }
    rod(work,16,26,-15,0x687f91);
    rod(spindle,16,137,12,0x657e91);
    rod(spindle,35,90,0,0x43525a);
    // Key and end lands illustrate the reference style, not a retention design.
    for(const end of [-1,1]) {
      rod(spindle,24,8.5,49.25*end,0xadb8be);
      rod(spindle,25,1.4,46*end,0x657885);
      const key=solid(spindle,new THREE.BoxGeometry(5,8,8.8),0x253540);
      key.position.set(16,0,49.25*end);
    }
    // Each relieved trapezoidal edge follows the same right-hand thread.
    // Build a single indexed mesh for all rows to keep the preview light.
    const verts=[],ids=[],lead=tau*w.m/2/Math.cos(j.leadAngle);
    for(let g=0;g<j.gashes;g++){
      const a=tau*g/j.gashes;
      for(let n=-5;n<=5;n++){
        const z=lead*(n+j.starts*(g/j.gashes-.5));
        if(Math.abs(z)>40)continue;
        const start=verts.length/3;
        for(const face of [0,1]){
          const theta=a-face*.26;
          for(const [r,sign] of [[35,-1],[45,-1],[45,1],[35,1]]){
            const d=(w.m*Math.PI/4-(r-j.pitch)*Math.tan(w.an))/Math.cos(j.leadAngle);
            verts.push((r-face*.6)*Math.cos(theta),(r-face*.6)*Math.sin(theta),z+sign*d-face*.26*j.starts*lead/tau);
          }
        }
        for(const [a,b,c,d] of [[0,1,2,3],[4,5,6,7],[0,1,5,4],[1,2,6,5],[2,3,7,6],[3,0,4,7]])
          ids.push(start+a,start+b,start+c,start+a,start+c,start+d);
      }
    }
    const teeth=new THREE.BufferGeometry();
    teeth.setAttribute("position",new THREE.Float32BufferAttribute(verts,3));teeth.setIndex(ids);
    solid(spindle,teeth,0xbcc6ce);
    const witness=solid(spindle,new THREE.BoxGeometry(3,2,90),0xe4aa47);witness.position.x=35;
    const gear=new THREE.BufferGeometry(), per=64,N=w.z*per, layers=9;
    const pos=new THREE.BufferAttribute(new Float32Array((N*layers+2)*3),3), tri=[];
    gear.setAttribute("position",pos);
    for(let i=0;i<N;i++){
      const b=(i+1)%N, top=(layers-1)*N;
      tri.push(N*layers,b,i,N*layers+1,top+i,top+b);
      for(let l=0;l<layers-1;l++){
        const u=i+l*N,v=b+l*N;
        tri.push(u,v,u+N,v,v+N,u+N);
      }
    }
    pos.setXYZ(N*layers,0,0,-2);pos.setXYZ(N*layers+1,0,0,2);
    gear.setIndex(tri);const disc=solid(work,gear,0x5fa9aa);disc.frustumCulled=false;
    const stripe=solid(work,new THREE.BoxGeometry(29,1,.12),0x154959);
    stripe.position.set(16,0,2.08);
    // Ideal involute envelope with approximate root. The display clips by
    // hob reach. It does not claim to calculate per-gash contact or forces.
    function outline(leave){
      return Array.from({length:per},(_,i)=>{
        const a=Math.abs(i/per-.5)*tau/w.z;
        let lo=w.root+leave,hi=w.tip;
        for(let n=0;n<22;n++){
          const r=(lo+hi)/2;
          if(w.half(Math.max(r,w.rb))-leave*Math.sin(w.an)/w.normal<a)lo=r;else hi=r;
        }
        return hi;
      });
    }
    const profiles=j.passes.map(p=>outline(p.leave));
    let elapsed=j.passes[0].minutes*.49, last=0, frame=0;
    slider.max=j.minutes*60;slider.value=elapsed*60;
    function draw(){
      const s=live||state(j,elapsed), p=s.pass;
      spindle.rotation.z=s.spindle;work.rotation.z=-s.c;
      housing.position.set(s.x,0,s.axial);
      for(let l=0;l<layers;l++){
        const z=4*l/(layers-1)-2, gap=Math.max(0,s.axial-z);
        const reach=s.x-Math.sqrt(Math.max(0,45**2-gap**2));
        for(let i=0;i<N;i++){
          const a=(i/per-.5)*tau/w.z+z*w.twist;
          const r=Math.min(p?profiles[0][i%per]:w.tip,Math.max(reach,profiles[p][i%per]));
          pos.setXYZ(l*N+i,r*Math.cos(a),r*Math.sin(a),z);
        }
      }
      pos.needsUpdate=true;
      $("hobReadout").textContent=(p?"Finish · 20 µm stock":"Rough")+" · "+elapsed.toFixed(2)+" min · C "+
        s.tableRPM.toFixed(5)+" rpm · axial "+s.axial.toFixed(2)+" mm";
      renderer.render(scene,camera);
    }
    function tick(now){
      if(last) elapsed=Math.min(j.minutes,elapsed+Math.min(100,now-last)/60000);
      last=now;slider.value=elapsed*60;draw();
      if(elapsed<j.minutes)frame=requestAnimationFrame(tick);else pause();
    }
    function pause(){cancelAnimationFrame(frame);frame=last=0;play.textContent="Rotate";}
    play.onclick=()=>{if(frame)return pause();if(elapsed>=j.minutes)elapsed=0;play.textContent="Pause";frame=requestAnimationFrame(tick);};
    slider.oninput=()=>{pause();elapsed=+slider.value/60;draw();};
    let os=null,controllerFrame=0,disposed=false,live=null;
    const start=$("hobStart"),telemetry=$("hobTelemetry");
    function stop(){
      if(os) os.estop();
      for(const field of inputs.elements)field.disabled=false;
      os=null;cancelAnimationFrame(controllerFrame);
      live=null;start.textContent="Run miniOS";play.disabled=slider.disabled=false;
    }
    start.onclick=async()=>{
      if(os){stop();telemetry.textContent="Study stopped. Run again to reset.";draw();return;}
      pause();
      start.disabled=true;
      for(const field of inputs.elements)field.disabled=true;
      elapsed=0;slider.value=0;draw();
      $("hobReadout").textContent="Controller setup · no cutting yet";
      try {
        const newOS=await MiniOS.load(wasm,()=>{});
        if(disposed) return;
        os=newOS;os.reset();os.step(800);
        if(!os.loadProgram(nc)) throw Error("Hob program refused");
        os.start();start.disabled=false;start.textContent="Stop miniOS";play.disabled=slider.disabled=true;
        const update=()=>{
          try{
            os.step(20);
            const s=os.state();
            if(s.program_state===7 || s.changer_crash)throw Error(os.faultText()||"Tool interference");
            if(s.program_state===6){stop();elapsed=j.minutes;slider.value=elapsed*60;draw();telemetry.textContent="Program complete. Synchronisation released.";return;}
            const rpm=s.spindle_rpm;
            telemetry.textContent="miniOS · line "+s.program_line+" · S "+rpm+" rpm · "+(s.sync_on?"C synchronised":"waiting for sync")+" · A "+(s.pos_a/10000).toFixed(3)+"°";
            if(s.gear_step!==5&&s.gear_step!==6)
              $("hobReadout").textContent=s.gear_step>=7?"Retract · outside cut":"Synchronising and positioning";
            if(s.gear_step>=4 && s.gear_step<=7 && s.sync_on){
              // Project Y and Z onto the work axis, relative to the modelled
              // 100 mm centre height and the 25 mm trunnion pivot.
              const axial=-(s.pos_y/1e4)*Math.cos(j.delta)+(s.pos_z/1e4-125)*Math.sin(j.delta)-75;
              const x=s.pos_x/1e4;
              if(s.gear_step===5||s.gear_step===6){
                const pass=x<j.w.r+j.pitch+j.allowance/2?1:0;
                elapsed=(pass?j.passes[0].minutes:0)+(31-axial)/j.passes[pass].speed;
                slider.value=elapsed*60;
                live={pass,axial,x,c:s.enc_c/s.cpr_c*tau,spindle:-s.enc_s/s.cpr_s*tau,tableRPM:state(j,elapsed).tableRPM};
                draw();
              }
            }
            controllerFrame=requestAnimationFrame(update);
          }catch(e){stop();telemetry.textContent=e.message;}
        };
        update();
      }catch(e){stop();start.disabled=false;telemetry.textContent=e.message;}
    };
    function dispose(){
      disposed=true;stop();pause();
      scene.traverse(o=>{if(o.isMesh){o.geometry.dispose();o.material.dispose();}});
      renderer.dispose();slider.oninput=play.onclick=start.onclick=inputs.onsubmit=inputs.oninput=dialog.onclose=null;
    }
    dialog.onclose=dispose;
    draw();play.click();
  }
  return {study,state,open,program};
})(typeof SimGear!=="undefined"?SimGear:require("./sim_gear.js"));
if(typeof module!=="undefined")module.exports=SimHob;
