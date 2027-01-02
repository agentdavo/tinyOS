// SPDX-License-Identifier: MIT OR Apache-2.0
// Rotating-hob preview and isolated WASM simulation. Gear-local Z
// points along the work axis. The hob axis is (0,cos(delta),sin(delta)).
"use strict";
const SimHob=((Gear,frame)=>{
  const fixture=frame.mandrel;
  // Project the complete platter cylinder into YZ. C spin cannot enlarge it.
  // Separating axes give conservative lower bounds ignoring lateral X separation.
  // 'spread' bounds the whole linear feed from its midpoint in one test.
  const projection=Object.freeze({lift:76, rail:760, lower:649, upper:861});
  function headBounds(lift=0){
    const g=frame.guides.z, bottom=g.ends[0]+lift;
    // The flange grows 6 mm into the ram. Rail ends and the projecting trial stay put.
    const seat=lift===0?bottom+6:bottom;
    const end=lift===projection.lift?bottom+projection.rail:g.ends[1]+lift;
    // Retain a 115 mm collar envelope around the 104 mm cylindrical housing.
    return {rail:[g.base,g.base+16,bottom,end], ram:[g.front,g.base,seat,end+4],
      flange:[-82,62,148+lift,seat],nose:[-57.5,57.5,139.25,seat],shaft:[-26,26,120,144],seal:[-34,34,120.75,139.25]};
  }
  function platterGaps(a,y,z,spread=0,radius=frame.tilt.table,lift=0){
    const s=Math.sin(-a*rad), c=Math.cos(-a*rad), pivot=25;
    const axes=[[1,0],[0,1],[c,s],[-s,c]];
    function gap(front,rear,low,high,r,offset,half){
      return Math.max(...axes.map(([u,v])=>{
        const d=u*(y+(front+rear)/2-offset*s)+v*(z+(low+high)/2-pivot+offset*c);
        const plate=r*Math.abs(u*c+v*s)+(half+spread)*Math.abs(v*c-u*s);
        return Math.abs(d)-plate-(Math.abs(u)*(rear-front)+Math.abs(v)*(high-low))/2;
      }));
    }
    // Include scale and pilot from -30 to -46 and stationary bracket from -33 to -109.
    return Object.fromEntries(Object.entries(headBounds(lift)).map(([name,b])=>
      [name,Math.min(gap(...b,radius,40,15),gap(...b,127.4,63,8),gap(...b,36,96,38))]));
  }
  function strokeGaps(j,height=fixture.height+2,radius=frame.tilt.table,lift=0){
    const offset=height-25;
    return platterGaps(j.tilt,-offset*Math.cos(j.delta),5+offset*Math.sin(j.delta),j.travel/2,radius,lift);
  }
  function mandrelGeometry(){
    const {bore,base,shoulder,nose,height}=fixture;
    const profile=[[bore,-2],[24,-2],[24,0],[base,0],[base,shoulder],[nose,shoulder],[nose,height],[16,height],[16,height+3],[bore,height+3],[bore,-2]];
    const shape=new THREE.LatheGeometry(profile.map(([d,z])=>new THREE.Vector2(d/2,z)),96).rotateX(Math.PI/2);
    const p=shape.attributes.position,limit=fixture.flat/2;
    for(let i=0;i<p.count;i++){
      if(p.getZ(i)>=height && Math.hypot(p.getX(i),p.getY(i))<9)
        p.setX(i,Math.min(limit,Math.max(-limit,p.getX(i))));
    }
    shape.computeVertexNormals();
    return shape;
  }
  // Conservative separating planes for the complete cutting stroke, including runout.
  // Gear-local X is perpendicular to the hob axis for either sign of helix.
  function clearance(j){
    const x=j.w.r+j.pitch, z=fixture.height+2;
    // Nearest possible XY distance of the carrier cylinders from the work axis.
    const radial=(r,start)=>Math.hypot(Math.max(0,x-r),
      Math.max(0,start*Math.cos(j.delta)-r*Math.abs(Math.sin(j.delta))));
    const outer=Math.max(j.w.tip,fixture.base/2);
    return {nose:x-j.od/2-fixture.nose/2, shoulder:z-j.minimumHeight-fixture.shoulder,
      seat:j.w.root-fixture.nose/2, arbor:radial(18,20)-outer, extension:radial(20,60)-outer};
  }
  const tau=2*Math.PI, rad=tau/360;
  const demo=Object.freeze({vc:45,rough:1,finish:.6});
  // Fixed tool family. Thread starts and work teeth determine the signed
  // electronic gearing. Cutting edges determine only the engagement rate.
  function study(helix,material,opts={}){
    const cfg={module:2,teeth:20,beta:helix?6:0,starts:1,vc:34,rough:.5,finish:.3,sync:10,...opts};
    const {module,teeth,beta,starts,vc,rough,finish,sync}=cfg;
    if(!Number.isFinite(module)||module<.5||module>2)throw Error("Hobbing requires normal module 0.5 to 2.");
    if(!Number.isInteger(teeth)||teeth<18||teeth>32||![1,2].includes(starts)||
       ![vc,rough,finish,sync,beta].every(Number.isFinite)||Math.abs(beta)>10||
       vc<10||vc>47.1||Math.min(rough,finish)<.05||Math.max(rough,finish)>1||
       sync<.5||sync>200) throw Error("Check teeth, starts, speed, helix, feed and sync limit.");
    const w=Gear.gear({teeth,module,helix:beta*rad});
    const gashes=14,od=50,bore=22,length=40,pitch=od/2-1.25*module;
    const leadAngle=Math.asin(w.m*starts/(2*pitch)),delta=leadAngle-w.b;
    const rpm=Math.round(1000*vc/(Math.PI*od)),base=rpm*starts/w.z,allowance=.020/Math.sin(w.an);
    const depth=2.25*module, travel=4+2*(Math.ceil(Math.sqrt(depth*(od-depth)))+2),r=od/2;
    const minimumHeight=travel/2+r*Math.cos(delta)+length/2*Math.abs(Math.sin(delta));
    const passes=[rough,finish].map((f,i)=>{
      const speed=f*base/(1+f*w.twist/tau),minutes=travel/speed;
      return {speed,minutes,leave:i?0:allowance};
    });
    const minutes=passes[0].minutes+passes[1].minutes;
    // Integrate space area by radius, separating the normal stock left for
    // finishing. Each ring of material enters the projected OD at a different
    // axial offset. Spread its work over the face, without inventing gash peaks.
    const dr=(w.tip-w.root)/900, rings=[[],[]];
    let volume=0;
    for(let i=0;i<900;i++){
      const radius=w.root+dr*(i+.5), half=w.half(Math.max(w.rb,radius));
      const first=radius<w.root+allowance?0:Math.max(0,half-.020/w.normal);
      for(let p=0;p<2;p++){
        const dv=2*(p?half-first:first)*radius*dr*teeth*4;
        const dx=w.r+pitch+passes[p].leave-radius;
        if(dv>0)rings[p].push({dv,at:Math.sqrt(Math.max(0,r*r-dx*dx))});
        volume+=dv;
      }
    }
    const joulesPerMM3=material.kc*Math.pow(.020,-material.mc)/1000;
    const perTurn=joulesPerMM3/(tau*rpm);
    for(const [p,pass] of passes.entries()){
      pass.volume=rings[p].reduce((sum,b)=>sum+b.dv,0);
      pass.torque=pass.volume*perTurn/pass.minutes;
    }
    function cuttingTorque(pass,axial){
      let dv=0;
      for(const b of rings[pass])if(Math.abs(axial-b.at)<=2)dv+=b.dv;
      return dv*perTurn*passes[pass].speed/4;
    }
    const torque=passes[0].torque;
    return {cuttingTorque,volume,w,starts,gashes,od,bore,length,pitch,rpm,base,leadAngle,delta,cfg,
      tilt:-90+delta/rad,travel,passes,minutes,minimumHeight,allowance,torque,force:torque*1000/r};
  }
  function program(j){
    const v=j.cfg;
    return ["(WASM ONLY - virtual RH hob and elevated fixture)","M85 P1",
      "G90 G21 G54 G94 G49 G80","M5","G28","T18 M6","M18",
      "M81 I"+v.teeth+" K"+v.module+" J"+v.beta+" R20 P"+v.starts+" Q"+v.sync,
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
  // Per-cycle maxima from the controller survive release. Never infer them
  // from display-rate samples, which alias the tooth-passing frequency.
  function report(el,s) {
    el.hidden=!s.gear_model;
    if(el.hidden)return;
    const value=x=>(x/1000).toFixed(3);
    const status=s.gear_lost?"SYNC LOST":s.gear_overload?"TORQUE LIMIT":
      s.gear_phase_nm>s.gear_limit_nm?"PHASE EXCURSION":s.sync_on?"SYNC ON":"LAST CYCLE";
    el.dataset.alert=String(!!(s.gear_lost||s.gear_overload||s.gear_phase_nm>s.gear_limit_nm));
    el.textContent=[
      (s.gear_model===1?"HOBBING":"POWER SKIVING")+"  /  "+status,
      "Peak motor torque · S "+value(s.gear_s_peak)+" / C "+value(s.gear_c_peak)+" N·m",
      "Peak cut torque · S "+value(s.gear_s_cut)+" / C "+value(s.gear_c_cut)+" N·m",
      "S droop · "+value(s.gear_now_drop)+" rpm  /  peak "+value(s.gear_drop)+" rpm",
      "Peak phase · "+value(s.gear_phase_nm)+" µm  /  limit "+value(s.gear_limit_nm)+" µm",
      "Simulated during feed · S 160 Hz · C 80 Hz"
    ].join("\n");
  }
  function open(job,material,wasm,opts){
    const j=study(job.helix,material,opts), w=j.w, $=id=>document.getElementById(id);
    $("hobLoad").hidden=true;
    const dialog=$("hob"), slider=$("hobPosition"), play=$("hobRun");
    $("hobName").textContent=w.z+"T · m"+w.m+(j.cfg.beta?" · "+j.cfg.beta+"° helix":" · spur");
    $("hobInfo").textContent="S "+j.rpm+" rpm · C "+Number(j.base.toFixed(4))+" rpm nominal · A "+j.tilt.toFixed(2)+"° · "+j.starts+" start(s) · 14 gashes";
    $("hobTime").textContent="Two traverses · "+j.minutes.toFixed(1)+" min feed only · "+
      material.name+" · rough traverse mean ≈ "+j.force.toFixed(1)+" N tangential / "+j.torque.toFixed(3)+" N·m";
    const gap=clearance(j), slides=strokeGaps(j);
    $("hobFit").textContent="T18 · extended C4 · 120 mm gauge. Ø22 bore matches the nominal arbor diameter. Estimated minimum centre height for the hob body alone is "+
      j.minimumHeight.toFixed(1)+" mm. "+(Math.min(...Object.values(gap),...Object.values(slides))>=5?
      "Cutter clearance to the stepped mandrel is at least "+gap.nose.toFixed(2)+" mm at the nose and "+gap.shoulder.toFixed(2)+" mm above the shoulder. Platter to Z rail ≥ "+slides.rail.toFixed(2)+" mm.":
      "Clearance to the stepped fixture or blank is unproven for these settings. Check the setup before use.")+
      " Verify centring, retention, key and trunnion separately.";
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
      try{study(job.helix,material,cfg);}
      catch(err){$("hobError").textContent=err.message;return;}
      dispose();
      open(job,material,wasm,cfg);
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
    const scene=new THREE.Scene(), camera=new THREE.OrthographicCamera(-92,92,50,-50,1,900);
    scene.background=new THREE.Color(0x112432);
    camera.up.set(0,0,1);camera.position.set(165,-203,312);camera.lookAt(j.pitch*.95,0,0);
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
    solid(work,mandrelGeometry(),0x687f91).position.z=-fixture.height-2;
    rod(work,11,4,4,0x8999a6);
    rod(work,6.5,8,10,0x3b4c57);
    const root=j.od/2-2.25*w.m;
    // Relative to hob centre. The C4 gauge face is 100 mm above it.
    rod(spindle,j.bore/2,40,0,0x657e91);
    rod(spindle,18,40,40,0x657e91);
    rod(spindle,20,40,80,0x364550);
    rod(spindle,root,32,0,0x43525a);
    for(const end of [-1,1]) {
      rod(spindle,16,4,18*end,0xadb8be);
      const key=solid(spindle,new THREE.BoxGeometry(3,5,4.1),0x253540);
      key.position.set(j.bore/2,0,18*end);
    }
    solid(spindle,SimTools.hobTeeth(THREE,w.m,j.starts,j.gashes),0xbcc6ce);
    const witness=solid(spindle,new THREE.BoxGeometry(.5,1,32),0xe4aa47);
    witness.position.x=root;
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
    const stripe=solid(work,new THREE.BoxGeometry(w.root*1.5,.65,.12),0x154959);
    stripe.position.set(.15*w.root,0,2.08);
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
        const reach=s.x-Math.sqrt(Math.max(0,(j.od/2)**2-gap**2));
        for(let i=0;i<N;i++){
          const a=(i/per-.5)*tau/w.z+z*w.twist;
          const r=Math.min(p?profiles[0][i%per]:w.tip,Math.max(reach,profiles[p][i%per]));
          pos.setXYZ(l*N+i,r*Math.cos(a),r*Math.sin(a),z);
        }
      }
      pos.needsUpdate=true;
      $("hobReadout").textContent=(p?"Finish · 20 µm stock":"Rough")+" · "+elapsed.toFixed(2)+" min · C "+
        s.tableRPM.toFixed(5)+" rpm · axial "+s.axial.toFixed(2)+" mm · S cut ≈ "+j.cuttingTorque(p,s.axial).toFixed(2)+" N·m";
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
        if(!os.x.sim_gear_model(material.kc,100,160,80,15))throw Error("Gear load configuration refused");
        if(!os.loadProgram(nc)) throw Error("Hob program refused");
        os.start();start.disabled=false;start.textContent="Stop miniOS";play.disabled=slider.disabled=true;
        let sample=os.state(), speeds="Sampling encoders…";
        const update=()=>{
          try{
            os.step(20);
            const s=os.state();
            report($("hobLoad"),s);
            if(s.program_state===7 || s.changer_crash)throw Error(os.faultText()||"Tool interference");
            if(s.program_state===6){stop();elapsed=j.minutes;slider.value=elapsed*60;draw();telemetry.textContent="Program complete. Synchronisation released.";return;}
            // The integer rpm fields are commands. Measure the signed speeds
            // from 200 ms of shaft counts, including fractional work rpm.
            const dt=s.time_ms-sample.time_ms;
            if(dt>=200){
              const rate=(axis)=>60000*((s["enc_"+axis]-sample["enc_"+axis])|0)/s["cpr_"+axis]/dt;
              speeds="Shaft encoders S "+rate("s").toFixed(1)+" / C "+rate("c").toFixed(3)+" rpm";
              sample=s;
            }
            telemetry.textContent="Line "+s.program_line+" · "+(s.sync_on?"C synchronised":"waiting for sync")+
              " · A "+(s.pos_a/10000).toFixed(3)+"° · S target "+s.spindle_rpm+" rpm · "+speeds+
              " · Sim load S "+(s.trq_s/10).toFixed(1)+"% / C "+(s.trq_c/10).toFixed(1)+"% of peak";
            if(s.gear_step!==5&&s.gear_step!==6)
              $("hobReadout").textContent=s.gear_step>=7?"Retract · outside cut":"Synchronising and positioning";
            if(s.gear_step>=4 && s.gear_step<=7 && s.sync_on){
              // Project Y and Z onto the work axis, relative to the modelled
              // work centre height and the 25 mm trunnion pivot.
              // The 120 mm gauge zero puts T18's centre 20 mm above the tip.
              const axial=-(s.pos_y/1e4)*Math.cos(j.delta)+(s.pos_z/1e4-5)*Math.sin(j.delta)-(fixture.height+2-25);
              const x=s.pos_x/1e4;
              if(s.gear_step===5||s.gear_step===6){
                const pass=x<j.w.r+j.pitch+j.allowance/2?1:0;
                elapsed=(pass?j.passes[0].minutes:0)+(j.travel/2-axial)/j.passes[pass].speed;
                slider.value=elapsed*60;
                live={pass,axial,x,c:s.enc_c/s.cpr_c*tau,spindle:-s.enc_s/s.cpr_s*tau,tableRPM:j.passes[pass].speed/(pass?j.cfg.finish:j.cfg.rough)};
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
  return {study,state,open,program,report,demo,mandrelGeometry,fixture,projection,headBounds,clearance,platterGaps,strokeGaps};
})(typeof SimGear!=="undefined"?SimGear:require("./sim_gear.js"),
   typeof Frame!=="undefined"?Frame:require("./sim_frame.js"));
if(typeof module!=="undefined")module.exports=SimHob;
