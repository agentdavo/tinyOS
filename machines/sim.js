// SPDX-License-Identifier: MIT OR Apache-2.0
// The page of the browser machine: runs miniOS.wasm in step with the clock,
// shows its screen on the panel of the mill and passes touches back.
"use strict";

(async () => {
  const $ = (id) => document.getElementById(id);
  CAxis.panel($("cLockStudy"));
  const canvas = $("view");
  const FB = { w: 1080, h: 1920 };

  // ----- the picture of the touchscreen
  // The visible panel is the actual texture source. Both targets operate one OS.
  const lcd = $("lcd");
  const split = (on) => {
    document.body.classList.toggle("split", on);
    $("split").setAttribute("aria-pressed", String(on));
  };
  split(new URLSearchParams(location.hash.slice(1)).get("split") !== "0");
  lcd.width = FB.w; lcd.height = FB.h;
  const lcd2d = lcd.getContext("2d");
  const lcdTexture = new THREE.CanvasTexture(lcd);
  lcdTexture.encoding = THREE.sRGBEncoding;

  // ----- scene
  const renderer = new THREE.WebGLRenderer({ canvas, antialias: true });
  renderer.toneMapping = THREE.ACESFilmicToneMapping;
  renderer.toneMappingExposure = 0.6;
  renderer.outputEncoding = THREE.sRGBEncoding;
  renderer.shadowMap.enabled = true;
  renderer.shadowMap.type = THREE.PCFSoftShadowMap;
  lcdTexture.anisotropy = renderer.capabilities.getMaxAnisotropy();
  const scene = new THREE.Scene();
  scene.background = new THREE.Color(0xa9b2b1);                 // only seen if a wall is missing
  scene.fog = new THREE.Fog(0xa9b2b1, 4000, 16000);             // a little air, for the floor far away
  const sun = SimShop.light(renderer, scene);
  const mill = Mill.build(scene, lcdTexture);
  const shop = SimShop.build(scene, mill.cabinet);
  SimShop.reflect(renderer, scene);
  const cutting = new SimPhysics.Cutting(SimHeat.Gpu.able(renderer) ? new SimHeat.Gpu(renderer) : null), flying = new SimPhysics.Flying(mill);
  const water = SimWater.Water.able(renderer) ? new SimWater.Water(renderer, mill, flying, sun) : null;
  if (water) water.tankMesh = shop.tank;

  // How many pixels to a point. A Retina phone has 3: all of them while the view stands
  // still, 2 while it turns, and fewer where the computer cannot keep up. While nothing moves
  // at all there is time for every pixel, and for two to a point on a screen that has fewer:
  // from far away small parts are only a pixel wide and would look jagged.
  const phone = matchMedia("(max-width:820px), (max-height:480px)");
  let most = 3, still = true, idle = false, share = 1;                       // `share`: of these pixels, when the computer is slow
  const density = () => {
    const { clientWidth: w, clientHeight: h } = canvas.parentElement;
    const all = devicePixelRatio > 2 && w * h * devicePixelRatio ** 2 > 4.5e6 ? 2 : devicePixelRatio;
    if (idle && still && most > 1) return Math.min(Math.max(all, w * h * 4 > 6e6 ? all : 2), 3);
    return Math.min(all, most, still ? 3 : 2) * share;
  };
  /** "full", or "fast" for a computer that cannot keep up. */
  function picture(kind) {
    const full = kind === "full";
    most = full ? 3 : 1; share = 1;
    renderer.setPixelRatio(density());
    sun.shadow.mapSize.setScalar(full && !phone.matches ? 2048 : 1024);
    if (sun.shadow.map) { sun.shadow.map.dispose(); sun.shadow.map = null; }
    renderer.shadowMap.needsUpdate = true;
    flying.detail = !full ? 0.4 : phone.matches ? 0.6 : 1;
    if (water) water.on = full && !water.failed;                                // else the simple drops
  }
  picture("full");

  const camera = new THREE.PerspectiveCamera(38, 1, 5, 14000);
  camera.up.set(0, 0, 1);
  const orbit = new THREE.OrbitControls(camera, canvas);
  orbit.enableDamping = true;
  orbit.maxDistance = 4000;

  const VIEWS = {
    machine: () => [[1050, -2500, 1050], [130, 60, 40]],
    forks: () => [[-170, -1380, -490], [0, -230, -495]],
    base: () => [[-1010, -1260, 65], [0, 130, -334]],
    hob: () => [[-68, -260, 136], [19, -75, 38]],
    work: () => [[230, -420, 330], [0, 0, 20]],
    cabinet: () => [[-900, 2150, 420], [-90, 900, -110]],
    x: () => [[380, -520, 900], [110, 190, 560]],
    y: () => [[960, -330, 900], [310, 260, 380]],
    z: () => [[mill.carriage.position.x + 340, mill.bridge.position.y + 20, 1190], [mill.carriage.position.x, mill.bridge.position.y + 101, 1110]],      // from the side, through the window at the brake
    a: () => [[1150, -1370, 465], [110, 45, -95]],
    tools: () => [[820, 2050, 860], [0, 800, 340]],
    change: () => [[-165, -280, 390], [0, 480, 335]],          // from the front, past the spindle at the arm and the pot behind it
    pot: () => [[-420, 920, 620], [0, 527, 330]],           // upright pockets and arm
    setter: () => [[260, -330, 420], [-60, 200, 120]],
    screen: () => {
      mill.panel.updateWorldMatrix(true, false);
      // Far enough to see the whole screen and the keys below it.
      const tan = Math.tan(camera.fov * Math.PI / 360);
      if (phone.matches) {                                     // the glass alone, below the row of buttons: the keys are on the page
        const H = canvas.parentElement.clientHeight, strip = 58;
        const far = Math.max((Mill.SCREEN.h + 6) / 2 / tan * H / (H - strip), (Mill.SCREEN.w + 6) / 2 / tan / camera.aspect);
        const up = strip * far * tan / H, spot = (y) => mill.panel.localToWorld(mill.panel.worldToLocal(mill.glass.getWorldPosition(new THREE.Vector3())).add(new THREE.Vector3(0, y, up))).toArray();
        return [spot(-far), spot(0)];
      }
      const d = Math.max((Mill.SCREEN.h + 165) / 2 / tan, (Mill.SCREEN.w + 70) / 2 / tan / camera.aspect);
      const at = (y) => mill.panel.localToWorld(new THREE.Vector3(0, y, -42)).toArray();
      return [at(-d), at(0)];
    },
  };
  let near = false, stood = 0;                                 // is this a close view, and from how far
  const whole = () => Math.min(orbit.maxDistance, 2900 * Math.max(1, 1.6 / camera.aspect));
  let fly = null, doors = 0, doorsTo = 0;                       // the cabinet opens for its own view
  let place = "machine", home = null, landed = false;           // the view chosen last, and where its camera stands
  function goTo(name, now) {
    place = name; home = null; landed = !!now;
    doorsTo = name === "cabinet" ? 1 : 0;
    mill.openChain(name === "pot"); shop.tower.visible = name !== "pot"; renderer.shadowMap.needsUpdate = true;
    near = !["machine", "cabinet", "screen"].includes(name); stood = 0;
    settle();
    document.body.classList.toggle("screen", name === "screen");
    if (phone.matches && !now) { resize(); scrollTo(0, 0); }
    const [eye, target] = VIEWS[name]().map((v) => new THREE.Vector3(...v));
    // A tall, narrow window has to stand further back.
    if (name !== "screen" && camera.aspect < 1.6) eye.sub(target).multiplyScalar(1.6 / camera.aspect).add(target);
    if (now) { camera.position.copy(eye); orbit.target.copy(target); fly = null; return; }
    fly = { t: 0, eye0: camera.position.clone(), at0: orbit.target.clone(), eye, target };
  }
  document.querySelectorAll("[data-view]").forEach((b) => b.addEventListener("click", () => goTo(b.dataset.view)));
  canvas.addEventListener("wheel", () => { fly = null; }, { passive: true });

  function resize() {
    const { clientWidth: w, clientHeight: h } = canvas.parentElement;
    renderer.setPixelRatio(density());
    renderer.setSize(w, h, false);
    camera.aspect = w / h;
    camera.updateProjectionMatrix();
  }
  new ResizeObserver(() => { settle(); resize(); draw(0); }).observe(canvas.parentElement);
  // Keep status beside the controls when an overlay would cover the touchscreen.
  function settle() {
    const drives = $("drives");
    const side = phone.matches || place === "screen" ||
      (document.body.classList.contains("split") && canvas.parentElement.clientWidth < 780);
    if (side && !drives.closest("aside")) document.querySelector("aside > .keys").after(drives);
    if (!side && !drives.closest("main")) document.querySelector("main").append(drives);
  }
  phone.addEventListener("change", settle);
  settle();
  /** The picture as it is now. Every picture comes from here, so that none looks different. */
  function draw(seconds) {
    // From far away nothing is close to the camera: depth is finer without that part.
    const near = Math.min(40, Math.max(5, camera.position.distanceTo(orbit.target) / 60));
    if (Math.abs(near / camera.near - 1) > 0.2) { camera.near = near; camera.updateProjectionMatrix(); }
    if (water && water.on) {
      try { water.render(scene, camera, seconds, last, flying.group.visible); return; } catch (e) { console.error(e); water.on = false; water.failed = true; renderer.setRenderTarget(null); }
    }
    renderer.render(scene, camera);
  }
  // Nothing is drawn while the picture is scrolled away.
  let inSight = true;
  new IntersectionObserver((e) => { inSight = e[e.length - 1].isIntersecting; }).observe(canvas);
  resize();
  goTo("machine", true);

  // ----- the address says what is shown, and a link brings it back (sim_link.js)
  const asked = SimLink.read(location.hash, [...$("demo").options].map((o) => o.value), Object.keys(VIEWS));
  if (asked.demo) $("demo").value = asked.demo;
  if (asked.speed) $("speed").value = asked.speed;
  for (const [id, on] of [["cabin", asked.enclosure], ["clear", asked.clear]]) if (location.hash.length > 1) $(id).checked = !!on;
  let shown = "", ran = false, starting = false, said = null;  // the demo in miniOS, and whether it was started
  // A narrow window stands further back: a link holds the distance for a wide one.
  const back = () => (place === "screen" ? 1 : Math.max(1, 1.6 / camera.aspect));
  function visit() {
    if (asked.view) goTo(asked.view, true);
    if (!asked.eye) return;
    const at = new THREE.Vector3(...asked.at);
    camera.position.set(...asked.eye).sub(at).multiplyScalar(back()).add(at); orbit.target.copy(at);
    fly = null; landed = false; home = null; stood = 0;
    if (!["cabinet", "screen"].includes(place)) near = camera.position.distanceTo(at) < 0.62 * whole();
  }
  function address() {
    if (!last) return;                                        // no picture yet: a tab in the background draws none
    ran = starting || running(last) || (ran && !stopped && [6, 8].includes(last.program_state));      // done, or waiting at M0
    const s = { demo: shown, view: place, split: document.body.classList.contains("split"), run: ran && !!shown, speed: $("speed").value, enclosure: $("cabin").checked, clear: $("clear").checked };
    if (!fly && !(home && home[0].distanceTo(camera.position) < 3 && home[1].distanceTo(orbit.target) < 3)) {
      s.eye = camera.position.clone().sub(orbit.target).divideScalar(back()).add(orbit.target).toArray(); s.at = orbit.target.toArray();
    }
    const now = SimLink.write(s);
    // Only when it stands still: browsers allow a page about three changes a second.
    if (now === said && now !== location.hash) history.replaceState(history.state, "", now);
    said = now;
  }
  // Another link put into the same tab: begin again with it.
  window.addEventListener("hashchange", () => location.reload());
  // RESET, wait for the drives, START. Gives up 20 s after the first picture (a tab in the background draws none), or when somebody presses something.
  function startAsked() {
    starting = true;
    let until = Infinity;
    call((o) => o.reset());
    const wait = setInterval(() => {
      if (last && until === Infinity) until = performance.now() + 20000;
      const ready = last && !last.estop && AXES.every((a) => last["cia_" + a] === 4 && !last["fault_" + a]);
      if (starting && !ready && performance.now() < until && !dead) return;
      clearInterval(wait);
      if (starting && ready) press.start();
      setTimeout(() => { starting = false; }, 1000);
    }, 250);
  }

  // ----- miniOS
  const get = async (url) => {
    const r = await fetch(url, { cache: "no-cache" });       // asks whether it is still the latest
    if (!r.ok) throw new Error(`${url}: ${r.status}`);
    return r;
  };
  let expanded=null, download="";
  function showProgram(name,template){
    if(download) URL.revokeObjectURL(download);
    expanded=null; download="";
    $("shapePost").hidden=true;
    const posted=/^demo_shape(_helix)?\.ngc$/.test(name);
    $("program").readOnly=posted;
    if(posted){
      const job=SimShape.plan(name.includes("helix"));
      const text=SimShape.post(job,template);
      expanded=new TextEncoder().encode(text);
      const link=$("shapePost");
      link.hidden=false;
      link.download=name;
      link.href=download=URL.createObjectURL(new Blob([expanded],{type:"text/plain"}));
      $("program").value=text.slice(0,text.lastIndexOf("\n",3500))+"\n(Excerpt only. The complete program streams during START.)";
    }else $("program").value=template;
  }
  let wasm, os = null, dead = "", last = null, crash = "";
  let stopped = false;                                        // miniOS calls a stopped program complete too
  try {
    const [bin, demo] = await Promise.all([get("miniOS.wasm"), get($("demo").value)]);
    wasm = await bin.arrayBuffer();
    showProgram($("demo").value,await demo.text());
    shown = $("demo").value;
  } catch (e) {
    $("hint").textContent = `miniOS did not load (${e.message}). Build it with "make wasm" and open this page through machines/serve.sh.`;
    $("hint").className = "stop";
    return;
  }

  /** miniOS stops with a trap when it panics. Nothing may go on after that. */
  function call(fn) {
    if (!os || dead) return undefined;
    try { return fn(os); } catch (e) {
      dead = e.message || String(e);
      console.error(e);
      return undefined;
    }
  }
  async function powerUp() {
    os = null; dead = ""; mill.forget(); crash = ""; flying.clear(); if (water) water.clear();
    os = await MiniOS.load(wasm, (l) => console.debug(l));
    os.fitBrake($("brake").checked);
    os.spindleFault(+$("spindle_fault").value);
    os.truth(truth);
    load();
    $("mains").textContent = "Cut the power";
  }
  let refused = false;                                        // because a program runs: RESET ends it, then it is loaded
  function load() {
    const ok = call((o) => expanded ? o.loadGenerated(expanded) : o.loadProgram($("program").value));
    refused = !ok && !!os && !dead && running(call((o) => o.state()));
    $("loaded").textContent = ok ? (expanded ? "Streaming "+(expanded.length/1e6).toFixed(1)+" MB · simulation only." : "Loaded.") : refused ? "miniOS is still running the program before it. Press RESET: that stops it and loads this one."
      : dead || !os ? "Not loaded: miniOS is not running." : "Not loaded: the text is over 256 KB. Open it as a file.";
    return !!ok;
  }
  // Large files stay on this computer's disk and are read as the program runs.
  async function openFile(file) {
    let ok = false;
    try { ok = !!os && await os.loadFile(file); } catch (e) { console.error(e); }
    const mb = file.size / 1048576;
    $("loaded").textContent = ok ? `Loaded ${file.name} (${mb < 1 ? Math.ceil(file.size / 1024) + " KB" : mb.toFixed(1) + " MB"}).`
      : file.size > 1024 * 1048576 ? "Not loaded: the file is over 1024 MB."
      : "Not loaded: a program is running, or the file cannot be read.";
    if (ok) { shown = ""; showProgram("",""); }
    if (ok) $("program").value = os.readProgram().slice(0, 4000) + (file.size > 4000 ? "\n(the rest is in the file)" : "");
  }
  $("open").addEventListener("click", () => $("file").click());
  $("file").addEventListener("change", (e) => { if (e.target.files[0]) openFile(e.target.files[0]); e.target.value = ""; });
  $("program").addEventListener("input", () => { refused = false; shown = ""; $("loaded").textContent = "Changed. Load it to use it."; });
  $("load").addEventListener("click", load);

  const running = (s) => !!s && s.program_state >= 2 && s.program_state <= 5;
  const press = {
    reset: () => {
      crash = ""; if (running(last)) stopped = true;
      call((o) => o.reset());
      if (refused) setTimeout(() => { if (refused && load()) setUp(); }, 300);
    },
    start: () => { stopped = false; if (last && last.program_state !== 2 && !last.hold) mill.forget(); call((o) => o.start()); },
    hold: () => call((o) => o.hold()),
    estop: () => call((o) => o.estop()),
  };
  for (const k of Object.keys(press)) $(k).addEventListener("click", () => { starting = false; press[k](); });
  // Crooked: up to 1.5 mm and 1.5 degrees from where the program expects it.
  const askew = () => { const r = () => (Math.random() * 2 - 1) * 1.5; return $("crooked").checked ? { x: r(), y: r(), turn: r() } : {}; };
  // A machine as it comes from assembly: lines up to 0.03 mm beside their place, axes up
  // to 0.1 mm in a metre out of square, rails bent by a few micrometres.
  let truth = new Array(33).fill(0);
  const LINE = (i) => i < 8 && !(i & 2);
  // They turn by up to 50 urad as they run, and differ in length by as much as 6 K would do.
  // SAG is that of the frame, from scripts/mill_sag.py.
  const SAG = [1.5e-6, 0, 0.00024];
  const size = (i) => (LINE(i) ? 0.03 : i < 11 ? 1e-4 : i < 23 ? (i & 1 ? 0.007 : 0.003) : i < 28 ? 5e-5 : 7e-5);
  function spoil() {
    truth = truth.map((_, i) => (!$("errors").checked ? 0 : i < 30 ? (Math.random() * 2 - 1) * size(i) : SAG[i - 30]));
    mill.spoil(truth);
    const beam = [0, 1].map(() => $("errors").checked ? Math.round((Math.random() * 2 - 1) * 60) / 1000 : 0);      // M37 P3 finds it
    call((o) => { o.truth(truth); o.setter(...beam); });
    const um = (i) => { const v = Math.round(truth[i] * (LINE(i) ? 1e3 : 1e6)); return (v < 0 ? "" : "+") + v; };
    $("truth").textContent = $("errors").checked ? `Really: line of A in Y ${um(0)}, Z ${um(1)} µm, tilted about Y ${um(2)}, Z ${um(3)} µrad; line of C in X ${um(4)}, Y ${um(5)} µm, tilted about X ${um(6)}, Y ${um(7)} µrad; from square X to Y ${um(8)}, X to Z ${um(9)}, Y to Z ${um(10)} µrad; the rails of X, Y and Z are bent by ${[0, 1, 2].map((a) => (1000 * Math.max(...[0, 2].map((k) => Math.abs(truth[11 + 4 * a + k])))).toFixed(1)).join(", ")} µm; at the end of its travel X has pitched by ${um(23)} and rolled by ${um(24)} µrad, Y pitched by ${um(25)}, rolled by ${um(26)} and yawed by ${um(27)}; Y is ${um(28)} and Z ${um(29)} µm in a metre longer than X; the table gives way as its own weight makes it; the laser is ${beam.map((v) => (v < 0 ? "" : "+") + Math.round(v * 1000)).join(" and ")} µm beside its place in Y and Z (M37 P3). miniOS does not know this.` : "";
  }
  $("errors").addEventListener("change", spoil);
  // The plan view never changes encoder stock or skips controller motion.
  // Draw both a complete disc and the tooth being cut, in a radial frame.
  const seek=$("shapeSeek"), play=$("shapePlay"), plot=$("shapePlot").getContext("2d");
  let frameId=0, finished;
  function stopPreview() {
    cancelAnimationFrame(frameId);frameId=0;play.textContent="Replay cuts";
  }
  function preview() {
    const job=mill.block.job;
    if(!job) return;
    const {w,path}=job, done=+seek.value, per=path.length;
    const k=Math.max(0,Math.ceil(done/per)-1), count=done-k*per, pitch=Math.PI*2/w.z;
    const cur=SimShape.section(job);
    for(let i=0;i<count;i++) SimShape.cut(cur,path[i].end);
    const ctx=plot;
    ctx.setTransform(2,0,0,2,0,0);
    ctx.fillStyle="#102732";ctx.fillRect(0,0,288,172);
    const polar=(r,a)=>ctx.lineTo(r*Math.cos(a),r*Math.sin(a));
    function profile(sec) {
      polar(w.tip,-pitch/2);
      const low=sec?sec.lo[0]:0, high=sec?sec.hi[0]:0;
      for(let i=1;i<=8;i++) polar(w.tip,-pitch/2+(low+pitch/2)*i/8);
      if(sec){
        for(let i=0;i<=sec.n;i++) polar(Math.max(sec.floor,w.tip-i*sec.dr),sec.lo[i]);
        for(let i=sec.n;i>=0;i--) polar(Math.max(sec.floor,w.tip-i*sec.dr),sec.hi[i]);
      }
      for(let i=1;i<=8;i++) polar(w.tip,high+(pitch/2-high)*i/8);
    }
    ctx.save();ctx.translate(77,80);ctx.scale(1.56,-1.56);ctx.rotate(Math.PI/2);
    ctx.beginPath();
    for(let i=0;i<w.z;i++){
      profile(i<k?finished:i===k?cur:null);
      ctx.rotate(pitch);
    }
    ctx.closePath();ctx.fillStyle="#b6cbd1";ctx.fill();
    ctx.restore();
    ctx.save();ctx.beginPath();ctx.rect(155,8,130,138);ctx.clip();
    ctx.translate(219,82);ctx.scale(10,-10);ctx.rotate(Math.PI/2);ctx.translate(-40,0);
    ctx.beginPath();profile(cur);ctx.lineTo(32,8);ctx.lineTo(32,-8);ctx.closePath();
    ctx.fillStyle="#b6cbd1";ctx.fill();
    ctx.beginPath();profile(finished);ctx.lineWidth=.13;ctx.strokeStyle="#44d6be";ctx.stroke();
    if(count){
      const p=path[count-1].end;
      ctx.beginPath();ctx.arc(p.x,p.y,SimShape.tool,0,2*Math.PI);
      ctx.fillStyle="#ffb75e88";ctx.fill();ctx.strokeStyle="#ffc26c";ctx.stroke();
    }
    ctx.restore();ctx.fillStyle="#d9ecee";ctx.font="12px Segoe UI, sans-serif";
    ctx.fillText("Top face",51,163);ctx.fillText("Space "+(k+1)+" / "+w.z,185,163);
    $("shapeCount").textContent=done.toLocaleString()+" / "+job.total.toLocaleString();
  }
  seek.oninput=()=>{stopPreview();preview();};
  play.onclick=()=>{
    if(frameId){stopPreview();return;}
    const start=performance.now(), first=+seek.value===+seek.max?0:+seek.value;
    play.textContent="Pause";
    const tick=now=>{
      seek.value=Math.min(+seek.max,first+Math.floor((now-start)*seek.max/20000));
      preview();
      if(+seek.value<+seek.max) frameId=requestAnimationFrame(tick);else stopPreview();
    };
    frameId=requestAnimationFrame(tick);
  };
  const minutes=t=>Math.floor(Math.round(t/60)/60)+" h "+String(Math.round(t/60)%60).padStart(2,"0")+" min";
  $("hobOpen").onclick=()=>{
    const b=mill.block;
    if(last && running(last)) return;
    stopPreview();
    SimHob.open(b.shaping?b.job:{helix:!!(b.hobbing && b.want.helix)},SimPhysics.MATERIAL[cutting.material],wasm,b.hobbing?SimHob.demo:undefined);
  };
  function study() {
    stopPreview();
    const j=mill.block.job;
    if(!j) return;
    finished=SimShape.section(j);
    for(const p of j.path) SimShape.cut(finished,p.end);
    seek.max=j.total;seek.value=j.total;
    $("shapeTitle").textContent=(j.helix?"6° helix · 8 µm crown":"Spur involute")+" · Ø"+(2*j.w.tip).toFixed(2);
    preview();
    updateLoads();
  }
  function updateLoads(){
    const j=mill.block.job;
    if(!j) return;
    const mat=SimPhysics.MATERIAL[cutting.material], force=mill.block.load=SimShape.loads(j,mat);
    $("shapeStats").textContent=mat.name+" · estimated Z cutting force\n"+
      Math.round(force.peak)+" N rough peak · "+Math.round(force.finishPeak)+" N finish peak\n"+
      minutes(SimShape.seconds(j))+" estimated cycle · "+(force.volume/1000).toFixed(2)+" cm³ chips";
  }
  const renew = () => {
    mill.stock($("stock").value, askew()); mill.forget();
    $("hobDemo").hidden = !mill.block.hobbing;
    $("shapeStudy").hidden = !mill.block.shaping;
    $("shapeStatus").textContent = ""; study();
  };
  $("block").addEventListener("click", renew);
  $("sweep").addEventListener("click", () => flying.clear());
  $("material").addEventListener("change", (e) => { cutting.material = e.target.value; updateLoads(); });
  $("fluid").addEventListener("change", (e) => { flying.group.visible = e.target.checked; });
  $("picture").addEventListener("change", (e) => { byHand = true; picture(e.target.value); resize(); });
  $("stock").addEventListener("change", renew);
  $("crooked").addEventListener("change", renew);
  let set = null;                                             // the demo whose work is not on the table yet
  $("demo").addEventListener("change", async () => {
    const d = $("demo");
    try { const name=d.value, data=await (await get(name)).text(); if(name!==d.value) return; showProgram(name,data); } catch (e) { $("loaded").textContent = `Not loaded (${e.message}).`; return; }
    shown = d.value; ran = starting = false;
    set = d.selectedOptions[0].dataset;
    if (load()) setUp();                                      // else the work in the machine stays
  });
  function setUp() {
    if (!set) return;
    const { stock, material, crooked, errors, look } = set;
    set = null;
    $("crooked").checked = !!crooked;
    if (errors && !$("errors").checked) { $("errors").checked = true; spoil(); }
    $("stock").value = stock;
    $("material").value = cutting.material = material || "aluminium";
    renew();
    if (look) goTo(look);
  }
  const map = new SimMap.Map3(scene);
  $("map").addEventListener("change", () => { nextTable = 0; });
  // The enclosure is only seen if someone asks for it, but it is always there: its walls stop the
  // coolant and its apron stays. Then it is whole in the views from afar; in the close ones, and
  // when someone goes close, the panels between the eye and the work are out of the way.
  function cutAway() {
    const d = camera.position.distanceTo(orbit.target);
    if (fly) stood = 0;
    else if (!stood) stood = d;
    else if (Math.abs(d / stood - 1) > 0.15) { stood = d; near = d < 0.62 * whole(); }
    if (mill.cutAway(near ? camera.position : null, !$("cabin").checked)) renderer.shadowMap.needsUpdate = true;
  }
  let doorSaid = 0;
  function showCabin() {
    const on = $("cabin").checked;                           // a browser may remember the tick
    $("door_row").hidden = !on;
    if (!on && last && last.door > 0) call((o) => o.door(false));      // nobody would see why nothing starts
  }
  $("cabin").addEventListener("change", showCabin);
  showCabin();
  $("door").addEventListener("click", () => {
    const why = call((o) => o.door(!(last && last.door > 0)));
    doorSaid = why ? performance.now() + 6000 : 0;
    $("door_text").textContent = why || "";
  });
  $("clear").addEventListener("change", (e) => mill.seeThrough(e.target.checked));
  $("path").addEventListener("change", (e) => { mill.path.line.visible = mill.lathePath.line.visible = e.target.checked; });
  $("brake").addEventListener("change", (e) => call((o) => o.fitBrake(e.target.checked)));
  $("spindle_fault").addEventListener("change", (e) => call((o) => o.spindleFault(+e.target.value)));
  $("fault").addEventListener("click", () => call((o) => o.driveFault(3)));
  $("slip").addEventListener("click", () => call((o) => o.slip()));
  $("square").addEventListener("click", () => {
    if (!call((o) => o.squareY())) $("skew").textContent = "Press RESET first: the drives have to be on.";
  });
  $("mains").addEventListener("click", () => {
    if (last && !last.mains) { powerUp(); return; }
    call((o) => o.cutMains());
    $("mains").textContent = "Power up again";
  });

  // ----- fingers: the glass and the hard keys take them, the rest turns the view
  const ray = new THREE.Raycaster();
  function hit(e) {
    const r = canvas.getBoundingClientRect();
    ray.setFromCamera(new THREE.Vector2((e.clientX - r.left) / r.width * 2 - 1, 1 - (e.clientY - r.top) / r.height * 2), camera);
    return ray.intersectObjects([mill.glass, ...Object.values(mill.keys)])[0] || null;
  }
  const pixel = (uv) => [Math.min(FB.w - 1, Math.floor(uv.x * FB.w)), Math.min(FB.h - 1, Math.floor((1 - uv.y) * FB.h))];
  let finger = null;                                         // { id, x, y } on the glass
  let keyDown = null;
  function lift() {
    if (finger) { const f = finger; finger = null; call((o) => o.touch(f.x, f.y, false)); }
    if (keyDown) { keyDown.position.y = keyDown.userData.rest; keyDown = null; }
    orbit.enabled = true;
  }
  $("split").addEventListener("click", () => {
    lift();
    const old = back();
    split(!document.body.classList.contains("split"));
    resize();
    if (place === "screen" || fly || landed) goTo(place, true);
    else camera.position.sub(orbit.target).multiplyScalar(back() / old).add(orbit.target);
    settle();
    const q = new URLSearchParams(location.hash.slice(1));
    q.set("split", document.body.classList.contains("split") ? "1" : "0");
    history.replaceState(history.state, "", "#" + q);
    said = null;
  });
  function panelTouch(e) {
    const rect = lcd.getBoundingClientRect();
    const x = Math.floor((e.clientX - rect.left) * FB.w / rect.width);
    const y = Math.floor((e.clientY - rect.top) * FB.h / rect.height);
    if (x < 0 || x >= FB.w || y < 0 || y >= FB.h) { lift(); return; }
    finger = { id: e.pointerId, x, y, panel:true };
    call((o) => o.touch(x, y, true));
  }
  lcd.addEventListener("pointerdown", (e) => {
    if (e.button !== 0 || finger || keyDown) return;
    lcd.setPointerCapture(e.pointerId);
    panelTouch(e);
  });
  lcd.addEventListener("pointermove", (e) => {
    if (finger?.panel && finger.id === e.pointerId) panelTouch(e);
  });
  for (const event of ["pointerup","pointercancel","lostpointercapture"]) {
    lcd.addEventListener(event, (e) => { if (finger?.panel && finger.id === e.pointerId) lift(); });
  }
  // Capture phase: this has to run before the orbit controls see the press.
  canvas.addEventListener("pointerdown", (e) => {
    fly = null;
    if (e.button !== 0 || finger) return;
    const h = hit(e);
    if (!h) return;
    orbit.enabled = false;
    canvas.setPointerCapture(e.pointerId);
    if (h.object === mill.glass) {
      const [x, y] = pixel(h.uv);
      finger = { id: e.pointerId, x, y };
      call((o) => o.touch(x, y, true));
    } else {
      keyDown = h.object;
      keyDown.position.y += 4;
      press[keyDown.userData.key]();
    }
  }, true);
  canvas.addEventListener("pointermove", (e) => {
    if (finger && !finger.panel && e.pointerId === finger.id) {
      const h = hit(e);
      // Off the edge of the glass is off the screen, as with a real finger.
      if (!h || h.object !== mill.glass) { lift(); return; }
      [finger.x, finger.y] = pixel(h.uv);
      call((o) => o.touch(finger.x, finger.y, true));
    } else if (!e.buttons) {
      canvas.style.cursor = hit(e) ? "pointer" : "grab";
    }
  });
  // A jog button must never stay pressed because the page lost the finger.
  for (const ev of ["pointerup", "pointercancel", "lostpointercapture"]) canvas.addEventListener(ev, () => { if (!finger?.panel) lift(); });
  window.addEventListener("blur", lift);
  document.addEventListener("visibilitychange", lift);

  // ----- what the operator is told
  const AXES = ["x", "y", "y2", "z", "a", "c", "s", "chain", "arm"];
  function hint(s) {
    const E = MiniOS.PROGRAM_STATES, tool = mill.held;
    if (dead) return [`miniOS stopped: ${dead}. Reload the page.`, true];
    if (!s.mains) return ["The power is off. Springs hold the brakes of the head and the table shut; miniOS itself is still running.", true];
    if (s.estop && Math.abs(s.skew) > s.max_skew) return ["The two sides of Y drifted apart, so miniOS stopped everything. Press RESET, square the bridge, then RESET again.", true];
    if (s.estop) return ["E-STOP. Press RESET to switch the drives on again.", true];
    if (crash) return [`${crash} Press RESET, get a new workpiece, then START again.`, true];
    if (s.changer_crash === 20) return ["The stylus of the probe broke: it was pushed too far into something. Reload the page.", true];
    if (s.changer_crash === 21) return ["The arm swung a tool in a jaw that was not locked. Reload the page.", true];
    if (s.changer_crash >= 8) return [["The spindle lock was pressed while the spindle turned.", "The spindle lock was pressed between two of its teeth.", "The motor turned against the spindle lock."][s.changer_crash - 8] + " Reload the page.", true];
    if (s.changer_crash) return ["The tool changer moved in a wrong order and hit something. Reload the page.", true];
    if (s.changer_state === 2) return ["The tool change stopped part way. Go on with it on miniOS's tool change page.", true];
    if (s.changer_state === 1) return ["Changing the tool.", false];
    if (s.setter_state === 1) return ["Measuring the tool in the laser beam.", false];
    if (s.probe_state === 1) return [`The probe is measuring. ${call((o) => o.probeText()) || ""}`, false];
    if (s.squaring) return ["Squaring the bridge. Press RESET when it has stopped.", false];
    if (s.fault_y && Math.abs(s.skew) > s.max_skew) return ["The two sides of Y are out of square, so Y is locked. Press “Square the bridge”, then RESET.", true];
    if (AXES.some((a) => s["fault_" + a])) return ["An axis has a fault. Press RESET to clear it.", true];
    if (AXES.some((a) => s["cia_" + a] !== 4)) return ["The drives are off. Press RESET to switch them on.", false];
    if (s.spin_held) return [`miniOS holds the machine because of its spindle: ${(call((o) => o.spindleText()) || "").toLowerCase()}. See SERVICE, SPINDLE on its panel.`, true];
    if (s.door > 0) return ["The door is open, so miniOS starts nothing by itself. Close it, then press START.", false];
    if (s.hold) return ["Held on the path. Press START to go on.", false];
    if (s.program_state === 7) return [`The program stopped in line ${s.program_fault_line}: ${call((o) => o.faultText()) || "stopped by the machine"}.`, true];
    if (s.program_state === 8) return [`The program waits in line ${s.program_line} (M0). Everything is off, so the door may be opened. Press START to go on.`, false];
    if (running(s)) return [`${E[s.program_state]}, line ${s.program_line}. Feed ${s.feed} mm/min, ${s.table_turning ? `table ${Math.abs(s.table_rpm)}` : `spindle ${Math.abs(s.spindle_rpm)}`} rpm.${tool ? ` T${s.tool_held}: ${tool.item.name}, ${tool.item.maker} ${tool.item.code}.` : ""}`, false];
    if (s.program_state === 6 && (mill.path.n || mill.lathePath.n) && !stopped) return ["The program is finished. Press START to run it again, or get a new workpiece first.", false];
    return ["Ready. Press START, or operate miniOS on its touchscreen.", false];
  }
  const rows = ["x","y","z","a","c","s","y2","chain","arm"].map(a => {
    const tr = document.createElement("tr");
    for (let c = 0; c < 8; ++c) tr.appendChild(document.createElement("td"));
    const td = [...tr.children], slot = document.createElement("td");
    slot.className="slot";
    tr.prepend(slot);
    td[0].dataset.axis=a;
    td[0].textContent = {x:"X",y:"Y1 left",y2:"Y2 right",z:"Z",a:"A output",c:"C table",s:"S spindle",chain:"Tool chain",arm:"Tool arm"}[a];
    if (a==="y" || a==="y2") tr.dataset.group="gantry";
    if (a==="chain" || a==="arm") tr.dataset.group="changer";
    document.querySelector("#drives tbody").appendChild(tr);
    return { a, tr, slot, td };
  });
  const text = (el, t) => { if (el.textContent !== t) el.textContent = t; };
  TiltStudy.panel(document);
  let lastA, stillSince = 0;
  const fixture = SimHob.fixture, shoulder = fixture.shoulder;
  const r = fixture.base / 2, neck = fixture.nose / 2;
  $("gapFixture").setAttribute("d", "M"+(-r)+" 0V"+shoulder+"H"+(-neck)+"V"+fixture.height+
    "H"+neck+"V"+shoulder+"H"+r+"V0Z");
  $("gapBlank").setAttribute("y",fixture.height);
  function drawGapHead() {
    const lift=$("gapDesign").value==="projecting"?SimHob.projection.lift:0;
    const b=SimHob.headBounds(lift),diameter=Number($("gapSize").value);
    $("gapPlatter").setAttribute("x",-diameter/2);
    $("gapPlatter").setAttribute("width",diameter);
    const rect=([l,r,b,t],color)=>`<rect x="${l}" y="${b}" width="${r-l}" height="${t-b}" fill="${color}"/>`;
    const rows=[168.4,181.4,194.4,213.4].map(start=>[-1,1].map(s=>rect([36.25*s-6.25,36.25*s+6.25,
      start,start+13],"#8ce1bd")).join("")).join("");
    $("gapHousing").innerHTML=rect(b.ram,"#87949e")+rect(b.rail,"#d86626")+
      rect(b.flange,"#51606d")+rect(b.nose,"#3a4852")+rect(b.shaft,"#3a4852")+rect(b.seal,"#5e747f")+
      rect([-52,52,154,230],"#3a4852")+rows;
  }
  $("gapSize").addEventListener("change",drawGapHead);
  $("gapDesign").addEventListener("change",drawGapHead);
  drawGapHead();

  function showTilt(s, now) {
    if (mill.block.hobbing) {
      const a=s.pos_a/1e4, y=s.pos_y/1e4, z=s.pos_z/1e4;
      $("gapHead").setAttribute("transform","translate("+y+" "+z+")");
      $("gapTable").setAttribute("transform","rotate("+(-a)+" 0 25)");
      const stock=SimHob.platterGaps(a,y,z);
      const lift=$("gapDesign").value==="projecting"?SimHob.projection.lift:0;
      const g=SimHob.platterGaps(a,y,z,0,Number($("gapSize").value)/2,lift);
      const bound=v=>v>0?"≥ "+(Math.floor(v*10)/10).toFixed(1)+" mm":"check overlap";
      text($("gapCompare"),"Closest feature now, current "+bound(Math.min(...Object.values(stock)))+
        " / selection "+bound(Math.min(...Object.values(g))));
      const close=Math.min(...Object.values(g))<5;
      $("gapReadout").style.color=close?"#b44020":"";
      text($("gapReadout"),(close?"Below 5 mm bound / ":"")+"A "+a.toFixed(2)+"° · platter to rail "+bound(g.rail)+
        " · ram "+bound(g.ram)+" · nose / seal / flange "+bound(Math.min(g.flange,g.nose,g.seal,g.shaft)));
    }
    const preview = $("aClamp");
    if (s.pos_a !== lastA || Math.abs(s.cmd_a - s.pos_a) > 1 || !s.mains) {
      lastA = s.pos_a;
      stillSince = now;
      preview.checked = false;
    }
    preview.disabled = now - stillSince < 500 || !s.mains;
    const locked = preview.checked && !preview.disabled;
    mill.indexClamp(locked);
    text($("aState"), (locked ? "Both clamps and axial locks seated" : "Both clamps and locks released") +
      (s.brake_a_closed ? " · holding brake on" : " · holding brake off") +
      " · one simulated A output");
  }
  function driveTable(s) {
    const ok = s.mains && s.bus_state===8 && !s.bus_fault;
    const show = (id,label,bad) => {
      const el = $(id);
      text(el,label);
      el.classList.toggle("bad",!!bad);
    };
    show("busState", "ec0 · " + (s.mains ? MiniOS.BUS_STATES[s.bus_state] || "Offline" : "Power off") + " · " + s.slaves + " slaves", !ok);
    show("busTiming", s.period_us + " µs", s.period_us!==250);
    show("busWkc", ok ? "WKC "+s.lrw_wkc+"/"+s.lrw_expected : "WKC —", !ok || !s.lrw_expected || s.lrw_wkc!==s.lrw_expected);
    const pair = ok && s.rings_paired;
    show("busRings", "05 EL5042 · " + (pair ? "C + S paired" : !ok ? "Offline" :
      !s.ring_c_ok && !s.ring_s_ok ? "No feedback" : !s.ring_c_ok ? "C missing" : !s.ring_s_ok ? "S missing" : "Frame mismatch"), !pair);
    for (const { a, tr, slot, td } of rows) {
      text(slot,String(s["slot_"+a]).padStart(2,"0"));
      tr.toggleAttribute("data-moving",ok && tr.dataset.group==="changer" &&
        tr.lastCount!==undefined && tr.lastCount!==s["enc_"+a]);
      tr.lastCount=s["enc_"+a];
      const spindle = a === "s", cia = s["cia_" + a], turns = s["enc_" + a] / s["cpr_" + a];
      text(td[1], s.mains ? MiniOS.DRIVE_STATES[cia] || "Unknown" : "No power");
      td[1].className = cia === 7 || !s.mains ? "bad" : "";
      const al = s.mains ? s["al_" + a] : 0;
      text(td[2], (MiniOS.BUS_STATES[al & 15] || "?") + (al & 16 ? "!" : ""));
      td[2].className = al === 8 ? "" : "bad";
      text(td[3], s.mains ? "0x" + (s["sw_" + a] & 0xffff).toString(16).padStart(4, "0") : "–");
      text(td[4], spindle ? (s.lock_ring >= 1000 ? `held at ${(s.lock_mdeg < 0 ? (((turns % 1) + 1) % 1) * 360 : s.lock_mdeg / 1000).toFixed(1)}°` : `${Math.abs(s.spindle_rpm)} rpm`) : a === "chain" ? `pocket ${((Math.round(s.pos_chain / s.units_per_mm * s.pockets.length / 360) % s.pockets.length) + s.pockets.length) % s.pockets.length + 1}` : `${(s["pos_" + a] / s.units_per_mm).toFixed(4)} ${a === "a" || a === "c" || a === "arm" ? "°" : "mm"}`);
      text(td[5], spindle ? "" : `${((s["cmd_" + a] - s["pos_" + a]) / s.units_per_mm).toFixed(4)}`);
      text(td[6], s["enc_" + a].toLocaleString("en"));
      text(td[7], turns.toFixed(2));
    }
  }
  const showResponse = Harmonics.panel(ChassisData, document);
  function table(s) {
    const turning = !!s.table_turning, held = mill.held;
    showResponse(Math.round(turning ? s.table_rpm : s.spindle_rpm), SimPhysics.toothCount(held), turning);
    $("hobOpen").disabled=running(s);
    SimHob.report($("gearLoad"),s);
    $("material").disabled=!!s.gear_step;
    if (mill.block.shaping) {
      const b=mill.block;
      const strokes=b.strokes;
      const locked=s.lock_state===3 && s.lock_ring===1000;
      $("shapeStatus").textContent = `${locked ? "Lock engaged" : "Lock open"} · ${strokes}/${b.job.total} strokes · ${(s.pos_c/1e4).toFixed(3)}° C`;
    }
    text($("skew"), `The encoders are ${(Math.abs(s.enc_y2 - s.enc_y) / 10240).toFixed(3)} mm apart. miniOS stops the machine at ${(s.max_skew / s.units_per_mm).toFixed(1)} mm.`);
    const c = cutting.out, deg = (v) => `${v.toFixed(v < 100 ? 1 : 0)} °C`;
    const say = { rate: `${(c.rate * 0.06).toFixed(1)} cm³/min`, power: `${c.power.toFixed(0)} W`, force: c.power ? `${c.force.toFixed(0)} N, up to ${c.peak.toFixed(0)}` : "0 N", grip: c.power && c.ae >= 0.05 ? `${c.ap.toFixed(1)} × ${c.ae.toFixed(1)} mm` : "–", chip: c.power ? `${(c.h * 1000).toFixed(0)} µm, ${deg(c.chip)}` : "–", edge: c.power ? deg(c.edge) : "–",
      limit: c.limit ? `${c.limit.toFixed(1)} mm${c.ap > c.limit ? ", now over it" : ""}` : "–", scale: $("heat").value === "2" ? `white is ${deg(20 + (cutting.full || 0))}` : "",
      torque: `${c.torque.toFixed(2)} Nm`, bend: `${c.bend.toFixed(1)} µm`, tool: deg(c.tool), hot: deg(c.hot), grow: `${c.grow.toFixed(1)} µm`,
      chips: `${(cutting.chipVolume / 1000).toFixed(1)} cm³`, coolant: ["off", "flood", "mist", "flood and mist"][s.coolant & 3] };
    const drive=SimPhysics.C_DRIVE;
    const nm=s.trq_c*drive.peak/1000;
    const duty=SimPhysics.cDuty(nm,turning ? s.table_rpm : 0);
    const electrical=CAxis.speed(s.table_rpm);
    say.frequency=turning ? Math.abs(s.table_rpm)+" rpm · "+electrical.hz.toFixed(1)+" Hz"+(electrical.within?"":" · over limit") : "Turning off";
    say.restraint=turning || s.gear_step ? "Release required · unverified" : "No clamp feedback modelled";
    say.motor=nm.toFixed(2)+" N\u00b7m / "+drive.peak+" · "+duty.status;
    say.winding=duty.loss===null ? "Above continuous rating" :
      Math.round(duty.loss)+" W at "+duty.current.toFixed(1)+" A RMS";
    if(s.gear_step) say.torque="S "+(s.gear_now_s/1000).toFixed(2)+" / C "+(s.gear_now_c/1000).toFixed(2)+" N·m";
    if (mill.block.shaping) {
      // The rotary cutting model cannot infer loads from a stationary insert.
      for (const k of ["power","force","torque","bend","tool","hot","grow","limit"]) say[k] = "Unmodelled";
      const b=mill.block;
      if(b.active>=0 && b.load) {
        const f=b.load.stroke(b.active);
        say.force="≈ "+Math.round(f)+" N axial";
        const feed=b.job.path[b.active].finish?SimShape.finishFeed:SimShape.roughFeed;
        say.power="≈ "+(f*feed/60000).toFixed(2)+" W at "+feed+" mm/min";
      } else { say.force="–"; say.power="–"; }
      say.chips = mill.block.removed.toFixed(2) + " mm³";
    }
    for (const k of Object.keys(say)) text($("c_" + k), say[k]);
    const which = $("map").value;
    text($("map_text"), map.show(which, which ? call((o) => o.accuracy()) || null : null));
    text($("door"), s.door > 0 ? "Close the door" : "Open the door");
    if (performance.now() > doorSaid) text($("door_text"), s.door > 0 ? "No program starts while it is open." : s.door_locked ? "Locked." : "");
    const [msg, bad] = hint(s);
    if ($("hint").textContent !== msg) $("hint").textContent = msg;
    $("hint").className = bad ? "stop" : "";
  }

  // ----- every frame
  const SLICE = 4;                                           // ms of machine time per look
  let before = performance.now(), owed = 0, nextTable = 0, nextDrives = 0, loaded = false;
  let quick = 0, grown = -1e9, patience = 12000;
  const shadowAt = {};
  const MOVING = { enc_x: 15000, enc_y: 15000, enc_z: 15000, enc_a: 72, enc_c: 72, enc_chain: 1000, enc_arm: 100, tool_held: 1, arm_low: 4, arm_bolts: 4, shutter: 2, jaw_0: 1, jaw_1: 1, door: 2 };
  let busy = 0, slow = 0, pictures = 0, lastTurn = 0, lastMove = 0, heavy = 0, byHand = false;                              // frames in a row that took too long
  function runMachine(ms) {
    owed += ms;
    while (owed >= SLICE && os && !dead) {
      owed -= SLICE;
      call((o) => {
        if(!last?.gear_step) o.x.sim_gear_model(SimPhysics.MATERIAL[cutting.material].kc,100,160,80,15);
        o.step(SLICE); o.feedFile();
      });
      const before = last;
      last = call((o) => o.state()) || last;
      if (last && last.estop && running(before)) stopped = true;
      if (!last) continue;
      const wrong = mill.run(last);
      if (wrong && !last.estop && running(last)) crash = wrong;
      call((o) => mill.feel(o, last));
      // The cut loads the motors, and miniOS's panel shows their torque.
      const c = cutting.step(SLICE / 1000, last, mill.block, mill.held, mill.tip);
      if (c.power > 0 || loaded) { loaded = c.power > 0; call((o) => o.cutLoad(c.onTable || last.gear_step ? 0 : c.torque, c.onTable && !last.gear_step ? c.torque : 0, c.f)); if (!c.onTable) call((o) => o.shake(c.shake)); }
    }
  }
  // Whoever loads a tool of the library on the panel also puts it in the pocket.
  function fitTools() {
    for (let n = 1; n < mill.tools.length; ++n) {
      const t = call((o) => o.tool(n, SimTools.ZERO_LENGTH)), was = mill.tools[n];
      if (!t || (was && was.id === t.id && was.ext === t.ext && was.real)) continue;
      mill.setTool(n, t.id, t.ext);
      mill.tune(n, t.length, t.side);
      mill.tools[n].real = true;
    }
  }
  // Pictures the graphics card has been given and not finished: two at most, or the machine
  // would answer late. Reading from the card waits for all of them whatever its fence says, so
  // when the heat has numbers to fetch (sim_heat.js), the next picture starts with none left.
  const card = renderer.capabilities.isWebGL2 ? renderer.getContext() : null, sent = [];
  function cardBusy(now) {
    while (sent.length && (now - sent[0][1] > 1000 || card.clientWaitSync(sent[0][0], 0, 0) !== card.TIMEOUT_EXPIRED)) card.deleteSync(sent.shift()[0]);
    return sent.length >= (cutting.heat.ready && cutting.heat.ready() ? 1 : 2);
  }
  let drawn = before;
  function frame(now) {
    requestAnimationFrame(frame);
    // After a pause (another tab), go on from here; do not catch up.
    const step = Math.min(now - before, 100);
    before = now;
    if (os) {
      const began = performance.now();
      runMachine(step * Number($("speed").value));
      // Read the bus at 10 Hz even while the GPU is still drawing the mill.
      if (last && now >= nextDrives) { nextDrives = now + 100; driveTable(last); }
      busy += performance.now() - began;
    }
    if (cardBusy(now)) return;
    const dt = Math.min(now - drawn, 100), late = now - drawn - busy;     // `late`: without the machine's own time
    drawn = now; busy = 0;
    if (os) {
      const pic = call((o) => o.screen());
      if (pic) {
        lcd2d.putImageData(new ImageData(pic.pixels, FB.w, FB.h), 0, 0, pic.x, pic.y, pic.w, pic.h);
        lcdTexture.needsUpdate = true;
      }
      if (last) {
        mill.brakeState(!!last.brake_fitted, !!last.brake_closed);
        showTilt(last, now);
        // Drops and chips fly at the pace of the clock on the wall, however fast the machine runs.
        if (flying.group.visible) { flying.step(Math.min(dt / 1000, 0.04), last, cutting); flying.draw(); }
        cutting.heat.flush();
        for (const skin of mill.block.skins || [mill.block.mesh.material]) cutting.paint(skin, Number($("heat").value));
        mill.refresh(last);
        mill.openDoor(last.door / 1000, !!last.door_locked);
        mill.conveyor.run(Math.min(dt / 1000, 0.04), !!(last.coolant & 8));
        shop.update(last, now, running(last));
        if (doors !== doorsTo) { doors += Math.max(-0.03, Math.min(0.03, doorsTo - doors)); mill.openCabinet(doors); if (doors === doorsTo) renderer.shadowMap.needsUpdate = true; }
        if (now >= nextTable || dead) { nextTable = now + 100; fitTools(); table(last); }
      }
    }
    if (fly) {
      fly.t = Math.min(1, fly.t + dt / 700);
      const k = fly.t * fly.t * (3 - 2 * fly.t);
      camera.position.lerpVectors(fly.eye0, fly.eye, k);
      orbit.target.lerpVectors(fly.at0, fly.target, k);
      if (fly.t === 1) { fly = null; landed = true; }
    }
    const turned = orbit.update() || !!fly;
    SimShop.inside(orbit.target); SimShop.inside(camera.position); camera.lookAt(orbit.target);
    if (landed) { landed = false; home = [camera.position.clone(), orbit.target.clone()]; }
    cutAway();
    if (turned) lastTurn = now;
    const gone = last && Object.entries(MOVING).some(([a, much]) => Math.abs((last[a] || 0) - (shadowAt[a] || 0)) >= much);
    if (gone || (last && (last.coolant || running(last) || Math.abs(last.spindle_rpm) > 1 || Math.abs(last.table_rpm) > 1))) lastMove = now;
    const rests = heavy < 3000 && now - Math.max(lastMove, lastTurn) > 1200;
    if (still !== now - lastTurn > 250 || idle !== rests) {
      still = now - lastTurn > 250; idle = rests;
      if (density() !== renderer.getPixelRatio()) resize();
    }
    if (!inSight) { pictures = 2; slow = 0; return; }
    // Too slow: a tenth fewer pixels at a time, which is hard to see, then simple coolant and
    // coarser shadows. Fast again for a while: they come back. Each time that turns out to
    // be too early it waits twice as long. Before drawing, as a new size clears the picture.
    // A browser that thinks nobody is looking gives one picture a second: that is not a slow computer.
    if (idle) { if (late < 400 && !document.hidden) heavy = late > 90 ? heavy + late : Math.max(0, heavy - late); }      // too much even at rest: then never again
    else if (late < 400 && !document.hidden && !byHand && $("picture").value === "full") {
      slow = late > 50 ? slow + late : Math.max(0, slow - 2 * late);
      quick = late < 36 ? quick + late : 0;                      // a tenth more each way is a quarter more pixels: that stays below 50
      const least = Math.min(1, 0.8 / Math.min(devicePixelRatio, 3));
      if (slow > 3000) {
        slow = 0;
        if (now - grown < 15000) patience = Math.min(patience * 2, 240000);
        if (share > least + 0.01) { share = Math.max(least, share * 0.9); resize(); } else { $("picture").value = "fast"; picture("fast"); resize(); }
      } else if (quick > patience && share < 1) { quick = 0; grown = now; share = Math.min(1, share / 0.9); resize(); }
    }
    // Shadows go with the parts that throw them: at once when the machine moves, else now and then for the chips.
    renderer.shadowMap.autoUpdate = false;
    // A millimetre and a half is a dot of the shadow; the rotary axes count in steps of half a degree.
    if (gone || ++pictures % 6 === 0) { if (last) for (const a in MOVING) shadowAt[a] = last[a]; renderer.shadowMap.needsUpdate = true; }
    draw(dt / 1000);
    if (card) { const mark = card.fenceSync(card.SYNC_GPU_COMMANDS_COMPLETE, 0); if (mark) { sent.push([mark, now]); card.flush(); } }
  }
  await powerUp();
  if (asked.demo) { set = $("demo").selectedOptions[0].dataset; setUp(); }
  if (asked.clear) mill.seeThrough(true);
  visit();
  requestAnimationFrame(frame);
  setInterval(address, 400);
  if (asked.run) startAsked();

  // For the browser's console and for tests.
  window.sim = { mill, cutting, flying, water, shop, picture, camera, orbit, goTo, renderer, scene, run: runMachine, state: () => last, os: () => os,
                 lcd, screenPoint(x, y) {                     // framebuffer pixel -> window pixel
                   const v = mill.glass.localToWorld(new THREE.Vector3((x / FB.w - 0.5) * Mill.SCREEN.w, (0.5 - y / FB.h) * Mill.SCREEN.h, 0)).project(camera);
                   const r = canvas.getBoundingClientRect();
                   return [r.left + (v.x + 1) / 2 * r.width, r.top + (1 - v.y) / 2 * r.height];
                 } };
})();
