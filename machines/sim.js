// SPDX-License-Identifier: MIT OR Apache-2.0
// The page of the browser machine: runs miniOS.wasm in step with the clock,
// shows its screen on the panel of the mill and passes touches back.
"use strict";

(async () => {
  const $ = (id) => document.getElementById(id);
  const canvas = $("view");
  const FB = { w: 1080, h: 1920 };

  // ----- the picture of the touchscreen
  const lcd = document.createElement("canvas");
  lcd.width = FB.w; lcd.height = FB.h;
  const lcd2d = lcd.getContext("2d");
  const lcdTexture = new THREE.CanvasTexture(lcd);
  lcdTexture.encoding = THREE.sRGBEncoding;

  // ----- scene
  const renderer = new THREE.WebGLRenderer({ canvas, antialias: true });
  renderer.setPixelRatio(Math.min(devicePixelRatio, 2));
  renderer.outputEncoding = THREE.sRGBEncoding;
  renderer.shadowMap.enabled = true;
  renderer.shadowMap.type = THREE.PCFSoftShadowMap;
  lcdTexture.anisotropy = renderer.capabilities.getMaxAnisotropy();
  const scene = new THREE.Scene();
  scene.background = new THREE.Color(0xdfe4e1);
  scene.fog = new THREE.Fog(0xdfe4e1, 3500, 7000);
  scene.add(new THREE.HemisphereLight(0xffffff, 0x8b948d, 0.5));
  const sun = new THREE.DirectionalLight(0xfff6e8, 0.62);
  sun.position.set(-1100, -1700, 2100);
  sun.castShadow = true;
  sun.shadow.mapSize.set(2048, 2048);
  Object.assign(sun.shadow.camera, { left: -1300, right: 1300, top: 1500, bottom: -1300, near: 200, far: 5200 });
  sun.shadow.bias = -0.0006; sun.shadow.normalBias = 1.2;
  scene.add(sun);
  const mill = Mill.build(scene, lcdTexture);

  const camera = new THREE.PerspectiveCamera(38, 1, 5, 9000);
  camera.up.set(0, 0, 1);
  const orbit = new THREE.OrbitControls(camera, canvas);
  orbit.enableDamping = true;
  orbit.maxDistance = 4000;

  const VIEWS = {
    machine: () => [[1050, -2500, 1050], [130, 60, 40]],
    work: () => [[230, -420, 330], [0, 0, 20]],
    x: () => [[380, -520, 900], [110, 190, 560]],
    y: () => [[900, -420, 980], [170, 330, 380]],
    z: () => [[430, -330, 1180], [mill.carriage.position.x, mill.bridge.position.y + 101, 1010]],
    a: () => [[-420, -860, 300], [-40, 0, 0]],
    screen: () => {
      mill.panel.updateWorldMatrix(true, false);
      // Far enough to see the whole screen and the keys below it.
      const tan = Math.tan(camera.fov * Math.PI / 360);
      const d = Math.max((Mill.SCREEN.h + 165) / 2 / tan, (Mill.SCREEN.w + 70) / 2 / tan / camera.aspect);
      const at = (y) => mill.panel.localToWorld(new THREE.Vector3(0, y, -42)).toArray();
      return [at(-d), at(0)];
    },
  };
  let fly = null;
  function goTo(name, now) {
    $("drives").hidden = name === "screen";                    // it would cover the keys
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
    renderer.setSize(w, h, false);
    camera.aspect = w / h;
    camera.updateProjectionMatrix();
  }
  new ResizeObserver(resize).observe(canvas.parentElement);
  resize();
  goTo("machine", true);

  // ----- miniOS
  const get = async (url) => {
    const r = await fetch(url);
    if (!r.ok) throw new Error(`${url}: ${r.status}`);
    return r;
  };
  let wasm, os = null, dead = "", last = null, tip = null, crash = false;
  let stopped = false;                                        // miniOS calls a stopped program complete too
  try {
    const [bin, demo] = await Promise.all([get("miniOS.wasm"), get("demo_5axis.ngc")]);
    wasm = await bin.arrayBuffer();
    $("program").value = await demo.text();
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
    os = null; dead = ""; tip = null; crash = false;
    os = await MiniOS.load(wasm, (l) => console.debug(l));
    os.fitBrake($("brake").checked);
    load();
    $("mains").textContent = "Cut the power";
  }
  function load() {
    const ok = call((o) => o.loadProgram($("program").value));
    $("loaded").textContent = ok ? "Loaded." : "Not loaded: a program is running, or the text is over 256 KB: open it as a file.";
  }
  // Large files stay on this computer's disk and are read as the program runs.
  async function openFile(file) {
    let ok = false;
    try { ok = !!os && await os.loadFile(file); } catch (e) { console.error(e); }
    const mb = file.size / 1048576;
    $("loaded").textContent = ok ? `Loaded ${file.name} (${mb < 1 ? Math.ceil(file.size / 1024) + " KB" : mb.toFixed(1) + " MB"}).`
      : file.size > 1024 * 1048576 ? "Not loaded: the file is over 1024 MB."
      : "Not loaded: a program is running, or the file cannot be read.";
    if (ok) $("program").value = os.readProgram().slice(0, 4000) + (file.size > 4000 ? "\n(the rest is in the file)" : "");
  }
  $("open").addEventListener("click", () => $("file").click());
  $("file").addEventListener("change", (e) => { if (e.target.files[0]) openFile(e.target.files[0]); e.target.value = ""; });
  $("program").addEventListener("input", () => { $("loaded").textContent = "Changed. Load it to use it."; });
  $("load").addEventListener("click", load);

  const running = (s) => !!s && s.program_state >= 2 && s.program_state <= 5;
  const press = {
    reset: () => { crash = false; if (running(last)) stopped = true; call((o) => o.reset()); },
    start: () => { stopped = false; if (last && last.program_state !== 2 && !last.hold) mill.path.clear(); call((o) => o.start()); },
    hold: () => call((o) => o.hold()),
    estop: () => call((o) => o.estop()),
  };
  for (const k of Object.keys(press)) $(k).addEventListener("click", press[k]);
  $("block").addEventListener("click", () => { mill.block.renew(); mill.path.clear(); });
  $("clear").addEventListener("change", (e) => mill.seeThrough(e.target.checked));
  $("path").addEventListener("change", (e) => { mill.path.line.visible = e.target.checked; });
  $("brake").addEventListener("change", (e) => call((o) => o.fitBrake(e.target.checked)));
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
    if (finger && e.pointerId === finger.id) {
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
  for (const ev of ["pointerup", "pointercancel", "lostpointercapture"]) canvas.addEventListener(ev, lift);
  window.addEventListener("blur", lift);
  document.addEventListener("visibilitychange", lift);

  // ----- what the operator is told
  const AXES = ["x", "y", "y2", "z", "a", "c", "s"];
  function hint(s) {
    const E = MiniOS.PROGRAM_STATES;
    if (dead) return [`miniOS stopped: ${dead}. Reload the page.`, true];
    if (!s.mains) return ["The power is off. The brake holds the head by its spring; miniOS itself is still running.", true];
    if (s.estop && Math.abs(s.skew) > s.max_skew) return ["The two sides of Y drifted apart, so miniOS stopped everything. Press RESET, square the bridge, then RESET again.", true];
    if (s.estop) return ["E-STOP. Press RESET to switch the drives on again.", true];
    if (crash) return ["The tool ran into the block while it was not turning. Press RESET, then START again.", true];
    if (s.squaring) return ["Squaring the bridge. Press RESET when it has stopped.", false];
    if (s.fault_y && Math.abs(s.skew) > s.max_skew) return ["The two sides of Y are out of square, so Y is locked. Press “Square the bridge”, then RESET.", true];
    if (AXES.some((a) => s["fault_" + a])) return ["An axis has a fault. Press RESET to clear it.", true];
    if (AXES.some((a) => s["cia_" + a] !== 4)) return ["The drives are off. Press RESET to switch them on.", false];
    if (s.hold) return ["Held on the path. Press START to go on.", false];
    if (s.program_state === 7) return [`The program stopped in line ${s.program_fault_line}: ${call((o) => o.faultText()) || "stopped by the machine"}.`, true];
    if (running(s)) return [`${E[s.program_state]}, line ${s.program_line}. Feed ${s.feed} mm/min, spindle ${Math.abs(s.spindle_rpm)} rpm.`, false];
    if (s.program_state === 6 && mill.path.n && !stopped) return ["The program is finished. Press START to run it again, or get a new block first.", false];
    return ["Ready. Press START, or operate miniOS on its touchscreen.", false];
  }
  const rows = AXES.map((a, i) => {
    const tr = document.createElement("tr");
    for (let c = 0; c < 8; ++c) tr.appendChild(document.createElement("td"));
    tr.children[0].textContent = ["X", "Y left", "Y right", "Z", "A", "C", "Spindle"][i];
    document.querySelector("#drives tbody").appendChild(tr);
    return { a, td: [...tr.children] };
  });
  const text = (el, t) => { if (el.textContent !== t) el.textContent = t; };
  function table(s) {
    for (const { a, td } of rows) {
      const spindle = a === "s", cia = s["cia_" + a], turns = s["enc_" + a] / s["cpr_" + a];
      text(td[1], s.mains ? MiniOS.DRIVE_STATES[cia] : "No power");
      td[1].className = cia === 7 || !s.mains ? "bad" : "";
      text(td[2], spindle ? `${Math.abs(s.spindle_rpm)} rpm` : `${(s["pos_" + a] / s.units_per_mm).toFixed(4)} ${a === "a" || a === "c" ? "°" : "mm"}`);
      text(td[3], spindle ? "" : `${((s["cmd_" + a] - s["pos_" + a]) / s.units_per_mm).toFixed(4)}`);
      text(td[4], s["enc_" + a].toLocaleString("en"));
      text(td[5], turns.toFixed(2));
      text(td[6], "0x" + (s["sw_" + a] & 0xffff).toString(16).padStart(4, "0"));
      text(td[7], !s.mains ? "" : MiniOS.BUS_STATES[s["al_" + a] & 15] || "?");
    }
    text($("skew"), `The encoders are ${(Math.abs(s.enc_y2 - s.enc_y) / 10240).toFixed(3)} mm apart. miniOS stops the machine at ${(s.max_skew / s.units_per_mm).toFixed(1)} mm.`);
    const [msg, bad] = hint(s);
    if ($("hint").textContent !== msg) $("hint").textContent = msg;
    $("hint").className = bad ? "stop" : "";
  }

  // ----- every frame
  const SLICE = 4;                                           // ms of machine time per look
  let before = performance.now(), owed = 0, nextTable = 0;
  function runMachine(ms) {
    owed += ms;
    while (owed >= SLICE && os && !dead) {
      owed -= SLICE;
      call((o) => { o.step(SLICE); o.feedFile(); });
      const before = last;
      last = call((o) => o.state()) || last;
      if (last && last.estop && running(before)) stopped = true;
      const p = mill.pose(last);
      if (tip && (p.p.some((v, i) => Math.abs(v - tip.p[i]) > 1e-4) || p.u.some((v, i) => Math.abs(v - tip.u[i]) > 1e-6))) {
        const turning = Math.abs(last.spindle_rpm) > 100;
        const touched = mill.block.pass(tip, p, turning);
        if (touched && !turning && !last.estop && running(last)) crash = true;
        mill.path.add(tip.p, p.p, touched);
      } else if (tip) continue;
      tip = p;
    }
  }
  function frame(now) {
    requestAnimationFrame(frame);
    // After a pause (another tab), go on from here; do not catch up.
    const dt = Math.min(now - before, 100);
    before = now;
    if (os) {
      runMachine(dt * Number($("speed").value));
      const pic = call((o) => o.screen());
      if (pic) {
        lcd2d.putImageData(new ImageData(pic.pixels, FB.w, FB.h), 0, 0, pic.x, pic.y, pic.w, pic.h);
        lcdTexture.needsUpdate = true;
      }
      if (last) {
        mill.brakeState(!!last.brake_fitted, !!last.brake_closed);
        if (now >= nextTable || dead) { nextTable = now + 100; table(last); }
      }
    }
    if (fly) {
      fly.t = Math.min(1, fly.t + dt / 700);
      const k = fly.t * fly.t * (3 - 2 * fly.t);
      camera.position.lerpVectors(fly.eye0, fly.eye, k);
      orbit.target.lerpVectors(fly.at0, fly.target, k);
      if (fly.t === 1) fly = null;
    }
    orbit.update();
    renderer.render(scene, camera);
  }
  await powerUp();
  requestAnimationFrame(frame);

  // For the browser's console and for tests.
  window.sim = { mill, camera, orbit, goTo, renderer, scene, run: runMachine, state: () => last, os: () => os,
                 lcd, screenPoint(x, y) {                     // framebuffer pixel -> window pixel
                   const v = mill.glass.localToWorld(new THREE.Vector3((x / FB.w - 0.5) * Mill.SCREEN.w, (0.5 - y / FB.h) * Mill.SCREEN.h, 0)).project(camera);
                   const r = canvas.getBoundingClientRect();
                   return [r.left + (v.x + 1) / 2 * r.width, r.top + (1 - v.y) / 2 * r.height];
                 } };
})();
