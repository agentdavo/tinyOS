// SPDX-License-Identifier: MIT OR Apache-2.0
// The page of the machine's frame: exploded view, parts list and flat patterns, from
// the data that scripts/mill_structure.py --page writes to sim_parts.js.
"use strict";

(() => {
  const $ = (id) => document.getElementById(id);
  CAxis.panel($("cLockStudy"));
  const { lines, shapes, groups, order, result, spindle, design } = Parts;
  const text = (tag, s, cls) => { const e = document.createElement(tag); e.textContent = s; if (cls) e.className = cls; return e; };
  const f1 = (v) => v.toFixed(1), whole = (v) => Math.round(v).toLocaleString("en");
  function material(q) {
    if (q.stock.includes("42CrMo4 QT")) return "42CrMo4+QT";
    if (q.stock.includes("42CrMo4")) return "42CrMo4";
    if (q.stock.includes("Normalised C45")) return "C45+N";
    if (q.kind === "bought") return "";
    if (q.part === "spindle" && q.kind === "turned") return "steel, see note";
    if (/stainless/.test(q.note)) return "1.4301";
    if (q.kind === "sheet") return "DC01";
    if ((q.kind === "plate" && q.t >= 6) || q.stock.startsWith("S355,")) return "S355J2+N";
    if (q.part === "trunnion") return "grade pending";
    return "S355J2";
  }
  const sizeOf = (q) => (q.kind === "plate" || q.kind === "sheet" ? `${q.t} × ${f1(q.size[0])} × ${f1(q.size[1])}`
    : q.kind === "section" ? `${q.stock}, ${f1(q.size[0])} long` : q.kind === "turned" || q.kind === "milled" ? `${q.stock}, ${f1(q.t)} long` : q.stock);

  // ----- the picture
  const canvas = $("view");
  const renderer = new THREE.WebGLRenderer({ canvas, antialias: true });
  renderer.setPixelRatio(Math.min(window.devicePixelRatio, 2));
  const scene = new THREE.Scene();
  scene.background = new THREE.Color(0xdfe3e1);
  const camera = new THREE.PerspectiveCamera(32, 1, 10, 30000);
  camera.up.set(0, 0, 1);
  const orbit = new THREE.OrbitControls(camera, canvas);
  scene.add(new THREE.HemisphereLight(0xffffff, 0x8d9793, 0.75));
  const sun = new THREE.DirectionalLight(0xffffff, 0.65);
  camera.add(sun); sun.position.set(-600, 900, 400); scene.add(camera);

  const tint = { plate: 0x9fb0b8, sheet: 0xc9d2d2, section: 0x7f98a8, turned: 0xb9b4a4, milled: 0xb9b4a4, bought: 0x53626b };
  const mats = {};
  const plane = new THREE.Plane(new THREE.Vector3(0, 1, 0), 0);
  for (const [k, c] of Object.entries(tint)) mats[k] = new THREE.MeshStandardMaterial({ color: c, metalness: 0.25, roughness: 0.6, side: THREE.DoubleSide });
  // The lower base is an assembly of its own: a little darker than what is bolted on it.
  for (const k of Object.keys(tint)) { mats["base " + k] = mats[k].clone(); mats["base " + k].color.multiplyScalar(0.62); }
  const cMaterials = {lock:new THREE.MeshStandardMaterial({color:0xc97731}), reader:new THREE.MeshStandardMaterial({color:0x268484}),
    stationary:new THREE.MeshStandardMaterial({color:0x637b8e}),
    turning:new THREE.MeshStandardMaterial({color:0xc1b491}), fastener:new THREE.MeshStandardMaterial({color:0x33424c})};
  const aMaterials = {"QTR stator":cMaterials.lock, "QTR rotor":cMaterials.turning,
    "Wheel support":cMaterials.reader, "Pinion support":cMaterials.reader,
    "A cooling jacket":cMaterials.stationary, "Brake and feedback reserve":cMaterials.fastener};
  const own = (q) => q.part === "trunnion" && aMaterials[q.name] ? aMaterials[q.name] : q.part === "cstage" ? (/^Lock (piston|facing)/.test(q.name) ? cMaterials.lock : q.name==="Readhead, C" ? cMaterials.reader : /screw|tie/.test(q.name) ? cMaterials.fastener :
    /inner|Platen|hub|Scale|rotor/.test(q.name) ? cMaterials.turning : cMaterials.stationary) : mats[(q.part === "base" ? "base " : "") + q.kind];
  const picked = new THREE.MeshStandardMaterial({ color: 0xd9601a, metalness: 0.1, roughness: 0.6, side: THREE.DoubleSide });
  const edgeMat = new THREE.LineBasicMaterial({ color: 0x2c363b });

  // Where each assembly goes when the machine is pulled apart; bought parts go with
  // the axis they belong to.
  const away = { feet: [0,0,-440], guides: [0,800,-340], mandrel: [0, -760, 760], cstage: [0, -760, 510], trunnion: [0, -930, -140], base: [0, 0, 0], walls: [0, 0, 330], bridge: [0, 0, 620], carriage: [0, -520, 760], ram: [0, -1000, 760], cradle: [0, -760, 120], rack: [0, 420, 260], arm: [0, 420, 520],
    conveyor: [0, 1100, -300], covers: [0, -260, -420], "bridge covers": [0, 330, 760], shutter: [0, 260, 40], "magazine cover": [0, 860, 420], cabinet: [0, 900, -60], "door left": [-120, 1200, -60], "door right": [120, 1200, -60], "cabin floor": [0, -900, -420], "cabin front": [0, -1350, 0],
    "cabin left": [-420, 0, 0], "cabin right": [420, 0, 0], "cabin top": [0, 0, 950], "cabin back": [0, 1250, 200], "cabin door": [0, -1600, 0], "cabin seals": [0, -1475, 0], spindle: [620, -1000, 700] };
  const byAxis = { Y: [0, 0, 260], X: [0, -260, 690], Z: [0, -760, 760], A: [0, -380, 60], C: [0, -760, 380], r: [0, -1000, 1050] };
  const pieces = shapes.map((s) => {
    const q = lines[s.i], at = new Float32Array(s.t.length * 3);
    s.t.forEach((k, i) => { for (let c = 0; c < 3; ++c) at[3 * i + c] = s.p[3 * k + c] / 10; });
    const g = new THREE.BufferGeometry();
    g.setAttribute("position", new THREE.BufferAttribute(at, 3));
    g.computeVertexNormals(); g.computeBoundingBox();
    const mesh = new THREE.Mesh(g, own(q));
    mesh.add(new THREE.LineSegments(new THREE.EdgesGeometry(g, 28), edgeMat));
    scene.add(mesh);
    const mid = g.boundingBox.getCenter(new THREE.Vector3());
    return { i: s.i, q, mesh, mid, out: new THREE.Vector3(...(q.part === "bought" ? byAxis[q.name.slice(-1)] || [0, 0, 0] : away[q.part])) };
  });
  const centre = {};
  for (const part of Object.keys(groups)) {
    const b = new THREE.Box3();
    pieces.filter((p) => p.q.part === part).forEach((p) => b.union(p.mesh.geometry.boundingBox));
    centre[part] = b.getCenter(new THREE.Vector3());
  }
  let shown = "", chosen = -1, dirty = true;
  // Unit-force strain energy totals. Each colour represents an entire load path.
  const budget = JSON.parse($("flexData").textContent);
  const loadGroup = q => {
    if (q.part==="spindle" && q.name.startsWith("Screw M8")) return "Spindle flange";
    if (q.part==="spindle" && /housing|Lantern/.test(q.name)) return "Ram and spindle housing";
    if (q.name==="Nut screw, X" || q.name==="X nut boss" || q.name==="Nut gusset" || q.name==="Nut toe") return "X guides and drive";
    if (q.name==="Nut screw, Y" || ["Nut housing","Housing screw"].includes(q.name)) return "Y guides and drive";
    if (q.part === "bought") {
      if (/^(Block|Rail|Ballscrew|Nut), [XYZ]$/.test(q.name)) return q.name.slice(-1) + " guides and drive";
      if (q.name.endsWith(", C")) return "C table and bearing";
    }
    return ({ram:"Ram and spindle housing", spindle:"PSC 40 shaft", bridge:"Bridge",
      base:"Base", walls:"Walls, rails, feet and residual", carriage:"Carriage", cradle:"Cradle",
      cstage:"C table and bearing", trunnion:"A interfaces"})[q.part];
  };
  const colours = ["#286b92","#389e9b","#b4bd62","#e39935","#c24532"];
  const heat = colours.map(color => new THREE.MeshLambertMaterial({color,side:THREE.DoubleSide}));
  const axis = () => $("flex").value === "Y" ? 1 : 0;
  const band = k => Math.min(4, Math.floor(Math.max(0,budget[k][axis()])/4));
  function showBudget() {
    const a = axis(), f = +$("force").value;
    $("load").textContent = f + " N";
    const rows = Object.entries(budget).sort((p,q) => q[1][a]-p[1][a]);
    const total = rows.reduce((s,p) => s + p[1][a],0);
    $("movement").textContent = "Indexed " + (a ? "Y" : "X") + " · " + (total*f/1000).toFixed(2) +
      " µm at spindle face · target ≤ " + (f/20).toFixed(2) + " µm";
    $("contributions").replaceChildren(...rows.map(([name, pair]) => {
      const tr = document.createElement("tr"), cell = text("td",name);
      cell.style.borderLeft = "10px solid " + colours[band(name)];
      cell.style.paddingLeft = "8px";
      tr.append(cell, text("td",(pair[a]*f/1000).toFixed(2)+" µm","n"),text("td",f1(100*pair[a]/total)+"%","n"));
      return tr;
    }));
    $("flexLoad").hidden = $("contributionTable").hidden = !$("flex").value;
  }
  const move = new THREE.Vector3();
  $("cabin").addEventListener("change", () => fit());
  // Spread the A cartridges along their two shaft axes in the isolated view.
  const aLift = {"Motor rear lid":180,"Motor bridge":230,"A cooling jacket":315,
    "QTR stator":415,"QTR rotor":510,"Rotor cup":585,"Motor bearing cover":660,
    "Belt backplate":745,"Wheel bearing cup":820,"Wheel support":875,"Wheel bearing lid":910,
    "Wheel spacer":940,"Pinion spindle":860,"18T pinion":990,"108T wheel":990,
    "Pulley index":990,"Synchronous belt":990,"Outer carrier":1140,"Belt guard":1290,
    "End cap":1330,"Brake and feedback reserve":1390};
  // Pull the C stack apart on its own axis. Keep each bolt circle in register.
  const cLift = {"Platen screw, C":315, "Platen, C":255, "Scale, C":218, "Scale screw, C":185,
    "Readhead, C":120, "Reader screw, C":35, "Reader pedestal, C":70, "Reader base screw, C":95,
    "Drive hub, C":143, "Inner ring screw, C":-95, "ZKLDF120 inner, C":50,
    "Outer ring screw, C":80, "ZKLDF120 outer, C":0, "Locating body, C":-195,
    "Lock piston, C":-74, "Lock facing, C":-35, "Lock return, C":12, "Lock travel stop, C":12, "Lock guide screw, C":60,
    "QTR rotor, C":-45, "QTR stator, C":-112, "Jacket sleeve, C":-150, "Water tail, C":-195, "Seat tie, C":-280};
  const servicePart = q => ["Nut housing","Housing screw","Foot","Carrier pad","Inner cheek","Heel","Foot spine","Block, Y","Rail, Y","Nut, Y","Ballscrew, Y","Nut screw, Y"].includes(q.name);
  const driveViews = {
    xdrive: ["X screw and matched pair", ["Bearing cover screw, X","Floating anchor, X","Housing of the left X bearing","Floating seat pad","Floating bearing of the screw, X","Fixed seat pad","X nut boss","Nut gusset","Nut toe"]],
    ydrive: ["Y fixed end", ["Rail pad"]]
  };
  function drivePart(view, name) {
    const axis=view[0].toUpperCase();
    return driveViews[view][1].includes(name) || name==="Mount of the "+axis+" motor" ||
      name==="Cover of the "+axis+" bearing" ||
      /^(Fixed bearing of the screw|Motor anchor|Locknut|Servo motor|Coupling|Ballscrew), /.test(name) && name.endsWith(", "+axis) ||
      view==="xdrive" && (name==="Nut, X" || name==="Nut screw, X");
  }
  const accent = color => new THREE.MeshStandardMaterial({color, side: THREE.DoubleSide});
  const frontInsert = accent(0x198a8d), rearInsert = accent(0x3569a4), track = accent(0xdb8031);
  // Windowed assembly view. The two centre edges have 196 mm of travel.
  let cycle=0;
  function stopScreen(){
    cancelAnimationFrame(cycle); cycle=0;
    $("screenPlay").textContent="Cycle screen";
  }
  $("screenPlay").onclick=()=>{
    if(cycle) return stopScreen();
    const start=performance.now();
    $("screenPlay").textContent="Pause";
    function tick(now){
      const t=Math.min(1,(now-start)/4000);
      $("apart").value=Math.round(100*Math.min(1,t*2.5,(1-t)*2.5));
      place();
      if(t<1)cycle=requestAnimationFrame(tick);else stopScreen();
    }
    cycle=requestAnimationFrame(tick);
  };
  function place() {
    const f = $("apart").value / 100, one = shown && shown !== "bought";
    const bed = shown === "supports";
    const service = shown === "service", stage = $("serviceStage");
    const drive=driveViews[shown];
    stage.hidden = !(service || bed || drive);
    if (drive) stage.textContent = drive[0]+(shown==="xdrive"?" · ZKLN2052-2RS-2AP · 46 mm boss":" · ZKLN2052-2Z")+" · orange mounting screws · schematic separation";
    if (bed) stage.textContent = "Outer skins hidden · orange pocket roofs · blue bearers and seat webs";
    $("motionLabel").textContent = service ? "Explode housing" : bed ? "Lift seat plates" : "Pull apart";
    $("screenControls").hidden=shown!=="shutter";
    if(shown==="shutter"){
      $("motionLabel").textContent="Open screen";
      $("screenLimits").textContent=(f===1?"OPEN":f===0?"SHUT":"MOVING")+" · "+(f*196).toFixed(1)+" mm";
    }
    if (service) stage.textContent = "Torque all 32 foot bolts first · remove the nut carrier to reach the outer bolt at Y202";
    // First the assemblies part, then their pieces.
    const far = one ? 0 : Math.min(1, f * 1.6), wide = one ? f : Math.max(0, (f - 0.35) / 0.65);
    for (const p of pieces) {
      p.mesh.visible = shown ? p.q.part === shown : $("cabin").checked || !p.q.part.startsWith("cabin ") || p.i === chosen;      // it would hide all the rest
      move.copy(p.mid).sub(centre[p.q.part]).multiplyScalar(p.q.part === "bought" ? 0 : wide * (one ? 1.1 : 0.55));
      if (p.q.part === "spindle") move.set(0, 0, move.z * 1.6);
      if (shown === "trunnion" && p.q.part === shown) {
        const x = Math.abs(p.mid.x);
        const shift = /^(Pinion support|Take-up cartridge)$/.test(p.q.name) ?
          (x < 460 ? 840 : 1080) : aLift[p.q.name] ?? Math.max(0,x-260);
        move.set(Math.sign(p.mid.x)*wide*shift,0,0);
      }
      if (p.q.part === "cstage") move.set(0,0,(cLift[p.q.name]||0)*wide*(one?1:.5));
      p.mesh.position.copy(p.out).multiplyScalar(far).add(move);
      if(!shown && p.q.part==="mandrel") p.mesh.visible = p.i === chosen;
      if(shown==="shutter"){
        const x=p.mid.x, n=p.q.name;
        // The drive carriage follows the right leading edge. Its wiper mate follows the left.
        const travel=n==="Front screen"?Math.sign(x)*49*(4-Math.floor(Math.abs(x)/49)):
          n==="Screen carriage"?196:n==="Centre wiper"?-196:0;
        p.mesh.position.set(travel*f,0,0);
      }
      const key = loadGroup(p.q);
      const mapped = $("flex").value && budget[key];
      p.mesh.material = p.i === chosen ? picked : mapped ? heat[band(key)] : own(p.q);
      if (bed) {
        const name = p.q.name;
        p.mesh.visible = ["base","feet","guides"].includes(p.q.part) && !["Outer skin","Nose cover"].includes(name);
        p.mesh.position.set(0, 0, name === "Seat" ? f * 310 : 0);
        if (p.i !== chosen && !mapped) {
          if (name === "Pocket roof") p.mesh.material = track;
          if (name === "Seat rib" || name === "Outer bearer") p.mesh.material = rearInsert;
        }
      }
      if (drive) {
        const name=p.q.name, x=shown==="xdrive";
        p.mesh.visible=drivePart(shown,name) && (x || p.mid.x>0);
        const anchor=name.startsWith("Motor anchor") || name==="Floating anchor, X";
        const slide=anchor ? 115 : name.startsWith("Mount of") ? 46 : 0;
        const along=name==="Bearing cover screw, X" ? 90 : name.startsWith("Servo") ? 145 : name.startsWith("Coupling") ? 96 :
          name.startsWith("Locknut") ? 64 : name.startsWith("Cover") ? 43 :
          name.startsWith("Fixed bearing") ? 20 : name==="Nut screw, X" ? 70 : name==="Nut, X" ? 32 : 0;
        p.mesh.position.set(x?along*f:0,x?-slide*f:along*f,x?0:slide*f);
        if(p.i!==chosen && (slide || along)) p.mesh.material=anchor ? track : slide ? frontInsert : rearInsert;
      }
      if (service) {
        const name = p.q.name;
        p.mesh.visible = servicePart(p.q);
        p.mesh.position.set(0,0,0);
        const dx = name==="Nut housing" ? 65 : name==="Housing screw" ? 120 : 0;
        p.mesh.position.set(Math.sign(p.mid.x)*dx*f,/^Nut( screw)?, Y$/.test(name) ? f*130 : 0,0);
        if (p.i !== chosen && dx) p.mesh.material = dx===65 ? frontInsert : track;
      }
      if ($("flex").value && !shown && !mapped && p.i !== chosen) p.mesh.visible = false;
    }
    dirty = true;
  }
  function fit() {
    place();
    const b = new THREE.Box3();
    for (const p of pieces) if (p.mesh.visible) b.union(p.mesh.geometry.boundingBox.clone().translate(p.mesh.position));
    const c = b.getCenter(new THREE.Vector3()), r = b.getSize(new THREE.Vector3()).length() / 2;
    const half = Math.atan(Math.tan(camera.fov / 360 * Math.PI) * Math.min(1, camera.aspect));
    orbit.target.copy(c);
    camera.position.set(-0.62, -1, 0.5).normalize().multiplyScalar(r / Math.sin(half) * (shown ? 1.15 : 0.95)).add(c);
    if (shown === "supports") {
      camera.position.set(1.3,-.73,.66).normalize().multiplyScalar(r / Math.sin(half)).add(c);
    }
    if (shown === "ydrive") {
      orbit.target.set(373,615,398);
      camera.position.set(.95,-.48,.85).normalize().multiplyScalar(203/Math.sin(half)).add(orbit.target);
    }
    if (shown === "xdrive") {
      orbit.target.set(8,195,546);
      camera.position.set(.54,-1,.63).normalize().multiplyScalar(417/Math.sin(half)).add(orbit.target);
    }
    if (shown === "service") {
      orbit.target.set(340,240,390);
      camera.position.set(1,-.74,.42).normalize().multiplyScalar(158 / Math.sin(half)).add(orbit.target);
    }
    orbit.update();
    dirty = true;
  }
  function draw() {
    const w = canvas.clientWidth, h = canvas.clientHeight;
    if (w && h && (canvas.width !== Math.floor(w * renderer.getPixelRatio()) || canvas.height !== Math.floor(h * renderer.getPixelRatio()))) {
      renderer.setSize(w, h, false); camera.aspect = w / h; camera.updateProjectionMatrix(); dirty = true;
    }
    if (dirty) { renderer.render(scene, camera); dirty = false; }
    requestAnimationFrame(draw);
  }
  orbit.addEventListener("change", () => { dirty = true; });

  // ----- a part: what it is, its flat pattern, its file
  const NS = "http://www.w3.org/2000/svg";
  function pattern(q) {
    const us = q.flat.map((p) => p[0]), vs = q.flat.map((p) => p[1]);
    const u0 = Math.min(...us), u1 = Math.max(...us), v0 = Math.min(...vs), v1 = Math.max(...vs), pad = Math.max(u1 - u0, v1 - v0) * 0.05;
    const svg = document.createElementNS(NS, "svg");
    svg.setAttribute("viewBox", `${u0 - pad} ${-v1 - pad} ${u1 - u0 + 2 * pad} ${v1 - v0 + 2 * pad}`);
    svg.setAttribute("role", "img"); svg.setAttribute("aria-label", `Flat pattern of ${q.name}`);
    const add = (tag, attrs) => { const e = document.createElementNS(NS, tag); for (const [k, v] of Object.entries({ fill: "none", stroke: "#1d2326", "vector-effect": "non-scaling-stroke", ...attrs })) e.setAttribute(k, v); svg.append(e); };
    add("polygon", { points: q.flat.map(([u, v]) => `${u},${-v}`).join(" "), fill: "#e4eaec" });
    for (const s of q.slots) add("polygon", { points: s.map(([u, v]) => `${u},${-v}`).join(" "), fill: "#fff" });
    const seat = q.part === "base" && ["Seat","Foot rail","End wall","Sole","Outer skin"].includes(q.name);
    for (const [u, v, r] of q.holes) add("circle", { cx: u, cy: -v, r, fill: seat ? "#f2b955" : "#fff" });
    if (design.nut_relief && q.name === "Nut plate") {
      const x = u0 < 0 ? -322 : 296;
      add("rect", {x, y:-438, width:26, height:38, fill:"#f2b955", "fill-opacity":0.6, stroke:"#a55e00"});
    }
    for (const [v] of q.folds) add("line", { x1: u0, x2: u1, y1: -v, y2: -v, stroke: "#0b63b0", "stroke-dasharray": "6 4" });
    return svg;
  }
  const fileOf = (q) => `${q.id}_${q.t}mm_x${q.n}.dxf`;
  function save(name, data, type) {
    const a = document.createElement("a");
    a.href = URL.createObjectURL(data instanceof Blob ? data : new Blob([data], { type }));
    a.download = name; a.click();
    setTimeout(() => URL.revokeObjectURL(a.href), 5000);
  }
  function choose(i, scroll) {
    chosen = i === chosen && !scroll ? -1 : i;
    document.querySelectorAll("#list tr.on").forEach((r) => r.classList.remove("on"));
    const box = $("piece");
    box.textContent = "";
    if (chosen < 0) {
      if (order[shown]) {
        const list = document.createElement("ol");
        order[shown].forEach((s) => list.append(text("li", s)));
        box.append(text("h2", "Putting it together"), list);
      }
      box.append(text("p", "Click a part here or in the list to see its flat pattern.", "note")); place(); return;
    }
    const q = lines[chosen], row = $("line" + chosen);
    row.classList.add("on");
    if (scroll) row.scrollIntoView({ block: "center" });
    box.append(text("h2", `${q.id}  ${q.name}`), text("p", `${q.n} × ${sizeOf(q)}${material(q) ? ", " + material(q) : ""}${q.kg ? `, ${q.kg} kg each` : ""}`));
    const key = loadGroup(q);
    if ($("flex").value && budget[key]) box.append(text("p", key + " · " + f1(budget[key][axis()]) +
      " µm/kN for the whole group", "note"));
    if (q.flat.length) {
      box.append(pattern(q));
      if (q.kind === "plate") {
        const {stock} = PlateStock.layout(q);
        box.append(text("p", "Minimum stock envelope on a 2 mm grid · " + stock.join(" × ") +
          " mm before allowances. Keep the specified finished thickness and exact DXF.", "note"));
      }
      if (q.part === "base" && ["Seat","Foot rail","End wall","Sole","Outer skin"].includes(q.name))
        box.append(text("p", "Amber circles are machining references. Keep them off the laser cut layer. Drill after welding and facing.", "note"));
      if (q.folds.length) box.append(text("p", "Fold lines from the lower edge: " + q.folds.map(([v, a]) => `${v} mm (${Math.abs(a)}° ${a > 0 ? "up" : "down"})`).join(", "), "note"));
      const b = text("button", "Flat pattern as DXF"); b.type = "button"; b.onclick = () => save(fileOf(q), PlateStock.dxf(q, design), "application/dxf");
      box.append(b);
    }
    if (q.note) box.append(text("p", q.note, "note"));
    if (shown && shown !== q.part && !(shown === "supports" && ["base","feet","guides"].includes(q.part)) && !(driveViews[shown] && drivePart(shown,q.name)) && !(shown === "service" && servicePart(q))) { shown = q.part; $("group").value = shown; fit(); } else place();
  }

  // ----- the tables
  const rowOf = (cells, tag = "td") => { const r = document.createElement("tr"); cells.forEach((c, i) => { const e = text(tag, c[0] === undefined ? "" : String(c[0]), c[1]); if (tag === "th") e.scope = "col"; r.append(e); }); return r; };
  {
    const head = document.createElement("thead"), body = document.createElement("tbody");
    head.append(rowOf([["No."], ["Part"], ["Qty", "n"], ["Size, mm"], ["Material"], ["kg each", "n"]], "th"));
    for (const [part, name] of Object.entries(groups)) {
      const own = lines.map((q, i) => [q, i]).filter(([q]) => q.part === part), kg = own.reduce((s, [q]) => s + (q.kg || 0) * q.n, 0);
      const r = document.createElement("tr"); r.className = "group";
      const c = text("td", name + (kg ? `, ${kg < 10 ? f1(kg) : whole(kg)} kg` : "")); c.colSpan = 6; r.append(c); body.append(r);
      for (const [q, i] of own) {
        const t = rowOf([[""], [q.name], [q.n, "n"], [sizeOf(q)], [material(q)], [q.kg ? q.kg.toFixed(q.kg < 1 ? 2 : 1) : "", "n"]]);
        const b = text("button", q.id); b.type = "button"; b.setAttribute("aria-label", `${q.id}, show ${q.name}`);
        t.firstChild.append(b); t.id = "line" + i; t.className = "line"; t.onclick = () => choose(i);
        body.append(t);
      }
    }
    $("list").append(head, body);
  }
  {
    const by = new Map();
    for (const q of lines) {
      if (!["plate", "sheet", "section"].includes(q.kind)) continue;
      const key = q.kind === "section" ? `Hollow section ${q.stock}` : `${q.kind === "sheet" ? "Sheet" : "Plate"} ${q.t} mm, ${material(q)}`;
      const v = by.get(key) || { n: 0, kg: 0, area: 0, long: 0, t: q.t, kind: q.kind };
      v.n += q.n; v.kg += q.kg * q.n; v.area += q.n * q.size[0] * q.size[1] / 1e6; v.long += q.n * q.size[0] / 1000;
      by.set(key, v);
    }
    const body = document.createElement("tbody"), head = document.createElement("thead");
    head.append(rowOf([["Stock"], ["Pieces", "n"], ["Rectangles", "n"], ["Weight", "n"]], "th"));
    const rank = { plate: 0, sheet: 1, section: 2 };
    let kg = 0;
    for (const [k, v] of [...by].sort((a, b) => rank[a[1].kind] - rank[b[1].kind] || a[1].t - b[1].t)) {
      kg += v.kg;
      body.append(rowOf([[k], [v.n, "n"], [v.kind === "section" ? `${f1(v.long)} m` : `${v.area.toFixed(2)} m²`, "n"], [`${v.kg < 10 ? f1(v.kg) : whole(v.kg)} kg`, "n"]]));
    }
    body.append(rowOf([["Together"], ["", "n"], ["", "n"], [`${whole(kg)} kg`, "n"]]));
    if (Parts.fill) body.append(rowOf([["Mineral casting · upper walls and lower boxes"], ["", "n"], [`${whole(Parts.fill)} litres`, "n"], [`${whole(Parts.fill * 2.35)} kg`, "n"]]));
    $("steel").append(head, body);
  }
  {
    const body = document.createElement("tbody"), s = result.stiffness || {}, y = result.dynamic || {}, fact = (a, b) => { const r = rowOf([[a], [b]]); body.append(r); };
    const xyz = (o, g) => ["x", "y", "z"].map((k) => `${k.toUpperCase()} ${g(o[k])}`).join(", ");
    if (design.ram_ports) {
      fact("Ram plates", "Front "+design.ram_front+" · sides "+design.ram+" · back "+design.back+" · head "+design.ram_head+" mm");
      fact("Bridge rib holes", "Ø"+(2*design.web_radius)+" mm");
    }
    if (design.clear5) {
      fact("Z guides", design.stiff ? "4 × THK SPS20LR · 2 × 820 mm rails · 128 mm across · 288 mm between blocks" :
        "4 × THK SPS20LR · 2 × 760 mm rails · 128 mm across · 228 mm between blocks");
      if (design.box_saddle) fact("Z saddle", "One 30 mm plate · two ground 34 mm backers · 370 mm travel · 5.75 mm remaining per end");
      if (design.twin_index) fact("A axis", "Two dry clamps · two axial locks · four integral cradle haunches");
      fact("Bridge attachment", "Four M10 screws per relieved housing · two SPS25LR blocks per Y rail");
      fact("Spindle joint", "30 mm end plate · twelve M8 · trial 380 N/µm normal and 145 N/µm shear per pad");
    }
    if (result.clamped && result.released) {
      const k = result.psc40;
      for (const height of [0,70,120]) {
        for (const state of ["released","clamped"]) {
          const values = result[state][height];
          const combined = values.map((a,i) => (1 / (1/a + 1/(i === 2 ? k.along : k.side))).toFixed(2));
          fact("PSC 40 · " + height + " mm · " + state, "X " + combined[0] + " · Y " + combined[1] + " · Z " + combined[2] + " N/µm");
        }
      }
      fact("Frame alone at 120 mm · released / clamped", ["X","Y","Z"].map((a,i) =>
        a + " " + result.released[120][i].toFixed(2) + " / " + result.clamped[120][i].toFixed(2)).join(" · ") + " N/µm");
    }
    if (s.x) {
      const chain = (v, k) => 1 / (1 / v + 1 / k);
      fact("Frame between spindle and table", `${xyz(s, f1)} N/µm`);
      if (result.psc40) {
        const k = result.psc40;
        fact("With PSC 40 at rest, 120 mm above the table", `X ${chain(s.x, k.side).toFixed(2)}, Y ${chain(s.y, k.side).toFixed(2)}, Z ${chain(s.z, k.along).toFixed(2)} N/µm`);
      }
    }
    if (result.modes) {
      fact("First natural frequencies", result.modes.slice(0, 4).map((m) => Math.round(m[0])).join(", ") + " Hz");
      fact("Minimum dynamic frame stiffness, 0.5 Hz steps", `${xyz(y, (v) => v[0].toFixed(2))} N/µm`);
      fact("Highest stress in the steel", `${f1(result.stress_weight[1])} MPa from its weight, ${f1(result.stress_cut[1])} MPa from 1,000 N at the tool`);
      fact("A axis with the table on its side", `${Math.round(result.hold)} Nm to hold`);
    }
    const pack = Parts.pack;
    fact("Saddle restraint", "106 mm cheeks · solid Z backers with Ø24 access ports");
    fact("X guides", "Four SPS25LR · 236 mm centres · 6.95 mm end margin at ±165 mm");
    fact("Cradle", "60 mm arms · 24 mm cheeks · 4.5 mm nominal weld clearance");
    fact("Ram and shaft", "164 × 216 mm box · 26 mm sides · Ø52 neck · 0.30 mm nominal radial seal gap");
    fact("Spindle mounting", "12 × M8 · 19 mm engagement · 1.34 mm minimum driver clearance");
    fact("C4 gauge face", `${f1(pack.side)} N/µm sideways, ${f1(pack.along)} N/µm axial`);
    fact("Front · 71912 ACE/HCP4A", "Four 25° rows, medium preload, 0 / 0 / 6 mm gaps");
    fact("Rear · 71908 CE/HCP4A", "Floating 15° pair, medium preload");
    fact("Stationary shaft bending mode", `${whole(pack.modeHz)} Hz with the study tool`);
    fact("Spindle motor", `Siemens 1FE1042-6WN · ${whole(spindle.motor)} Nm continuous, ${f1(spindle.power)} kW`);
    fact("Estimated oil-air speed limit", `${whole(pack.oilAir)} rpm before thermal validation`);
    fact("Envelope study", "C4 gripper and face lock still need detailing. The C3 cutaway is historical.");
    $("facts").append(body);
  }

  // ----- controls
  $("group").append(new Option("the whole machine", ""), new Option("Y nut housings", "service"), ...Object.entries(driveViews).map(([key,[name]])=>new Option(name,key)), new Option("Lower bed supports", "supports"), ...Object.entries(groups).map(([k, n]) => new Option(n, k)));
  $("group").onchange = () => { stopScreen(); shown = $("group").value; choose(-1); fit(); };
  $("flex").onchange = () => { showBudget(); choose(-1); fit(); };
  $("force").oninput = showBudget;
  $("apart").oninput = () => { stopScreen(); place(); }; $("apart").onchange = fit;
  $("fit").onclick = fit;
  $("cut").onchange = () => {
    renderer.localClippingEnabled = $("cut").checked;
    for (const m of [...Object.values(mats), ...heat, frontInsert, rearInsert, track, picked, edgeMat]) m.clippingPlanes = $("cut").checked ? [plane] : null;
    dirty = true;
  };
  $("csv").onclick = () => {
    const cell = (v) => `"${String(v === null || v === undefined ? "" : v).replace(/"/g, '""')}"`;
    save("miniOS_mill_parts.csv", "\ufeff" + [["No.", "Assembly", "Part", "Quantity", "Size, mm", "Material", "kg each", "Note"],
      ...lines.map((q) => [q.id, groups[q.part], q.name, q.n, sizeOf(q), material(q), q.kg, q.note])].map((r) => r.map(cell).join(",")).join("\r\n") + "\r\n", "text/csv");
  };
  $("stock2").onclick = () => save("mill_stock_2mm.csv", PlateStock.csv(lines), "text/csv");
  $("dxf").onclick = async () => {
    const zip = new JSZip();
    for (const q of lines) if (q.flat.length) zip.file(fileOf(q), PlateStock.dxf(q, design));
    save("miniOS_mill_dxf.zip", await zip.generateAsync({ type: "blob" }));
  };
  // A press that does not turn the view chooses a part.
  let down = null;
  canvas.addEventListener("pointerdown", (e) => { down = [e.clientX, e.clientY]; });
  canvas.addEventListener("pointerup", (e) => {
    if (!down || Math.hypot(e.clientX - down[0], e.clientY - down[1]) > 4) return;
    const r = canvas.getBoundingClientRect(), ray = new THREE.Raycaster();
    ray.setFromCamera(new THREE.Vector2((e.clientX - r.left) / r.width * 2 - 1, 1 - (e.clientY - r.top) / r.height * 2), camera);
    const hit = ray.intersectObjects(pieces.filter((p) => p.mesh.visible).map((p) => p.mesh), false)
      .find((h) => !$("cut").checked || h.point.y >= 0);
    if (hit) choose(pieces.find((p) => p.mesh === hit.object).i, true);
  });
  const want = new URLSearchParams(location.search);
  if (groups[want.get("show")] || ["service", "supports", ...Object.keys(driveViews)].includes(want.get("show"))) { shown = want.get("show"); $("group").value = shown; }
  if (want.has("apart")) $("apart").value = want.get("apart");
  if (["X","Y"].includes(want.get("flex"))) $("flex").value = want.get("flex");
  showBudget();
  draw(); choose(-1); fit();
  if (shown === "xdrive" || location.hash === "#xStudy") {
    const study=$("xStudy");
    for(let el=study.parentElement;el;el=el.parentElement)
      if(el.tagName==="DETAILS") el.open=true;
    study.scrollIntoView({block:"start"});
  } else if (location.hash === "#rail-study") {
    $("rail-study").open = true;
    $("rail-study").scrollIntoView({block:"start"});
  }
})();
