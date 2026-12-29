// SPDX-License-Identifier: MIT OR Apache-2.0
// The PSC 40 (Capto C4, CAMFIX C4, TungCap C4: all ISO 26623-1) tools of the browser
// machine: a library of what the makers sell, and which of them wait in the 28
// pockets of its chain. The page draws them from here, and scripts/wasm_tools.js
// writes miniOS's files from the same list.
//
// Where the numbers come from, mm:
//   shank, flange and gripper groove: ISO 26623-1:2020, size 40
//   ER chucks, insert mills, arbor, bar and PSC40-... heads: catalogue of Syic
//   C4-... heads: Sandvik Coromant's catalogue; those of Walter from dealers' lists;
//     C4 without a dash: Tungaloy's TungCap catalogue
//   extensions C4-391.01-40 of 40, 60 and 80 mm: Sandvik Coromant
//   shank of the probe, M-4071-0141, 40 mm: Renishaw
//   inserts: the inscribed circles and angles of ISO 1832
// `est` marks what no source gave. Never published, so chosen here: how far a cutter
// stands out of its chuck, the lengths of the nuts, and the shape
// of a turning head between the flange and the insert.
"use strict";

const SimTools = (() => {
  // The outline has its size `dm` on the gauge line, 2.5 mm behind the face, and tapers 1:20 of
  // its diameter (ISO 26623-1:2020, size 40, as are the sizes of the shank and its inside). `receiver`: the spindle's end of it (ISO 26623-2): mouth, where the polygon
  // begins and ends, and the pin, from the axis and from the face; not checked against
  // that part of the standard, so an estimate. `bore`: the shaft behind it. `hook`: the groove inside, from the face: where its curve of radius
  // `r` begins (the side that takes the pull) and its other edge, and how far the lip goes on.
  const PSC = { flange: 40, width: 20, groove: 8, grooveBottom: 34.9, balls: 46, ball: 5, shank: 24, dm: 28, e: 0.9, bore: 18, gauge: 2.5,
    hook: { d: 20, from: 19.5, to: 16.1, r: 1, lip: 1.4, lead: 3.5 }, hollow: 9, bolt: 14.3, edge: 0.3,
    receiver: { mouth: 31.6, lead: 1, land: 23.4, bore: [15, 16], pin: [11.4, 21.4] } };
  /** `n` points of the polygon `z` mm above the face, larger by `more`: always as wide as its
   *  diameter, its lobes `e` further out than half of that and the flats as much closer. A
   *  flat faces +Y: the edge of a turning tool, at +X, is 90 degrees from it. */
  PSC.lobes = (z, n, more = 0) => Array.from({ length: n }, (_, i) => {
    const a = i / n * 2 * Math.PI, b = 3 * (a - Math.PI / 2), r = (PSC.dm - (z - PSC.gauge) / 20) / 2 + more - PSC.e * Math.cos(b), k = 3 * PSC.e * Math.sin(b);
    return [r * Math.cos(a) - k * Math.sin(a), r * Math.sin(a) + k * Math.cos(a)];
  });
  const ZERO_LENGTH = 120;                       // machine zero is the tip of a tool as long as this
  const EXTENSIONS = [0, 40, 60, 80];

  const library = [];
  const item = (maker, code, name, kind, ext, stack, more) => library.push({ maker, code, name, kind, ext, stack, ...more });
  const cut = (shape, d, out) => ({ part: "cutter", shape, d, l: out });
  // The chuck for ER16 is long and slim as it is; the others stand on an extension, or the
  // head would come too near to the tilted table.
  const er16 = { part: "er", l: 70, nut: 28, nutL: 17 }, er20 = { part: "er", l: 52, nut: 34, nutL: 19 };
  const chucks = { "ER16A-70": er16, "ER20A-52": er20, "PTER16-50": { part: "er", l: 50, nut: 22, nutL: 18 },
                   "PTER20-50": { part: "er", l: 50, nut: 28, nutL: 19 } };
  for (const [chuck, name, kind, shape, d, out, ext] of [
    ["ER16A-70", "END MILL 10", "mill", "mill", 10, 40, 0], ["ER16A-70", "SLOT MILL 4", "mill", "mill", 4, 25, 0],
    ["ER16A-70", "END MILL 6", "mill", "mill", 6, 30, 0], ["ER16A-70", "END MILL 8", "mill", "mill", 8, 35, 0],
    ["ER20A-52", "END MILL 12", "mill", "mill", 12, 40, 40], ["ER16A-70", "BALL MILL 6", "mill", "ball", 6, 30, 40],
    ["ER20A-52", "BALL MILL 10", "mill", "ball", 10, 40, 60], ["ER16A-70", "DRILL 3.3", "drill", "drill", 3.3, 35, 0],
    ["ER16A-70", "DRILL 5", "drill", "drill", 5, 40, 0], ["ER16A-70", "DRILL 6.8", "drill", "drill", 6.8, 45, 0],
    ["ER16A-70", "DRILL 8.5", "drill", "drill", 8.5, 50, 0], ["ER20A-52", "DRILL 10.2", "drill", "drill", 10.2, 55, 40],
    ["ER20A-52", "DRILL 12", "drill", "drill", 12, 60, 40], ["ER20A-52", "SPOT DRILL 10", "drill", "drill", 10, 25, 40],
    ["PTER16-50", "END MILL 6 SLIM", "mill", "mill", 6, 30, 40], ["PTER16-50", "DRILL 5 SLIM", "drill", "drill", 5, 40, 40],
    ["PTER20-50", "END MILL 10 SLIM", "mill", "mill", 10, 40, 40],
  ]) item("SYIC", `PSC40-${chuck}`, name, kind, ext, [chucks[chuck], cut(shape, d, out)]);
  for (const [d, d1, l] of [[6, 25, 50], [8, 28, 50], [10, 35, 50], [12, 42, 55]])
    item("TUNGALOY", `C4EM${String(d).padStart(2, "0")}X${l}`, `WELDON MILL ${d}`, "mill", 40, [{ part: "weldon", l, d: d1 }, cut("mill", d, 4 * d)]);
  for (const [d, l, z] of [[16, 50, 2], [20, 50, 2], [25, 55, 2], [25, 55, 3], [32, 65, 2]])
    item("SYIC", `PSC40-MAP${d}-${l}-${z}T`, `INSERT MILL ${d}`, "mill", 60, [{ part: "map", d, l, z }], { corner: 0.8 });
  item("SYIC", "PSC40-FMB16-32", "SHELL MILL 40", "mill", 60, [{ part: "arbor", l: 32, d: 34 }, cut("shell", 40, 20)], { est: 1, corner: 0.8 });
  // A face mill as wide as the magazine and its arm can take. No product: an arbor for a bore of
  // 27 mm and a body with seven inserts, as makers build them for 80 mm.
  item("-", "C4-FACE-80-Z7", "FACE MILL 80", "mill", 0, [{ part: "arbor", l: 35, d: 48 }, { part: "arbor", l: 38, d: 76 }, cut("shell", 80, 12)], { est: 1, corner: 0.8 });
  item("SYIC", "PSC40-40-120", "TEST BAR 40", "probe", 0, [{ part: "arbor", l: 120, d: 40 }]);
  // Renishaw RMP400 (radio, 40 x 50 mm) on their own C4 shank, 40 long: the flange and a 20 mm
  // collar round the spigot of the probe. With a 50 mm stylus and a 6 mm ruby ball.
  item("RENISHAW", "RMP400+M-4071-0141", "RMP400 PROBE", "probe", 0, [{ part: "probe", d: 40, l: 90 }, cut("probe", 6, 50)]);

  // Power skiving cutters. The makers build them to order for a gear, so these are no
  // products: the sizes follow from teeth, normal module and helix (right-handed is
  // positive), with tips 1.25 modules above the pitch circle.
  for (const [m, z, b] of [[1, 17, 20], [1, 23, 20], [1, 23, 0], [1.5, 19, 20], [1.5, 19, 0], [2, 17, 20], [2, 17, 0], [3, 13, 20]]) {
    const d = Math.round((m * z / Math.cos(b * Math.PI / 180) + 2.5 * m) * 1e4) / 1e4;
    item("-", `SKIVE-M${m}-Z${z}-${b ? b + "R" : 0}`, `SKIVE M${m} Z${z}${b ? ` ${b}R` : ""}`, "skive", 60,
      [{ part: "arbor", l: 50, d: Math.min(28, Math.round(d * 0.6)) }, { ...cut("skive", d, 20), teeth: z, module: m, helix: b }], { est: 1, teeth: z, module: m, helix: b });
  }

  // Turning heads. ISO 1832: letter -> included angle; the number after it gives the
  // inscribed circle. `kr` is the angle of the leading edge, `f` the reach.
  const EPS = { C: 80, D: 55, V: 35, T: 60, W: 80, S: 90, R: 0, E: 60 };
  const IC = { C09: 9.525, C12: 12.7, D07: 6.35, D11: 9.525, D15: 12.7, V11: 6.35, V16: 9.525, T16: 9.525, W06: 9.525, W08: 12.7, S12: 12.7, R06: 6, R10: 10, E16: 9.525 };
  const turn = (maker, code, insert, kr, f, l, r, more = {}) => {
    const both = code.includes("R/L");
    for (const hand of both ? [1, -1] : [more.hand || 1]) {
      item(maker, code.replace("R/L", hand > 0 ? "R" : "L"), more.name || `${more.bar ? "BORING" : insert[0] === "E" ? "THREAD" : "TURN"} ${insert[0]}${insert[0] === "R" ? "" : EPS[insert[0]]}`, "turn",
        more.bar ? 0 : 60, [{ part: "head", l, f, r, kr, insert: insert[0], ic: IC[insert], hand, bar: more.bar || 0, up: more.up || 0, width: more.width || 0 }], more.est ? { est: 1 } : {});
    }
  };
  turn("SANDVIK", "C4-PCLNR/L-27050-12", "C12", 95, 27, 50, 0.8);
  turn("SANDVIK", "C4-MWLNR/L-27050-06", "W06", 95, 27, 50, 0.8);
  turn("SANDVIK", "C4-MWLNR/L-27050-08", "W08", 95, 27, 50, 0.8);
  turn("SANDVIK", "C4-MTJNR/L-27050-16", "T16", 93, 27, 50, 0.8);
  // Two corners: one 42 long at 27, one 50.3 long at 18.7.
  turn("SANDVIK", "C4-PSSNR/L-27042-12", "S12", 45, 27, 50.3, 0.8, { up: 8.3 });
  turn("TUNGALOY", "C4ACLNR/L27050-0904N", "C09", 95, 27, 50, 0.8);
  turn("TUNGALOY", "C4ACLNR/L27050-12N", "C12", 95, 27, 50, 0.8);
  turn("TUNGALOY", "C4PCLNR/L27050-12-CHP", "C12", 95, 27, 50, 0.8);
  turn("TUNGALOY", "C4ADJNR/L27050-1104N", "D11", 93, 27, 50, 0.8);
  turn("TUNGALOY", "C4ADJNR/L27050-15N", "D15", 93, 27, 50, 0.8);
  turn("TUNGALOY", "C4PDJNR/L27055-15-CHP", "D15", 93, 27, 55, 0.8);
  turn("TUNGALOY", "C4ATJNR/L27050-16N", "T16", 93, 27, 50, 0.8);
  turn("TUNGALOY", "C4AVJNR/L27060-16N", "V16", 93, 27, 60, 0.8);
  turn("TUNGALOY", "C4SVJCR/L27050-16N", "V16", 93, 27, 50, 0.8);
  turn("TUNGALOY", "C4AWLNR/L27050-0604N", "W06", 95, 27, 50, 0.8);
  turn("TUNGALOY", "C4AWLNR/L27050-08N", "W08", 95, 27, 50, 0.8);
  turn("TUNGALOY", "C4CER/L27050-16ERN", "E16", 90, 27, 50, 0.2, { est: 1 });
  turn("TUNGALOY", "C4PCLNR17090-0904", "C09", 95, 17, 90, 0.8, { bar: 25 });
  turn("TUNGALOY", "C4PCLNR/L17080-12", "C12", 95, 17, 80, 0.8, { bar: 25 });
  turn("TUNGALOY", "C4PCLNR22110-0904", "C09", 95, 22, 110, 0.8, { bar: 32 });
  turn("TUNGALOY", "C4PDUNR/L17080-11", "D11", 93, 17, 80, 0.4, { bar: 25 });
  turn("TUNGALOY", "C4SCLCR11070-09", "C09", 95, 11, 70, 0.8, { bar: 19.8 });
  turn("TUNGALOY", "C4SDXXR11070-07", "D07", 93, 10.6, 70, 0.4, { bar: 16, est: 1 });
  turn("TUNGALOY", "C4SDXXR13080-07", "D07", 93, 12.6, 80, 0.4, { bar: 20, est: 1 });
  turn("TUNGALOY", "C4SVQBR13070-11", "V11", 107.5, 13, 70, 0.4, { bar: 16 });
  turn("TUNGALOY", "C4SVQBR15080-11", "V11", 107.5, 15, 80, 0.4, { bar: 20 });
  turn("TUNGALOY", "C4SVQBR18095-16", "V16", 107.5, 17.5, 95, 0.8, { bar: 25 });
  turn("WALTER", "C4-SRSCR-27050-10", "R10", 90, 27, 50, 5);
  turn("WALTER", "C4-SCLCR-27050-12", "C12", 95, 27, 50, 0.8);
  turn("SYIC", "PSC40-MCLNR/L-27050-12", "C12", 95, 27, 50, 0.8);
  turn("SYIC", "PSC40-MWLNR/L-27050-08", "W08", 95, 27, 50, 0.8);
  turn("SYIC", "PSC40-MDJNR/L-27050-15", "D15", 93, 27, 50, 0.8);
  turn("SYIC", "PSC40-MTJNR/L-27050-16", "T16", 93, 27, 50, 0.8);
  turn("SYIC", "PSC40-MVLNR/L-27055-16", "V16", 95, 27, 55, 0.8);
  turn("SYIC", "PSC40-DCLNR/L-27050-12", "C12", 95, 27, 50, 0.8);
  turn("SYIC", "PSC40-DDJNR/L-27055-15", "D15", 93, 27, 55, 0.8);
  turn("SYIC", "PSC40-DTJNR/L-27050-16", "T16", 93, 27, 50, 0.8);
  turn("SYIC", "PSC40-DWLNR/L-27050-08", "W08", 95, 27, 50, 0.8);
  turn("SYIC", "PSC40-SDJCR/L-27050-11", "D11", 93, 27, 50, 0.8);
  turn("SYIC", "PSC40-SVJBR/L-27050-16", "V16", 93, 27, 50, 0.8);
  turn("SYIC", "PSC40-MCMNN-00060-12", "C12", 50, 0, 60, 0.8, { name: "COPY C80" });
  turn("SYIC", "PSC40-MDNNN-00060-15", "D15", 62.5, 0, 60, 0.8, { name: "COPY D55" });
  turn("SYIC", "PSC40-MVVNN-00060-16", "V16", 72.5, 0, 60, 0.8, { name: "COPY V35" });

  // No maker's data for these: a blade standing 12 mm out of a plain head.
  for (const w of [2, 3, 4]) turn("-", `C4-GROOVE-${w}-27050`, "G", 90, 27, 50, 0.2, { name: `GROOVE ${w}`, est: 1, width: w });

  // The master for the laser: a dead pin of 6.0000 mm in one piece with its shank, the end round, as
  // Renishaw advises for the NC4. Its length and diameter are those on its certificate. No maker's
  // data: the sizes are ours.
  item("-", "C4-CAL-PIN-6", "CAL PIN 6", "master", 0, [{ part: "arbor", l: 50, d: 24 }, cut("pin", 6, 30)], { est: 1, corner: 3 });

  // Simulated T18. The mid-plane is 100 mm from gauge. The envelope is
  // common to the interchangeable module/start variants selected on M81.
  item("-", "RH-HOB-50-22", "HOB 50 B22 RH", "hob", 40,
    [{ part: "arbor", d: 36, l: 40 }, { ...cut("hob", 50, 40), bore: 22, gashes: 14 }], { est: 1 });

  library.forEach((t, i) => {
    const last = t.stack[t.stack.length - 1];
    t.id = i;
    t.length = Math.round(t.stack.reduce((n, p) => n + p.l, 0) * 1000) / 1000;
    t.radius = t.kind === "turn" ? last.r : last.d / 2;
    t.reach = last.f || 0;
    if (last.shape === "ball") t.corner = t.radius;
    t.width = last.insert === "E" ? 1.2 : last.width || 0;
    t.head = last.part === "head" ? last : null;
  });

  // The pockets as delivered: [code, name if the chuck has several, extension].
  const chuck = (n) => library.findIndex((t) => t.name === n);
  const code = (c) => library.findIndex((t) => t.code === c);
  // One as wide as the face mill needs the pockets on both sides of its own: null, they stay empty.
  const pockets = [
    ...["END MILL 10", "END MILL 6", "END MILL 8", "END MILL 12", "INSERT MILL 16", "SKIVE M2 Z17", "SKIVE M1 Z17 20R",
      "SKIVE M2 Z17 20R", "SHELL MILL 40", "BALL MILL 6", "BALL MILL 10", "DRILL 3.3", "DRILL 5"].map(chuck),
    ...["C4PCLNR17090-0904", "C4-CAL-PIN-6"].map(code), ...["DRILL 10.2", "DRILL 12", "HOB 50 B22 RH", "SLOT MILL 4", "RMP400 PROBE"].map(chuck),
    ...["C4-PCLNR-27050-12", "C4-PCLNL-27050-12", "PSC40-MWLNR-27050-08", "C4ADJNR27050-15N"].map(code),
    null, chuck("FACE MILL 80"), null, code("C4-SRSCR-27050-10"),
  ].map((id) => id === null ? null : ({ id, ext: library[id].ext, angle: library[id].kind === "turn" ? 180 : 0 }));

  /** The middle of a turning insert, where its screw is, in the plane of outline(). */
  function middle(h) {
    if (h.insert === "R") return [h.f ? h.f - h.ic / 2 : 0, h.ic / 2];
    if (h.insert === "E") return [h.f - 6.2, 8.2];
    const rad = Math.PI / 180, half = EPS[h.insert] / 2 * rad, on = h.kr * rad + half;
    const nose = [!h.f ? 0 : h.up ? h.f - h.up : h.f - h.r, h.r], far = (h.ic / 2 - h.r) / Math.sin(half);
    return [nose[0] + far * Math.cos(on), nose[1] + far * Math.sin(on)];
  }

  /** The outline of a turning insert in the plane of its rake face: [x, z] from
   *  the spindle axis and the lowest point, rounded at the cutting corner. */
  function outline(h) {
    const rad = Math.PI / 180, p = [];
    const at = (x, z) => p.push([x, z]);
    if (h.insert === "R") {
      const cx = h.f ? h.f - h.ic / 2 : 0;
      for (let a = 0; a < 360; a += 5) at(cx + h.ic / 2 * Math.cos(a * rad), h.ic / 2 * (1 + Math.sin(a * rad)));
      return p;
    }
    if (h.insert === "G") {                        // the blade of a grooving insert
      const r = h.r;
      for (let a = 0; a <= 90; a += 15) at(h.f - r + r * Math.sin(a * rad), r - r * Math.cos(a * rad));
      for (let a = 0; a <= 90; a += 15) at(h.f - r + r * Math.cos(a * rad), h.width - r + r * Math.sin(a * rad));
      return [...p, [h.f - 12, h.width], [h.f - 12, 0]];
    }
    // A laid-down 60 degree thread insert, 16 mm: one side of the triangle stands along the
    // work, and the tooth, 1.5 deep, sticks out near its lower end.
    if (h.insert === "E") {
      const z = 1.2, side = 1.5, tan = Math.tan(30 * rad), end = h.f - z / tan;
      return [[h.f, z], [h.f - side, z + side * tan], [h.f - side, 16], [h.f - side - 0.7, 16.4], [h.f - side - 13.5, 8.8], [h.f - side - 13.5, 7.6], [end - 0.6, 0]];
    }
    const eps = EPS[h.insert], edge = h.insert === "W" ? h.ic * 0.684 : h.insert === "T" ? h.ic * Math.sqrt(3) : h.ic / Math.sin(eps * rad);
    const a0 = h.kr * rad, a1 = (h.kr + eps) * rad, r = h.r;
    // The centre of the nose: tangent to the ground, and to the reach unless the
    // tool stands with its corner down.
    const cx = !h.f ? 0 : h.up ? h.f - h.up : h.f - r, cz = r;
    const from = h.kr - 90, to = h.kr + eps - 270;
    const back = r / Math.tan(eps * rad / 2);      // from the sharp corner to the tangent points
    const on = (a) => [cx + r * Math.cos(a * rad), cz + r * Math.sin(a * rad)];
    const t0 = on(from), t1 = on(to);
    const far0 = [t0[0] + (edge - back) * Math.cos(a0), t0[1] + (edge - back) * Math.sin(a0)];
    const far1 = [t1[0] + (edge - back) * Math.cos(a1), t1[1] + (edge - back) * Math.sin(a1)];
    for (let k = 0; k <= 12; ++k) p.push(on(to + (from - to) * k / 12));
    // Standing on one corner, a square ends where the maker says its other one does.
    if (h.up) p.push([h.f, far0[1] - (far0[0] - h.f)], [h.f, far0[1] + (far0[0] - h.f)]); else p.push(far0);
    if (h.insert === "W") {
      // A trigon: corners of 80 and 160 degrees in turn round its middle.
      const [mx, mz] = middle(h);
      for (const [a, R] of [[120, 40], [180, 80], [240, 40]]) {
        const q = (h.kr + eps / 2 + 180 + a) * rad, far = h.ic / 2 / Math.sin(R * rad);
        p.push([mx + far * Math.cos(q), mz + far * Math.sin(q)]);
      }
    } else if (h.insert !== "T") p.push([far0[0] + far1[0] - (t0[0] - back * Math.cos(a0)), far0[1] + far1[1] - (t0[1] - back * Math.sin(a0))]);
    p.push(far1);
    return p;
  }

  // Where the holders wait and how they are changed. Machine positions of the zero
  // tool's tip; scripts/wasm_mill_clearance.js goes through the whole change.
  // A chain with the tools lying backwards runs round a wide, upright rounded rectangle behind
  // the side walls, at `plane` (y): `across` and `up` are its straight stretches in pockets,
  // `row` the height of the top one. The pot in the middle of that swings down through the loop
  // about `hinge` (y, z), and then hangs over the end of the arm; the face of a tool is `pot`
  // from the plane of the chain. The numbers of the chain are also in scripts/mill_plates.py. The arm turns on `pivot`, `reach` to either side, and goes down by
  // `lift`. x, y, z: machine position for the change. longest: tool, from the face of the spindle. One thicker
  // than `wide` needs both pockets beside its own; `widest` still passes the side walls on the arm.
  const CHANGER = { pockets: 28, pitch: 63.5, across: 7, up: 3, row: 492, plane: 755, hinge: [684, 531], pot: 60, x: 0, y: 235, z: 280, safe: 326, longest: 185, wide: 54, widest: 80, pivot: 440, reach: 205, lift: 35, park: 0, grip: 90, swap: 270, gear: 20, turns: 3, angle: 45 };
  // Renishaw NC4 in two units, let into the side walls 500 mm apart: a beam along X behind
  // everything the tilting table reaches, and so low that the head never comes down to it:
  // only a tool can break it, and only behind the work. Housings 30 x 30 after the NC4+
  // Blue sheet; the depth is an estimate.
  const SETTER = { x: 0, y: 208, z: 94, unit: 30, proud: 8 };

  /** What can run into the work, as cylinders along the axis from the tip: r, from,
   *  to. The one with `cuts` is the cutter; a turning head has none. */
  // T18 visual envelope shared by the chain, spindle and gear simulator.
  function hobTeeth(THREE, module=2, starts=1, gashes=14) {
    const tau=2*Math.PI, pitch=25-1.25*module, root=25-2.25*module;
    const leadAngle=Math.asin(module*starts/(2*pitch)), rows=Math.ceil(16/(Math.PI*module))+2;
    // Each relieved trapezoidal edge follows the same right-hand thread.
    // Build a single indexed mesh for all rows to keep the preview light.
    const verts=[],ids=[],lead=tau*module/2/Math.cos(leadAngle);
    for(let g=0;g<gashes;g++){
      const a=tau*g/gashes;
      for(let n=-rows;n<=rows;n++){
        const z=lead*(n+starts*(g/gashes-.5));
        if(Math.abs(z)+1.25*module>16)continue;
        const start=verts.length/3;
        for(const face of [0,1]){
          const theta=a-face*.26;
          for(const [r,sign] of [[root,-1],[25,-1],[25,1],[root,1]]){
            const d=(module*Math.PI/4-(r-pitch)*Math.tan(Math.PI/9))/Math.cos(leadAngle);
            verts.push((r-face*.2*module)*Math.cos(theta),(r-face*.2*module)*Math.sin(theta),z+sign*d-face*.26*starts*lead/tau);
          }
        }
        for(const [a,b,c,d] of [[0,1,2,3],[4,5,6,7],[0,1,5,4],[1,2,6,5],[2,3,7,6],[3,0,4,7]])
          ids.push(start+a,start+b,start+c,start+a,start+c,start+d);
      }
    }
    const teeth=new THREE.BufferGeometry();
    teeth.setAttribute("position",new THREE.Float32BufferAttribute(verts,3));teeth.setIndex(ids);
    return teeth;
  }

  function solids(t, ext) {
    const out = [], stack = ext ? [{ part: "ext", l: ext, d: PSC.flange }, ...t.stack] : t.stack;
    let z = t.length + ext;                        // from the tip up to this part's top
    for (const p of stack) {
      const from = z - p.l;
      if (p.part === "cutter") {
        const long = Math.min(p.l, Math.max(8, p.shape === "drill" ? p.l : p.d * 3.8));
        out.push({ r: p.d / 2, from, to: from + long, shape: p.shape, cuts: p.shape !== "probe" && p.shape !== "pin" });
        if (long < p.l) out.push({ r: p.d / 2, from: from + long, to: z });
      } else if (p.part === "map") {
        out.push({ r: p.d / 2, from, to: from + 10, shape: "mill", cuts: true }, { r: p.d / 2 - 0.6, from: from + 10, to: from + 28 }, { r: PSC.flange / 2, from: from + 28, to: z });
      } else if (p.part === "er") {
        out.push({ r: p.nut / 2, from, to: from + p.nutL }, { r: PSC.flange / 2, from: from + p.nutL, to: z });
      } else if (p.part === "head") {
        const top = Math.max(...outline(p).map((q) => q[1]));
        if (p.bar) out.push({ r: p.bar / 2, from: from + top + 1, to: z }); else out.push({ r: PSC.flange / 2, from: from + top + 12, to: z });
      } else out.push({ r: (p.d || PSC.flange) / 2, from, to: z });
      z = from;
    }
    out.push({ r: 40, from: t.length + ext + 30, to: t.length + ext + 46 }, { r: 23, from: t.length + ext, to: t.length + ext + 30 });
    return out.sort((a, b) => !!b.cuts - !!a.cuts);
  }
  /** Points of the cutting edge, close enough for the rings of the work. */
  function edge(h) {
    const p = outline(h), out = [];
    p.forEach((a, i) => {
      const b = p[(i + 1) % p.length], n = Math.max(1, Math.ceil(Math.hypot(b[0] - a[0], b[1] - a[1]) / 0.2));
      for (let k = 0; k < n; ++k) out.push([a[0] + (b[0] - a[0]) * k / n, a[1] + (b[1] - a[1]) * k / n]);
    });
    return out;
  }

  /** The body of a skiving cutter, front face at z = 0: straight teeth seen from the
   *  front, twisted by its helix, backed off towards the shank. */
  function skivingCutter(THREE, p, height) {
    const z = p.teeth, m = p.module, b = p.helix * Math.PI / 180, r = p.d / 2, pitch = 2 * Math.PI / z, pos = [], idx = [], L = 6, ring = [];
    for (let k = 0; k < z; ++k) for (const [R, a] of [[r - 2.25 * m, -0.5], [r - 2.25 * m, -0.36], [r - 1.25 * m, -0.25], [r - 0.2 * m, -0.13], [r, -0.1], [r, 0.1], [r - 0.2 * m, 0.13], [r - 1.25 * m, 0.25], [r - 2.25 * m, 0.36]]) ring.push([R, (k + a) * pitch]);
    const n = ring.length;
    for (let l = 0; l <= L; ++l) for (const [R, a] of ring) {
      const h = height * l / L, q = R - h * 0.07, t = a + h * Math.tan(b) / r;
      pos.push(q * Math.cos(t), q * Math.sin(t), h);
    }
    for (let l = 0; l < L; ++l) for (let i = 0; i < n; ++i) { const j = (i + 1) % n, u = l * n; idx.push(u + i, u + j, u + n + i, u + j, u + n + j, u + n + i); }
    for (const [l, up] of [[0, false], [L, true]]) {
      const c = pos.length / 3; pos.push(0, 0, height * l / L);
      for (let i = 0; i < n; ++i) { const j = (i + 1) % n; idx.push(c, ...(up ? [l * n + i, l * n + j] : [l * n + j, l * n + i])); }
    }
    const g = new THREE.BufferGeometry();
    g.setAttribute("position", new THREE.Float32BufferAttribute(pos, 3)); g.setIndex(idx);
    const flat = g.toNonIndexed(); flat.computeVertexNormals();
    return flat;
  }

  function meshes(M) {                             // needs THREE; M = materials
    const TAU = Math.PI * 2;
    // Every corner of the outline twice, so that it stays an edge.
    const lathe = (points, n = 40) => new THREE.LatheGeometry(points.flatMap(([r, z], i) => Array.from({ length: i > 0 && i < points.length - 1 ? 2 : 1 }, () => new THREE.Vector2(r, z))), n).rotateX(Math.PI / 2);
    const add = (g, geo, m, z = 0) => { const o = new THREE.Mesh(geo, m); o.position.z = z; o.castShadow = o.receiveShadow = true; g.add(o); return o; };
    const rod = (g, m, r0, r1, z0, z1, n = 32) => add(g, lathe([[0, z0], [r0, z0], [r1, z1], [0, z1]], n), m);
    const { lobes } = PSC;
    /** Rings of points, each a list of [x, y, z], joined to a skin; `flip` turns it inside out. */
    const skin = (rings, flip = false) => {
      const N = rings[0].length, pos = [], idx = [];
      // Every ring twice, so that the edges between two faces stay edges.
      for (let k = 0; k + 1 < rings.length; ++k) for (let i = 0; i < N; ++i) {
        const a = 2 * k * N + i, b = 2 * k * N + (i + 1) % N;
        idx.push(...(flip ? [a, a + N, b, b, a + N, b + N] : [a, b, a + N, b, b + N, a + N]));
      }
      for (let k = 0; k + 1 < rings.length; ++k) for (const r of [rings[k], rings[k + 1]]) for (const p of r) pos.push(...p);
      const g = new THREE.BufferGeometry();
      g.setAttribute("position", new THREE.Float32BufferAttribute(pos, 3)); g.setIndex(idx); g.computeVertexNormals();
      return g;
    };
    const N = 96, round = (r, z) => Array.from({ length: N }, (_, i) => [r * Math.cos(i / N * TAU), r * Math.sin(i / N * TAU), z]);
    /** The polygon at `z` above the face, larger by `more`. */
    const three = (z, more = 0) => lobes(z, N, more).map(([x, y]) => [x, y, z]);
    // The shank: polygon outside, then its bore with the groove that the segments pull at.
    // Its mouth opens with 15 and then 30 degrees; the lip has 30, the far side of the groove 45.
    const H = PSC.hook, B = PSC.bore / 2, out = B + (H.lead - H.lip) * Math.tan(TAU / 24);
    const curve = [15, 30, 45, 60, 75, 90].map((a) => round(B + H.r * Math.sin(a / 360 * TAU), H.from - H.r + H.r * Math.cos(a / 360 * TAU)));
    const shank = skin([round(PSC.flange / 2 - 1, 0), three(0), three(PSC.shank - 0.5), three(PSC.shank, -0.5), round(out + (PSC.shank - H.from - H.lead) * Math.tan(TAU / 12), PSC.shank), round(out, H.from + H.lead),
      round(B, H.from + H.lip), round(B, H.from + 0.3), ...curve, round(H.d / 2, H.to + H.d / 2 - B), round(B, H.to), round(B, PSC.hollow), round(PSC.bolt / 2, PSC.hollow), round(PSC.bolt / 2, 1), round(0.01, 1)]);
    // The flange with its four gripper grooves: straight cuts, 45 degrees from the flats of
    // the polygon, as deep as published and as wide as makes 5 mm pins stand out to 39 mm.
    const R = PSC.flange / 2, rb = PSC.grooveBottom / 2;
    const apex = (PSC.balls - PSC.ball) / 2 - PSC.ball / 2 / Math.sin(TAU / 12);
    const half = (r) => (r - apex) * Math.tan(TAU / 12);
    const cut = (z) => Math.max(rb, apex + Math.abs(z + PSC.groove) / Math.tan(TAU / 12));                 // from the axis to the groove
    const heights = [-PSC.edge, ...Array.from({ length: 13 }, (_, i) => -PSC.groove + half(R) * (1 - i / 6)), -PSC.groove + half(rb), -PSC.groove - half(rb), -PSC.width].sort((a, b) => b - a);
    const flange = skin([round(0.01, 0), round(R - PSC.edge, 0), ...heights.map((z) => Array.from({ length: N }, (_, i) => {
      const a = i / N * TAU, off = ((a / TAU * 4 + 0.5) % 1 - 0.5) * TAU / 4, r = Math.min(R, cut(z) / Math.cos(Math.abs(off) - TAU / 8));
      return [r * Math.cos(a), r * Math.sin(a), z];
    })), round(0.01, -PSC.width)], true);
    /** The nose of the spindle, `r` round and `long` high, its face at 0: the receiver of ISO
     *  26623-2 with the pin that lets a holder in only one way, and the clamp behind it. */
    function nose(r, long) {
      const g = new THREE.Group(), S = PSC.receiver;
      add(g, skin([round(r, long), round(r, 0.4), round(r - 0.4, 0), round(S.mouth / 2, 0), round(S.mouth / 2, 0.5), three(S.lead), three(S.land), round(S.bore[0], S.land), round(S.bore[0], S.land + 0.8), round(S.bore[1], S.land + 0.8), round(S.bore[1], long)], true), M.steel);
      add(g, skin([round(S.bore[1], long - 1), round(0.01, long - 1)], true), M.black);
      rod(g, M.ground, 5.5, 5.5, 12, long - 1);                                   // the drawbar, and the six segments round it
      for (let i = 0; i < 6; ++i) { const a = (i + 0.5) / 6 * TAU, m = add(g, new THREE.BoxGeometry(2.6, 6, 17), M.ground, 20.5); m.position.x = 7 * Math.cos(a); m.position.y = 7 * Math.sin(a); m.rotation.z = a; }
      const pin = rod(g, M.black, 1, 1, 0, 1.6, 12); pin.position.set(0, S.pin[0], S.pin[1]); pin.rotation.x = -TAU / 4;
      return g;
    }

    const fluted = (d, l, n, lead) => {
      const g = new THREE.CylinderGeometry(d / 2, d / 2, l, 40, Math.max(6, Math.round(l)));
      g.rotateX(Math.PI / 2);
      const p = g.attributes.position;
      for (let i = 0; i < p.count; ++i) {
        const x = p.getX(i), y = p.getY(i), z = p.getZ(i);
        if (Math.hypot(x, y) < 0.1) continue;
        const k = 1 - 0.36 * Math.max(0, Math.cos(n * Math.atan2(y, x) - z * lead * 10 / d)) ** 1.5;
        p.setXY(i, x * k, y * k);
      }
      g.computeVertexNormals();
      return g;
    };
    /** Tool `t` of the library with an extension of `ext` mm. Origin: the face of
     *  the spindle; the tool hangs down from it. */
    function build(t, ext = t.ext) {
      const g = new THREE.Group();
      add(g, shank, M.ground); add(g, flange, M.steel);
      let z = 0;
      for (const p of ext ? [{ part: "ext", l: ext }, ...t.stack] : t.stack) {
        const end = z - p.l, top = z - (z === 0 ? PSC.width : 0);
        if (p.part === "ext") rod(g, M.steel, R, R, end + 0.6, top), rod(g, M.black, R - 0.6, R - 0.6, end, end + 0.6);
        if (p.part === "arbor") rod(g, M.steel, p.d / 2 - 0.5, p.d / 2 - 0.5, end, top);
        if (p.part === "er") {
          rod(g, M.steel, p.nut / 2 - 3, R - 1, end + p.nutL, top);
          rod(g, M.black, p.nut / 2 - 4, p.nut / 2, end, end + 4);
          rod(g, M.black, p.nut / 2, p.nut / 2, end + 4, end + p.nutL, 12);
        }
        if (p.part === "map") {
          rod(g, M.steel, p.d / 2 - 0.6, Math.min(R, p.d / 2) - 0.6, end + 0.8, end + 28);
          rod(g, M.steel, p.d / 2 - 0.6, R - 1, end + 28, top);
          const n = p.z;
          for (let i = 0; i < n; ++i) {
            const m = add(g, new THREE.BoxGeometry(5, 2.4, 10), M.brass, end + 5), a = i / n * TAU;
            m.position.x = (p.d / 2 - 2.5) * Math.cos(a); m.position.y = (p.d / 2 - 2.5) * Math.sin(a); m.rotation.z = a;
          }
        }
        if (p.part === "probe") {
          rod(g, M.steel, 9, 15, end, end + 3); rod(g, M.steel, p.d / 2 - 2, p.d / 2, end + 3, end + 6);
          rod(g, M.black, p.d / 2, p.d / 2, end + 6, end + 26);                // the window of the radio, lamps behind it
          rod(g, M.steel, p.d / 2, p.d / 2, end + 26, end + 48); rod(g, M.steel, p.d / 2, p.d / 2 - 2, end + 48, end + 50);
          rod(g, M.steel, 15, 15, end + 50, top);                               // the collar, four screws hold the spigot
          for (let i = 0; i < 4; ++i) { const a = i / 4 * TAU, m = rod(g, M.black, 2.5, 2.5, -0.4, 0.4, 6), d = new THREE.Vector3(Math.cos(a), Math.sin(a), 0); m.position.set(15 * d.x, 15 * d.y, end + 60); m.quaternion.setFromUnitVectors(new THREE.Vector3(0, 0, 1), d); }
          for (let i = 0; i < 6; ++i) {
            const m = add(g, new THREE.BoxGeometry(1.2, 5, 3), M.lamp || (M.lamp = new THREE.MeshStandardMaterial({ color: new THREE.Color(0x20302a).convertSRGBToLinear(), emissive: 0x000000, roughness: 0.3 })), end + 16), a = i / 6 * TAU;
            m.position.x = (p.d / 2) * Math.cos(a); m.position.y = (p.d / 2) * Math.sin(a); m.rotation.z = a; m.name = "lamp";
          }
        }
        if (p.part === "weldon") {
          rod(g, M.steel, p.d / 2 - 1, p.d / 2 - 1, end, Math.min(end + p.l - 17, top));
          if (z !== 0 || p.l > PSC.width + 2) rod(g, M.steel, p.d / 2 - 1, R - 1, end + p.l - 17, top);
          const m = rod(g, M.black, 4, 4, -0.6, 0.6, 12); m.rotation.y = TAU / 4; m.position.set(p.d / 2 - 1, 0, end + 16);
        }
        if (p.part === "head") {
          // The face of the insert is in the plane of the spindle axis.
          const flat = (points, thick, y0, m) => {
            const s = new THREE.Shape();
            points.forEach(([a, b], i) => (i ? s.lineTo(a, b) : s.moveTo(a, b)));
            const e = new THREE.ExtrudeGeometry(s, { depth: thick, bevelEnabled: false });
            e.applyMatrix4(new THREE.Matrix4().set(1, 0, 0, 0, 0, 0, -1, p.hand > 0 ? y0 + thick : -y0, 0, 1, 0, end, 0, 0, 0, 1));
            return add(g, e, m);
          };
          const shape = outline(p), top0 = Math.max(...shape.map((q) => q[1])), xs = shape.map((q) => q[0]);
          const in0 = Math.min(...xs), out0 = Math.max(...xs);
          if (p.bar) {
            rod(g, M.steel, p.bar / 2, p.bar / 2, end + 3, top);
            if (top - end > 40) rod(g, M.steel, p.bar / 2, R - 1, top - 10, top);
          } else rod(g, M.steel, R * 0.75, R, end + top0 + 4, top);
          if (p.insert === "G") flat([[-12, 0.5], [out0 - 11, 0.5], [out0 - 11, top0 + 12], [-12, top0 + 12]], 13, 3.2, M.castingDark);
          else if (!p.bar) flat([[Math.max(in0, -12), top0 * 0.35], [out0 - 2, top0 * 0.3 + 1], [out0 - 2.5, top0 + 2], [10, top0 + 12], [-12, top0 + 12]], 13, 3.2, M.castingDark);
          else flat([[-p.bar / 3, 3], [out0 - 2, 3], [out0 - 2.2, top0 + 1], [p.bar / 3, top0 + 8], [-p.bar / 3, top0 + 8]], 6, 3.2, M.castingDark);
          flat(shape, 3.2, 0, M.brass);
          if (p.insert !== "G") {
            const [mx, mz] = middle(p), r = p.ic * 0.2, screw = add(g, new THREE.CylinderGeometry(r, r, 3.6, 20), M.black, end + mz);
            screw.position.x = mx; screw.position.y = p.hand > 0 ? 1.6 : -1.6;
          }
        }
        if (p.part === "cutter") {
          const r = p.d / 2, f = Math.min(p.l - 4, Math.max(8, p.d * 3.2));
          if (p.shape === "button") {
            rod(g, M.brass, r, 1, end, end + .25);
            rod(g, M.ground, 1, 1, end + .25, end + 8);
            rod(g, M.steel, r, r, end + 8, z + 6);
          }
          if (p.shape === "mill") rod(g, M.steel, r, r, end + f, z + 6), add(g, fluted(p.d, f, 4, 0.42), M.ground, end + f / 2);
          if (p.shape === "ball") {
            rod(g, M.steel, r, r, end + f, z + 6); add(g, fluted(p.d, f - r, 2, 0.42), M.ground, end + r + (f - r) / 2);
            add(g, new THREE.SphereGeometry(r, 20, 10), M.ground, end + r);
          }
          if (p.shape === "pin") rod(g, M.ground, r, r, end + r, z, 48), add(g, new THREE.SphereGeometry(r, 32, 16), M.ground, end + r);
          if (p.shape === "drill") {
            const tip = r * 0.6;                    // 118 degrees
            add(g, fluted(p.d, p.l - tip, 2, 0.3), M.ground, end + tip + (p.l - tip) / 2);
            rod(g, M.ground, 0.2, r, end, end + tip);
          }
          if (p.shape === "shell") {
            rod(g, M.castingDark, r - 0.8, r - 3, end + 0.8, z);
            const n = p.d > 60 ? 7 : 6;
            for (let i = 0; i < n; ++i) {
              const a = i / n * TAU, m = add(g, new THREE.BoxGeometry(6, 3, 9), M.brass, end + 4.5);
              m.position.x = (r - 3) * Math.cos(a); m.position.y = (r - 3) * Math.sin(a); m.rotation.z = a;
            }
          }
          if (p.shape === "hob") {
            rod(g, M.steel, 16, 16, end, z);
            rod(g, M.black, p.bore/2, p.bore/2, end-.1, end+.1);
            rod(g, M.castingDark, r-4.5, r-4.5, end+4, z-4);
            add(g, hobTeeth(THREE, 2, 1, p.gashes), M.ground, end+p.l/2);
          }
          if (p.shape === "skive") {
            rod(g, M.steel, r * 0.6, r * 0.75, end + 12, z);
            add(g, skivingCutter(THREE, p, 12), M.ground, end);
          }
          if (p.shape === "probe") rod(g, M.steel, 1.4, 2, end + 3, z), add(g, new THREE.SphereGeometry(r, 24, 16), M.mark, end + r);
        }
        z = end;
      }
      return g;
    }
    return { build, shank, flange, nose };
  }
  return { library, pockets, EXTENSIONS, PSC, ZERO_LENGTH, CHANGER, SETTER, outline, solids, edge, meshes, hobTeeth };
})();
if (typeof module !== "undefined") module.exports = SimTools;
