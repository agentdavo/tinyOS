// SPDX-License-Identifier: MIT OR Apache-2.0
// The address of sim.html says what it shows, so a link opens the same thing:
//   #demo=tools&view=pot                    a demo, and one of the buttons above the picture
//   #demo=5axis&view=work&eye=230,-420,330&at=0,0,20     the camera moved by hand, mm in the machine's frame
//   &run=1 starts the program   &speed=4   &enclosure=1   &castings=clear
// It is the part behind the #, which stays in the browser: nothing is sent, and nothing is loaded
// but the page's own demos.
"use strict";

(function (root) {
  const SPEEDS = ["1", "4", "10"], FAR = 20000;
  const point = (text) => {
    const p = (text || "").split(",").map((v) => (v.trim() === "" ? NaN : Number(v)));
    return p.length === 3 && p.every((v) => Number.isFinite(v) && Math.abs(v) <= FAR) ? p : null;
  };
  /** What a link asks for. Whatever it does not say, or says wrongly, is missing. */
  function read(hash, demos, views) {
    const q = new URLSearchParams(String(hash || "").replace(/^#/, "")), out = {};
    const demo = demos.find((d) => d === `demo_${q.get("demo")}.ngc`), eye = point(q.get("eye")), at = point(q.get("at"));
    if (["0","1"].includes(q.get("split"))) out.split = q.get("split") === "1";
    if (demo) out.demo = demo;
    if (views.includes(q.get("view"))) out.view = q.get("view");
    if (eye && at && Math.hypot(eye[0] - at[0], eye[1] - at[1], eye[2] - at[2]) >= 1) { out.eye = eye; out.at = at; }
    if (q.get("run") === "1") out.run = true;
    if (SPEEDS.includes(q.get("speed"))) out.speed = q.get("speed");
    if (q.get("enclosure") === "1") out.enclosure = true;
    if (q.get("castings") === "clear") out.clear = true;
    return out;
  }
  /** The other way round. */
  function write(s) {
    const parts = [], mm = (p) => p.map((v) => Math.round(v) || 0).join(",");
    if (s.demo) parts.push("demo=" + s.demo.replace(/^demo_|\.ngc$/g, ""));
    if (s.view) parts.push("view=" + s.view);
    if (s.eye && s.at) parts.push("eye=" + mm(s.eye), "at=" + mm(s.at));
    if (s.run) parts.push("run=1");
    if (s.speed && s.speed !== "1") parts.push("speed=" + s.speed);
    if (s.enclosure) parts.push("enclosure=1");
    if (s.clear) parts.push("castings=clear");
    if (typeof s.split === "boolean") parts.push("split=" + Number(s.split));
    return "#" + parts.join("&");
  }
  root.SimLink = { read, write };
  if (typeof module !== "undefined") module.exports = root.SimLink;
})(typeof window !== "undefined" ? window : globalThis);
