// SPDX-License-Identifier: MIT OR Apache-2.0
// The accuracy of the browser machine as a picture: the space that the ball of the
// calibration went through, drawn as a lattice where the tool tip should be (grey) and,
// much enlarged, where it is without a correction (orange) or with the one in use (blue).
// The numbers are miniOS's own, from MiniOS.accuracy(): X, Y and Z alone, no rotary axis.
"use strict";

const SimMap = (() => {
  const N = 5, STEPS = [1, N, N * N];
  const SEGMENTS = [];                                         // [from, to, both on the outside]
  for (let n = 0; n < N ** 3; ++n) {
    const at = [n % N, Math.floor(n / N) % N, Math.floor(n / (N * N))];
    for (let i = 0; i < 3; ++i) if (at[i] < N - 1 && at[(i + 1) % 3] % 2 === 0 && at[(i + 2) % 3] % 2 === 0) SEGMENTS.push([n, n + STEPS[i]]);
  }
  const nice = (v) => { const p = 10 ** Math.floor(Math.log10(v)), m = v / p; return p * (m < 2 ? 1 : m < 5 ? 2 : 5); };

  class Map3 {
    constructor(scene) {
      const rod = new THREE.CylinderGeometry(1, 1, 1, 8, 1, true); rod.translate(0, 0.5, 0);
      const make = (color, opacity, order) => {
        // On top of the machine: the space is inside it.
        const m = new THREE.InstancedMesh(rod, new THREE.MeshBasicMaterial({ color: new THREE.Color(color).convertSRGBToLinear(), opacity, transparent: true, depthTest: false, toneMapped: false }), SEGMENTS.length);
        m.frustumCulled = false; m.renderOrder = order; m.visible = false;
        scene.add(m);
        return m;
      };
      this.ideal = make(0x46545a, 0.45, 20);
      this.real = make(0xd97706, 0.95, 21);
      this.drawn = "";
    }
    /** `which`: "", "before" or "after". `map` as MiniOS.accuracy() gives it. Returns what
     *  there is to say about it. */
    show(which, map) {
      const there = !!which && !!map && (which === "before" || map.with);
      this.ideal.visible = this.real.visible = there;
      if (!which) return "";
      if (!map) return "Nothing measured yet: run the demo with the ball.";
      if (!there) return "Hold USE THE RESULT on miniOS's page 5-AXIS (SERVICE, COMP), then run the ball again: only then is it known.";
      const size = map[which].map((e) => Math.hypot(...e)), worst = Math.max(...size), mean = size.reduce((a, b) => a + b, 0) / size.length;
      const long = Math.max(...map.to.map((v, i) => v - map.from[i])), most = Math.max(...map.before.map((e) => Math.hypot(...e)));
      const times = nice(long * 0.3 / Math.max(1e-6, most / 1000));      // the same for both
      const key = which + worst + mean + map.from;
      if (key !== this.drawn) {
        this.drawn = key;
        this.real.material.color.set(which === "before" ? 0xd97706 : 0x0ea5e9).convertSRGBToLinear();
        const spot = (n, by) => new THREE.Vector3(...[n % N, Math.floor(n / N) % N, Math.floor(n / (N * N))].map((at, i) => map.from[i] + (map.to[i] - map.from[i]) * at / (N - 1) + by * map[which][n][i] / 1000));
        const up = new THREE.Vector3(0, 1, 0), m = new THREE.Matrix4(), q = new THREE.Quaternion(), d = new THREE.Vector3();
        for (const [mesh, by, r] of [[this.ideal, 0, 0.4], [this.real, times, 0.9]]) {
          SEGMENTS.forEach(([a, b], k) => {
            const p = spot(a, by); d.copy(spot(b, by)).sub(p);
            const l = d.length();
            q.setFromUnitVectors(up, d.divideScalar(l));
            mesh.setMatrixAt(k, m.compose(p, q, new THREE.Vector3(r, l, r)));
          });
          mesh.instanceMatrix.needsUpdate = true;
        }
      }
      return `The tip is off by ${worst.toFixed(1)} µm at most and ${mean.toFixed(1)} µm on average in this space of ${map.to.map((v, i) => Math.round(v - map.from[i])).join(" × ")} mm, by X, Y and Z alone. Drawn ${times.toLocaleString("en")} times larger; grey is where it should be.`;
    }
  }
  return { Map3 };
})();
if (typeof module !== "undefined") module.exports = SimMap;
