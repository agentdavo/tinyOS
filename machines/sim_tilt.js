// SPDX-License-Identifier: MIT OR Apache-2.0
// Quasistatic sizing at the output of two open belts. SI except rpm, N, mm and bar.
// No machine commands or brake feedback. See TRUNNION.md for the assumptions.
const TiltStudy = (() => {
  const ratio = 6, eta = 0.94, pitchRadius = 108 * 8 / (2000 * Math.PI);
  // Teknic IPHP-D1003A with fan, 230 V single phase, continuous oz-in.
  const points = [[0,1890.81],[364.6,1879.51],[416.6,1866],[468.7,1820.62],
    [520.8,1776.46],[572.9,1733.52],[625,1691.81]];
  function continuous(rpm) {
    const n = Math.abs(rpm) * ratio;
    if (!(n <= 600)) throw new RangeError("Table study covers 0–100 rpm");
    const i = Math.max(1, points.findIndex(p => p[0] >= n));
    const [x,y] = points[i-1], [x1,y1] = points[i];
    return (y + (n-x)*(y1-y)/(x1-x)) * 0.00706155183333 * ratio * eta * 2;
  }
  const force = Math.PI * (78**2 - 64**2) * 3.5 * 0.9;
  function screen(rpm, load, mu, arm = 95) {
    const steady = continuous(rpm);
    const cut = load * arm / 1000;
    const hold = 4 * mu * force * 0.074; // two friction faces on each of two ends
    // Worst gravity from assumed 20 kg load plus nominal cradle, adverse sign.
    const demand = 65.5 + 20 * 9.81 * 0.1 + cut;
    // Incremental A-only error. Ignore ideal position recovery and all other springs.
    const error = k => 1000 * arm * cut / k;
    return {steady, hold, demand, rpm: rpm * ratio,
      loose: demand + 3 <= steady / 1.1 ? error(240000) : null,
      locked: demand <= hold ? error(10000000) : null,
      tension: (demand + 3) * 0.55 / pitchRadius};
  }
  function panel(doc) {
    const get = id => doc.getElementById(id);
    const rates = JSON.parse(get("aRates").textContent);
    const xy = a => "X " + a[0].toFixed(2) + " · Y " + a[1].toFixed(2);
    get("aStiffness").textContent = "Released " + xy(rates.released) + " N/µm. Indexed " +
      xy(rates.clamped) + " N/µm. Target 20 N/µm on both axes.";
    function update() {
      const n = +get("aSpeed").value, f = +get("aLoad").value;
      const result = screen(n, f, +get("aMu").value);
      const fmt = v => v === null ? "over capacity" : v.toFixed(1) + " µm";
      get("aMotion").textContent = result.locked === null ? "Indexed grip exceeded." :
        "Indexed deflection at " + f + " N, one direction at a time · " + xy(rates.clamped.map(k => f/k)) +
        " µm. Target ≤ " + (f/20).toFixed(2) + " µm.";
      get("aValues").textContent = n + " rpm at A  ·  " + result.rpm + " motor rpm  ·  " + f + " N cut";
      get("aFree").textContent = "Moving · " + (result.demand+3).toFixed(1) + " N·m needed / " +
        (result.steady/1.1).toFixed(1) + " available at 55/45 sharing. A deflection " + fmt(result.loose) + ".";
      get("aLock").textContent = "Indexed at rest · " + result.demand.toFixed(1) + " N·m needed / " +
        result.hold.toFixed(1) + " grip. A deflection " + fmt(result.locked) + ".";
    }
    for (const id of ["aSpeed","aLoad","aMu"]) get(id).addEventListener("input",update);
    update();
  }
  return {panel, screen, continuous};
})();
if (typeof module !== "undefined") module.exports = TiltStudy;
