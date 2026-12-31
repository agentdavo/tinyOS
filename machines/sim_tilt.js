// SPDX-License-Identifier: MIT OR Apache-2.0
// Quasistatic sizing at the output of two open belts. SI except rpm, N, mm and bar.
// No machine commands or brake feedback. See TRUNNION.md for the assumptions.
const TiltStudy = (() => {
  const ratio = 6, eta = 0.94, pitchRadius = 108 * 8 / (2000 * Math.PI);
  // QTR-A-160-34Z. Study stays below 600 motor rpm on the 325 V bus.
  const share = .55, drag = 3.6, inertia = 1.55 + .345 + .34144;
  const output = torque => torque * ratio * eta / share;
  function continuous(rpm, retention = .80) {
    if (!(Math.abs(rpm) <= 100 && retention > 0 && retention <= 1))
      throw new RangeError("Study covers ±100 rpm and up to rated torque");
    return output(15.3 * retention);
  }
  const force = Math.PI * (78**2 - 64**2) * 3.5 * 0.9;
  function screen(rpm, load, mu, arm = 95, retention = .80, flow = 2) {
    if (![load,arm,flow].every(Number.isFinite) || load < 0 || arm < 0 || flow < 0)
      throw new RangeError("Invalid A load, lever or coolant flow");
    const steady = continuous(rpm, retention);
    const cut = load * arm / 1000;
    const hold = 4 * mu * force * 0.074; // two friction faces on each of two ends
    // Worst gravity from assumed 20 kg load plus nominal cradle, adverse sign.
    const demand = 71 + 20 * 9.81 * 0.1 + cut;
    // Incremental A-only error. Ignore ideal position recovery and all other springs.
    const error = k => 1000 * arm * cut / k;
    const moving = demand + drag;
    const motor = moving * share / (ratio * eta);
    const transient = moving + inertia * 1500 * Math.PI / 180;
    const peak = output(.9 * 21.4);
    // Copper-loss screen only inside continuous range. Mount is measured separately.
    const loss = motor <= 15.3 ? 441 * (motor / 15.3)**2 : null;
    const rise = flow && loss !== null ? 60 * loss / (4180 * flow) : null;
    const coil = loss === null || !flow ? null : 40 + .17 * loss;
    const cooled = flow >= 2 && coil !== null && coil <= 100;
    return {steady, hold, demand, moving, motor, transient, peak, loss, rise, coil, cooled, rpm: rpm * ratio,
      loose: cooled && moving <= steady ? error(240000) : null,
      locked: demand <= hold ? error(10000000) : null,
      tension: moving * share / pitchRadius};
  }
  function panel(doc) {
    const get = id => doc.getElementById(id);
    const rates = JSON.parse(get("aRates").textContent);
    const xy = a => "X " + a[0].toFixed(2) + " · Y " + a[1].toFixed(2);
    get("aStiffness").textContent = "Released " + xy(rates.released) + " N/µm. Indexed " +
      xy(rates.clamped) + " N/µm. Target 20 N/µm on both axes.";
    function update() {
      const n = +get("aSpeed").value, f = +get("aLoad").value;
      const result = screen(n, f, +get("aMu").value, 95, +get("aRating").value / 100, +get("aFlow").value);
      const fmt = v => v === null ? "over capacity" : v.toFixed(1) + " µm";
      get("aMotion").textContent = result.locked === null ? "Indexed grip exceeded." :
        "Indexed deflection at " + f + " N, one direction at a time · " + xy(rates.clamped.map(k => f/k)) +
        " µm. Target ≤ " + (f/20).toFixed(2) + " µm.";
      get("aValues").textContent = n + " rpm at A  ·  " + result.rpm + " motor rpm  ·  " + f + " N cut";
      get("aFree").textContent = "Moving · " + result.moving.toFixed(1) + " N·m needed / " +
        result.steady.toFixed(1) + " available at 55/45 sharing. " +
        (result.cooled ? (result.steady-result.moving).toFixed(1) + " N·m margin. " : "") +
        (result.cooled ? "A deflection " + fmt(result.loose) : "Outside cooling screen") + ".";
      get("aPeak").textContent = "At 1,500°/s² · " + result.transient.toFixed(1) + " / " +
        result.peak.toFixed(1) + " N·m at 90% peak" + (result.transient > result.peak ? " · overload" : "") +
        ". Belt tension difference at steady load " + Math.round(result.tension) + " N.";
      get("aHeat").textContent = "Heavier side · " + result.motor.toFixed(2) + " N·m. " +
        (result.rise === null ? "No flow or beyond motor rating." : Math.round(result.loss) +
          " W winding loss · water +" + result.rise.toFixed(1) + " °C · estimated winding " +
          result.coil.toFixed(1) + " °C at 40 °C mount.") + (result.cooled ? "" : " Cooling limit.");
      get("aLock").textContent = "Indexed at rest · " + result.demand.toFixed(1) + " N·m needed / " +
        result.hold.toFixed(1) + " grip. A deflection " + fmt(result.locked) + ".";
    }
    for (const id of ["aSpeed","aLoad","aMu","aRating","aFlow"]) get(id).addEventListener("input",update);
    update();
  }
  return {panel, screen, continuous};
})();
if (typeof module !== "undefined") module.exports = TiltStudy;
