// SPDX-License-Identifier: MIT OR Apache-2.0
// Series compliance from the motor mount through the nut boss.
function driveBudget(data, x, key) {
  const parts = data[key];
  const centre = data.totals[key][1];
  const core = parts.core + (data.totals[key][2] - centre) * x / data.stroke[2];
  return [core, parts.journal, parts.bearing, parts.nut, parts.mount, parts.boss,
    core + parts.journal + parts.bearing + parts.nut + parts.mount + parts.boss];
}
if (typeof module !== "undefined") module.exports = driveBudget;
if (typeof document !== "undefined") {
  const el = id => document.getElementById(id);
  const labels = ["Screw core", "Extra journal", "Fixed bearing", "Nut", "Motor mount", "Nut housing", "Total"];
  const rows = labels.map(label => {
    const row = el("xBudget").insertRow();
    const cell = row.insertCell();
    cell.style.textAlign = "left";
    cell.textContent = label;
    if (label === "Total") row.style.fontWeight = "bold";
    return [row.insertCell(), row.insertCell()];
  });
  const d = XDriveData;
  const slider = el("xStation");
  function showDrive() {
    const x = Number(slider.value);
    el("xPosition").textContent = x + " mm";
    el("xNutGroup").setAttribute("transform", "translate(" + (x + d.face) + " 0)");
    el("xSpan").textContent = "Loaded screw length  " + (d.thread[1] + 4 - d.face + 30.5 - x).toFixed(1) + " mm";
    for (const [i, key] of ["previous","current"].entries())
      driveBudget(d, x, key).forEach((value, r) => { rows[r][i].textContent = value.toFixed(3); });
  }
  slider.addEventListener("input", showDrive);
  el("xDN").textContent = Math.floor(d.rpmDN) + " rpm (" + (d.rpmDN*d.lead/1000).toFixed(2) + " m/min)";
  showDrive();
}
