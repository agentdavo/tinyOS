const assert = require("node:assert/strict");
const fs = require("node:fs");
const vm = require("node:vm");
const bearing = require("../machines/bearing_study.json");
for (const name of ["frame", "sim"]) {
  const page = fs.readFileSync("machines/" + name + ".html", "utf8");
  assert.ok(page.includes('<script src="sim_overhang.js"></script>'));
  let redraw;
  const input = {value: 60, addEventListener(type, cb) { assert.equal(type, "input"); redraw = cb; }};
  const output = {};
  const study = {
    dataset: {rates: page.match(/id="projectionStudy" data-rates='([^']+)'/)[1]},
    querySelector: tag => tag === "input" ? input : output
  };
  vm.runInNewContext(fs.readFileSync("machines/sim_overhang.js", "utf8"), {
    document: {getElementById: id => id === "projectionStudy" && study}
  });
  assert.ok(output.textContent.startsWith("60 mm"));
  for (const [i, key] of ["side", "rigid30", "rigid60", "rigid90"].entries()) {
    input.value = 30 * i;
    redraw();
    for (const pack of ["toward_face", "spread"])
      assert.ok(output.textContent.includes(bearing[pack][key].toFixed(2) + " N/µm"));
  }
}
console.log("Both projection controls match the independent 90 mm shaft solution.");
