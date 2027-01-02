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
  const cells = Array.from({length:8},()=>({}));
  let compare;
  const select = {selectedIndex:0, addEventListener(type, cb) {assert.equal(type,"change"); compare=cb;}};
  const result = {};
  const trial = {
    dataset:{study:page.match(/id="bearingTrial" data-study='([^']+)'/)[1]},
    querySelectorAll:()=>cells,
    querySelector:tag=>tag==="select" ? select : result
  };
  const study = {
    dataset: {rates: page.match(/id="projectionStudy" data-rates='([^']+)'/)[1]},
    querySelector: tag => tag === "input" ? input : output
  };
  vm.runInNewContext(fs.readFileSync("machines/sim_overhang.js", "utf8"), {
    document: {getElementById: id => id === "projectionStudy" ? study : trial}
  });
  const span = require("../machines/coupled_data").rows.span2;
  ["neck","neck_radial","neck_rear_c"].forEach((tag,index)=>{
    select.selectedIndex=index;
    compare();
    const pack = bearing[tag];
    for (const [row, frame] of [span.frame,span.quadratic].entries()) {
      for (const [i,k] of frame.entries()) {
        const expected = 1/(1/k+1/(i===2 ? pack.along : pack.side));
        assert.equal(cells[4*row+i+1].textContent,expected.toFixed(2));
      }
    }
    assert.ok(result.textContent.includes(Math.round(pack.modeHz)+" Hz"));
  });
  assert.ok(output.textContent.startsWith("60 mm"));
  for (const [i, key] of ["side", "rigid30", "rigid60", "rigid90"].entries()) {
    input.value = 30 * i;
    redraw();
    for (const pack of ["neck", "toward_face"])
      assert.ok(output.textContent.includes(bearing[pack][key].toFixed(2) + " N/µm"));
  }
}
console.log("Both projection controls match the independent 90 mm shaft solution.");
