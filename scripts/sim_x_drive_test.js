// SPDX-License-Identifier: MIT OR Apache-2.0
const assert=require("node:assert/strict");
const data=require("../machines/x_drive_data.js");
const budget=require("../machines/sim_x_drive.js");
const fs=require("node:fs");
for (const key of ["current","previous"]) {
  for (const [index,x] of data.stroke.entries())
    assert.ok(Math.abs(budget(data,x,key).at(-1)-data.totals[key][index])<1e-9);
}
for(let x=-165;x<=165;x++){
  const row=budget(data,x,"current");
  assert.ok(row.every(v=>v>0) && row.at(-1)<budget(data,x,"previous").at(-1));
  assert.ok(Math.abs(row[0]-4000*(244.5-x)/(210*Math.PI*29.2**2))<1e-9);
  assert.ok(data.face+x-61-data.thread[0]>=8 && 97-(data.face+x+12)>=14);
}
for(const name of ["sim","frame"]){
  const page=fs.readFileSync("machines/"+name+".html","utf8");
  for(const id of ["xPosition","xStation","xBudget","xNutGroup","xDN","xSpan"])
    assert.equal(page.split('id="'+id+'"').length,2);
  assert.ok(page.includes('src="x_drive_data.js"') && page.includes('src="sim_x_drive.js"'));
}
assert.equal(Math.floor(data.rpmDN),2137);
assert.equal(data.screenSpan,521);
assert.ok(data.rpmWhirl>data.rpmDN);
console.log("X drive comparison agrees over 331 saddle positions.");
