// SPDX-License-Identifier: MIT OR Apache-2.0
// Dynamic flexibility, microns per kN. Preserve the exact static limit.
function coupledFlex(row,i,f){
  let re=row.compliance[i][i],im=0;
  for(let j=0;j<row.hz.length;j++){
    const w=row.hz[j],q=f/w,a=1-q*q,b=2*row.damping[j]*q,d=a*a+b*b;
    const c=(row.participation[j][i]/(2*Math.PI*w))**2;
    re+=c*(a/d-1);
    im-=c*b/d;
  }
  return 1e6*Math.hypot(re,im);
}

if(typeof module!=="undefined")module.exports=coupledFlex;
else (()=>{
  const $=id=>document.getElementById("coupled"+id);
  const {rows,shaft}=CoupledStudy;
  const labels={
    span2:["236 mm X block spacing · 2 mm","60 mm cradle arms and a 400 mm saddle. Same guide rates, spindle and C bearing as the previous Ø52 design."],
    spanXL2:["236 mm spacing · 900 rpm trial","Only the equivalent C bearing layer changes to the YRTC120-XL rates. This option excludes 3,000 rpm turning. The mass model is unchanged."],
    neck2:["Ø52 spindle and deeper ram · 2 mm","The 216 mm deep ram has 26 mm sides. The C4 interface, guides, flange, X drive and bearing rows stay in place. Compare with the Ø46 shaft and 192 mm ram below."],
    pair2:["Matched X pair and 46 mm boss · 2 mm","The 192 mm ram, C4 spindle and C seat stay the same. The longer screw journal is included. Holding this mesh fixed, the drive change alone saves "+rows.pair2.xComparison.savedUm[0].toFixed(3)+" µm per kN in X. The projected change in Y is less than 0.001 µm per kN."],
    deep2:["Previous deep ram and revised saddle · 2 mm","192 mm ram depth, 106 mm side returns and solid Z backers with tie access ports. The X drive includes the calculated compliance of its 24 mm nut boss. The first three front rows touch, with a 6 mm gap before the fourth."],
    precision2:["Previous saddle and DIK drive · 2 mm","Medium preload on the four 25° front rows and the floating pair of 15° rear bearings. Direct X drive with DIK3205-8. The outer C seat bars are 26 mm wide. The ZKLDF120 rates are unchanged."],
    slow2:["Previous YRTC120-XL · 900 rpm trial","Low-speed alternative with the revised shaft and direct X drive. Only the C bearing layer rates change. Excludes the 3,000 rpm turning programme."],
    lateral2:["Previous shaft and X nut · 2 mm","24 mm ram walls, 16 mm spindle flange, 54 mm cradle arms and 24 mm cheeks. Five local inserts resolve the steel at 2 mm. Joint rates and shaft flexibility are held constant."],
    feed2:["Previous ram and cradle · 2 mm","The direct X mount has full-length ribs and a braced 28 mm nut boss. Both Y screws have ribbed fixed mounts and relieved 36 mm carriers. Carrier compliance is represented by springs. The modal mesh omits removable Y carriers and the X motor bracket."],
    current2:["Previous indexed · 2 mm","Previous baseline with the 500 mm fork bed and both trunnion locks engaged."],
    current4:["Previous indexed · 4 mm","Same outer mesh and interfaces, with twice the voxel pitch."],
    released:["Previous released · 2 mm","Both trunnion locks released at A = 0°. The cutting point is unchanged."],
    local2:["2× local modulus","Static check on the five steel regions only."],
    carrier2:["Wider Y carrier bolt pattern","Four M10 screws per side. Move one lower screw 60 mm forward and increase the flange to 36 mm. Matched voxel comparisons scale only the housing term in the Y drive. Modes hold mass fixed and omit the extra 1.06 kg."],
    bearing2:["4× C support","Four times the axial and radial layer stiffness at the C bearing. Other rates are unchanged."],
    drives2:["C support + feed drives","4× C support, equivalent 40 mm X and Y screws and half the Y housing compliance. Guide stiffness and drive masses are unchanged."],
    supports2:["2× four supports","Double X and Y drive stiffness, Z guide stiffness and the C support. The Z screw is unchanged."]
  };
  const pair=(v,d=2)=>v.slice(0,2).map(x=>x.toFixed(d)).join(" / ");
  const anchored=r=>r.quadratic?.map((k,i)=>1/(1/k+1/(i===2?r.shaft.along:r.shaft.side)));
  for(const [key,[title]] of Object.entries(labels)){
    const row=rows[key],ref=anchored(row);
    const tr=$("Rows").insertRow();
    tr.dataset.key=key;
    const name=tr.insertCell();
    if(row.hz){
      $("Case").add(new Option(title,key));
      const button=document.createElement("button");
      button.textContent=title;
      button.onclick=()=>{$("Case").value=key;update();};
      name.append(button);
    }else name.textContent=title;
    for(const v of [pair(row.frame),pair(row.withShaft),ref?pair(ref):"—",row.hz?.[0].toFixed(2)??"—",
      row.peak?pair(row.peak,1):"—"])tr.insertCell().textContent=v;
  }
  const previous=anchored(rows.pair2);
  for(const [depth,frame] of [[192,rows.pair2],[216,rows.neck2]]){
    for(const [diameter,pack] of [[46,rows.pair2],[52,rows.neck2]]){
      const k=anchored({...frame,shaft:pack.shaft});
      const coupled=frame.frame.slice(0,2).map(v=>1/(1/v+1/pack.shaft.side));
      const saved=previous.slice(0,2).map((v,i)=>1000/v-1000/k[i]);
      const tr=$("Cross").insertRow();
      for(const value of [depth+" mm","Ø"+diameter,pair(coupled),pair(k),pair(saved)])
        tr.insertCell().textContent=value;
    }
  }
  const {sensitivity,regions}=rows.span2;
  const local=(lo,hi)=>[0,1].map(i=>regions.slice(lo,hi).reduce((s,r)=>s+r[i],0));
  for(const [name,values] of [
    ["X drive",sensitivity.x],["Y drives",sensitivity.y],["C layer",sensitivity.c],["Z guides",sensitivity.z],
    ["Ram inserts",local(0,2)],["Cradle inserts",local(2,4)],["Carriage insert",local(4,5)]
  ]){
    const row=$("Parts").insertRow();
    row.insertCell().textContent=name;
    for(const x of values.slice(0,2))row.insertCell().textContent=x.toFixed(3);
  }
  const svg=$("Graph");
  $("Case").value="span2";
  function update(){
    const key=$("Case").value,r=rows[key],base=rows.neck2,axis=$("Axis").selectedIndex;
    const max=Math.min(base.limit,r.limit);
    $("Hz").max=max;
    const hz=Math.min(max,Math.max(0,+$("Hz").value));
    $("Hz").value=hz;
    for(const tr of $("Rows").rows)tr.classList.toggle("active",tr.dataset.key===key);
    const X=f=>54+670*f/max,Y=y=>213-39.2*(1+Math.log10(Math.max(.1,y)));
    let lines="";
    for(let j=-1;j<5;j++){
      const y=Y(10**j);
      lines+='<path d="M54 '+y+'h670" stroke="#d5dfe1"/><text x="48" y="'+(y+4)+'" text-anchor="end">'+10**j+'</text>';
    }
    for(let f=0;f<=max;f+=100)lines+='<text x="'+X(f)+'" y="234" text-anchor="middle">'+f+'</text>';
    lines+='<text x="717" y="234">Hz</text><text x="54" y="12">µm/kN</text>';
    for(const row of [base,r]){
      const samples=Array.from({length:2801},(_,j)=>j*max/2800);
      for(const f of row.hz)if(f<=max)samples.push(f);
      const pts=samples.sort((a,b)=>a-b).map(f=>X(f).toFixed(2)+","+Y(coupledFlex(row,axis,f)).toFixed(2));
      lines+='<polyline fill="none" stroke="'+(row===base&&key!=="neck2"?"#91a0ad":"#007773")+'" stroke-width="1.9" points="'+pts.join(" ")+'"/>';
    }
    svg.innerHTML='<g fill="#435967" font-size="12">'+lines+'<path stroke="#bf5515" stroke-width="1.4" d="M'+X(hz)+' 15V215"/></g>';
    $("Readout").textContent=hz.toFixed(1)+" Hz · previous indexed "+coupledFlex(base,axis,hz).toFixed(2)+" µm · selected "+
      coupledFlex(r,axis,hz).toFixed(2)+" µm · selected peak at "+r.peak[axis].toFixed(1)+" Hz across its full band.";
    $("Title").textContent=labels[key][0];
    $("Summary").textContent=labels[key][1]+" First three modes at "+r.hz.slice(0,3).map(x=>x.toFixed(2)).join(", ")+" Hz.";
    const k=anchored(r);
    $("Gap").textContent=k?"Quadratic check with shaft · reduce X / Y motion by "+pair(k.map(x=>Math.max(0,1000/x-50)))+
      " µm per kN to reach 20 N/µm.":"No independent quadratic check for this case.";
    $("Audit").textContent=r.cells.toLocaleString()+" H8 cells · "+r.dofs.toLocaleString()+" active DOFs · static residual "+
      r.residual.toExponential(1)+" · worst modal residual "+r.modalResidual.toExponential(1)+".";
  }
  svg.onclick=e=>{
    const p=new DOMPoint(e.clientX,e.clientY).matrixTransform(svg.getScreenCTM().inverse());
    $("Hz").value=Math.max(0,(p.x-54)*Number($("Hz").max)/670).toFixed(1);
    update();
  };
  for(const name of ["Axis","Case","Hz"])$(name).onchange=update;
  update();
})();
