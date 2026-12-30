// SPDX-License-Identifier: MIT OR Apache-2.0
"use strict";
// Collocated generalized response in µm/kN. Higher modes retained as a
// constant residual flexibility. Damping inputs below are fractions.
function bedResponse(row,axis,steel,core){
  const modes=row.modes.map(m=>({...m,z:steel*m.steel+core*m.fill,r:m.static[axis]}));
  const staticValue=row.static[axis];
  function at(f){
    let re=staticValue,im=0;
    for(const {hz,r,z} of modes){
      const q=f/hz,a=1-q*q,b=2*z*q,d=a*a+b*b;
      re+=r*(a/d-1); im-=r*b/d;
    }
    return {f,re,im,value:Math.hypot(re,im)};
  }
  // Include modal centres and nearby points to resolve narrow resonances.
  const points=Array.from({length:1001},(_,i)=>at(i));
  for(const m of modes)if(m.hz<=1000){
    for(let j=-50;j<=50;j++){
      const f=m.hz*(1+j*m.z/10);
      if(f>=0&&f<=1000)points.push(at(f));
    }
  }
  points.sort((a,b)=>a.f-b.f);
  const peak=points.reduce((a,b)=>a.value>b.value?a:b);
  return {modes,staticValue,at,points,peak,row};
}
if(typeof module!=="undefined")module.exports=bedResponse;
if(typeof document!=="undefined"){
  const $=id=>document.getElementById(id);
  const label=row=>{
    const [a,b]=row.case.split("-");
    return [{empty:"Empty",front:"Front",both:"Central pair",all:"Full"}[a],
      {dry:"Empty",all:"Full",first:"First bay",front:"Nose + first",back:"Rear"}[b]];
  };
  const val=(name,min,max)=>Math.min(max,Math.max(min,Number($(name).value)));
  let selected="all-all";
  function update(){
    const axis=+$("axis").value, mesh=+$("mesh").value;
    const steel=val("steel",.05,5)/100,core=val("core",0,10)/100;
    const data=BedModes.filter(r=>r.maxh===mesh).map(r=>bedResponse(r,axis,steel,core));
    const cur=data.find(d=>d.row.case===selected)||data.at(-1),ref=data[0];
    selected=cur.row.case;
    const f=val("rpm",0,60000)/60*val("edges",1,100)*val("order",1,10);
    const hz=v=>v.toFixed(1)+" Hz", fmt=v=>v.toFixed(2),pct=v=>(100*v).toFixed(2)+"%";
    const cells=a=>a.map(t=>"<td>"+t+"</td>").join("");
    $("cases").innerHTML=data.map(d=>'<tr class="'+(cur===d?"active":"")+'">'+
      cells(['<button data-key="'+d.row.case+'" aria-pressed="'+(cur===d)+'">'+label(d.row)[0]+'</button>',label(d.row)[1],
        d.row.fill.toFixed(1),d.staticValue.toFixed(3),fmt(d.peak.value),hz(d.peak.f),pct(1-d.peak.value/ref.peak.value)])+"</tr>").join("");
    for(const b of $("cases").querySelectorAll("button"))b.onclick=()=>{
      selected=b.dataset.key;update();
      $("cases").querySelector('[aria-pressed="true"]').focus({preventScroll:true});
    };
    $("title").textContent="Lower "+label(cur.row)[0].toLowerCase()+" · upper "+label(cur.row)[1].toLowerCase()+" · "+(axis?"Y":"X");
    $("amount").textContent=cur.row.fill.toFixed(1)+" kg  /  "+(cur.row.fill/2.35).toFixed(1)+" L";
    $("peak").textContent=fmt(cur.peak.value)+" µm/kN at "+hz(cur.peak.f);
    $("at").textContent=hz(f)+(f>1000?" · outside band":" · "+fmt(cur.at(f).value)+" µm/kN");
    $("modes").innerHTML=cur.modes.filter(m=>m.hz<=1000).map(m=>"<tr>"+cells([
      hz(m.hz),pct(m.steel),pct(m.fill),pct(m.foot),(100*m.z).toFixed(3)+"%",
      fmt(Math.log(10)/(2*Math.PI*m.hz*m.z)),fmt(m.r/(2*m.z))
    ])+"</tr>").join("");
    const x=f=>58+f*.80,hi=Math.ceil(Math.log10(Math.max(cur.peak.value,ref.peak.value))),
      y=v=>Math.min(267,20+247*(hi-Math.log10(Math.max(.01,v)))/(hi+2));
    let lines="";
    for(let i=-2;i<=hi;i++)lines+='<path d="M58 '+y(10**i)+'h800"/><text x="49" y="'+(y(10**i)+5)+'" text-anchor="end">'+10**i+'</text>';
    for(let i=0;i<=1000;i+=100)lines+='<path d="M'+x(i)+' 20v247"/><text x="'+x(i)+'" y="290" text-anchor="middle">'+i+'</text>';
    const plot=(d,c)=>'<polyline stroke="'+c+'" stroke-width="2" fill="none" points="'+d.points.map(p=>x(p.f).toFixed(2)+","+y(p.value).toFixed(2)).join(" ")+'"/>';
    $("chart").innerHTML='<g stroke="#d9e0df">'+lines+'</g>'+plot(ref,"#909caa")+plot(cur,"#007770")+
      (f<=1000?'<path stroke="#bc5612" stroke-width="2" stroke-dasharray="5 4" d="M'+x(f)+' 20v247"/>':"");
  }
  function preset(rpm,edges){$("rpm").value=rpm;$("edges").value=edges;$("order").value=1;update();}
  $("hob").onclick=()=>preset(216,14);
  $("mill").onclick=()=>preset(7500,4);
  for(const el of document.querySelectorAll("input,select"))el.onchange=()=>{if(el.type==="number")el.value=val(el.id,+el.min,+el.max);update();};
  update();
}
