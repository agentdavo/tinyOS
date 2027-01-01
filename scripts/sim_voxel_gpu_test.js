// SPDX-License-Identifier: MIT OR Apache-2.0
// Optional hardware audit. From repo root set CHROME to your browser executable.
"use strict";
const fs=require("node:fs"),cp=require("node:child_process"),http=require("node:http");
const os=require("node:os"),path=require("node:path");
const profile=fs.mkdtempSync(path.join(os.tmpdir(),"mill-vcheck-"));
const files=["voxel_materials","voxel","voxel_fork","voxel_gpu"];
const ram=process.argv.includes("--ram");
if(ram)files.push("voxel_ram");
async function audit(full,ram) {
  const report=message=>fetch("/progress",{method:"POST",body:JSON.stringify(message)});
  const gpu=await navigator.gpu.requestAdapter({powerPreference:"high-performance"});
  if(!gpu)throw Error("WebGPU adapter unavailable");
  const split=gpu.limits.maxStorageBuffersPerShaderStage>=10;
  const wave=gpu.features.has("subgroups");
  for(const wide of split?[false,true]:[false]) for(const waves of wave?[false,true]:[false]){
    const adapter=await navigator.gpu.requestAdapter({powerPreference:"high-performance"});
    const dev=await adapter.requestDevice({requiredLimits:{maxStorageBuffersPerShaderStage:wide?10:8},
      requiredFeatures:waves?["subgroups"]:[]});
    try {
      const cases=[["bar",5,0,{}],["bar",2.5,1,{}],["bar",2,2,{}],
        ["coupon",5,1,{thermal:true,force:500,fill:VoxelMaterials.fill.matched}]];
      if(wide===split&&waves===wave){
        cases.push(["bed-fork-bay",5,0,{}],["bed-fork-bay",5,1,{}]);
        if(ram)for(const k of ["ram-feed","ram-mounted"])for(const j of [0,1])cases.push([k,2,j,{}]);
        if(full)cases.push(["bed-fork-bay",2,0,{}],["bed-fork",5,0,{fill:VoxelMaterials.fill.matched}],
          ["bed-fork",5,1,{fill:VoxelMaterials.fill.matched}]);
      }
      for(const [kind,h,axis,options] of cases){
        const m=Voxel.mesh(kind,h,kind.startsWith("ram-")?{base:RamStudy[kind.slice(4)]}:ForkBed,Math.min(1,axis),options);
        if(kind==="bar"&&axis!==2){
          m.F.fill(0);
          for(let i=1;i<m.N;i++){
            const k=m.info[2*i], z=m.Z(k),x=m.X(k)-10,y=m.Y(k)-10;
            for(let j=0;j<3;j++)m.inv[4*i+j]=z===0?0:1/m.kernel[m.info[2*i+1]*324+13*12+j*5];
            if(z===60){
              if(axis===0)m.F[4*i]=1;
              else {m.F[4*i]=-y;m.F[4*i+1]=x;}
            }
          }
        }
        const dofs=m.inv.reduce((n,q)=>n+Number(q>0),0);
        const ref=m.N<50000?Voxel.cpu(m,undefined,1e-8):null;
        const a=await solveGPU(dev,m);
        const f=Voxel.field(m,a);
        const norm=v=>Math.sqrt(Voxel.dot(v,v));
        const diff=ref?norm(a.x.map((v,i)=>v-ref.x[i]))/norm(ref.x):null;
        await report({wide,waves,kind,h,axis,dofs,it:a.it,residual:a.norm,flex:f.flex,diff});
        if(ref&&!(diff<.00002))throw Error("GPU displacement differs from CPU");
      }
    }finally{dev.destroy();}
  }
}
const source=files.map(f=>fs.readFileSync("machines/"+f+".js","utf8")).join("\n");
const page='<script>'+source+'\n('+audit.toString()+')('+process.argv.includes("--full")+","+ram+').then(()=>fetch("/ok"),e=>fetch("/fail",{method:"POST",body:String(e.stack||e)}))</script>';
let child,timer;
const server=http.createServer((req,res)=>{
  if(req.url==="/"){res.setHeader("Content-Type","text/html");return res.end(page);}
  if(!["/ok","/progress","/fail"].includes(req.url))return res.writeHead(404).end();
  let body="";
  req.on("data",chunk=>body+=chunk);
  req.on("end",()=>{
    res.end();console.log(req.url,body);
    if(req.url!=="/progress"){
      process.exitCode=Number(req.url!=="/ok");clearTimeout(timer);child.kill();server.close();
    }
  });
});
server.listen(0,"127.0.0.1",()=>{
  child=cp.spawn(process.env.CHROME||"C:/Program Files/Google/Chrome/Application/chrome.exe",
    ["--headless=new","--no-first-run","--disable-background-networking","--user-data-dir="+profile,
     "http://127.0.0.1:"+server.address().port+"/"],{windowsHide:true,stdio:"ignore"});
  timer=setTimeout(()=>{child.kill();process.exitCode=1;console.error("GPU timeout");},ram||process.argv.includes("--full")?900000:180000);
  child.on("exit",()=>{
    if(server.listening)process.exitCode=1;
    clearTimeout(timer);server.close();
    // Chrome helpers may still hold the profile briefly after the parent exits.
    if(path.dirname(profile)===path.resolve(os.tmpdir())&&path.basename(profile).startsWith("mill-vcheck-")){
      fs.rm(profile,{recursive:true,force:true,maxRetries:10,retryDelay:200},err=>{
        if(err)console.warn("Temporary Chrome profile still in use",profile,err.code);
      });
    }
  });
});
