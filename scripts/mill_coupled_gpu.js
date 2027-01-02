// SPDX-License-Identifier: MIT OR Apache-2.0
// Compute all H8 harmonic extension columns on WebGPU. The outer solver
// assembles their interface reactions and retains interior dynamic DOFs.
"use strict";
const fs=require("node:fs"), path=require("node:path"), http=require("node:http");
const cp=require("node:child_process"), os=require("node:os");
const [pose,step]=process.argv.slice(2);
if(!["mounted","free","nose","compact","feed","lateral","precision","deep","pair","neck","span"].includes(pose)||!["2","4"].includes(step))throw Error("Use mounted|free|nose|compact|feed|lateral|precision|deep|pair|neck|span 2|4");
const root=path.resolve("build/coupled",pose);
const jobs=JSON.parse(fs.readFileSync(path.join(root,"jobs"+step+".json")));
if(!jobs.every((s,i)=>s===step+"mm-"+i))throw Error("Bad job name");

async function compute(count){
  const adapter=await navigator.gpu.requestAdapter({powerPreference:"high-performance"});
  if(!adapter)throw Error("WebGPU adapter required");
  const device=await adapter.requestDevice({requiredFeatures:adapter.features.has("subgroups")?["subgroups"]:[]});
  try{
    for(let t=0;t<count;t++){
      const data=await (await fetch("/input/"+t)).arrayBuffer();
      const [sx,sy,sz,n,cols]=new Uint32Array(data,0,5);
      const cells=new Uint32Array(data,20,2*n);
      // Header is not aligned for doubles.
      const rhs=new Float64Array(data.slice(20+8*n));
      const out=new Float64Array(rhs.length);
      const nx=sx+2,ny=sy+2,plane=nx*ny,span=plane*(sz+2);
      const offsets=Int32Array.from({length:27},(_,q)=>q%3-1+nx*(Math.floor(q/3)%3-1)+plane*(Math.floor(q/9)-1));
      let worst=0;
      // Shared Krylov polynomial for a block diagonal bundle of columns.
      // Zero halo on each copy prevents wrap-around between right hand sides.
      for(let first=0;first<cols;first+=32){
        const bundle=Math.min(32,cols-first),N=1+n*bundle;
        const info=new Uint32Array(2*N),id=new Uint32Array(span*bundle);
        const F=new Float64Array(4*N),inv=new Float64Array(4*N);
        for(let j=0;j<bundle;j++)for(let a=0;a<n;a++){
          const i=1+j*n+a,k=cells[2*a],mask=cells[2*a+1];
          const address=j*span+1+k%sx+nx*(1+Math.floor(k/sx)%sy)+plane*(1+Math.floor(k/(sx*sy)));
          id[address]=i;info[2*i]=address;info[2*i+1]=mask;
          for(let b=0;b<3;b++){
            F[4*i+b]=rhs[3*(first*n+i-1)+b];
            inv[4*i+b]=1/Voxel.K[mask*324+13*12+5*b];
          }
        }
        if(!Voxel.dot(F,F))continue;
        const result=await solveGPU(device,{N,nx,ny,offsets,info,id,F,inv,kernel:Voxel.K},undefined,1e-10);
        if(!(result.norm<1e-9))throw Error("Extension residual "+result.norm);
        worst=Math.max(worst,result.norm);
        for(let i=1;i<N;i++)for(let b=0;b<3;b++)out[3*(first*n+i-1)+b]=result.x[4*i+b];
      }
      const reply=await fetch("/output/"+t+"?res="+worst,{method:"POST",body:out});
      if(!reply.ok)throw Error("Bad output");
    }
  }finally{device.destroy();}
}

const source=["voxel_materials","voxel","voxel_gpu"].map(s=>fs.readFileSync("machines/"+s+".js","utf8")).join("\n");
const html="<script>"+source+"\n("+compute.toString()+")("+jobs.length+").then(()=>fetch('/done'),e=>fetch('/fail',{method:'POST',body:String(e.stack||e)}))</script>";
let next=0,child,timer;
const server=http.createServer((req,res)=>{
  const url=new URL(req.url,"http://localhost"),key=url.pathname;
  if(key==="/"){res.setHeader("Content-Type","text/html");return res.end(html);}
  const dir=next<jobs.length?path.join(root,jobs[next]):null;
  if(dir&&key==="/input/"+next)return fs.createReadStream(path.join(dir,"in.bin")).pipe(res);
  if(key==="/done"&&next===jobs.length){res.end();finish(0);return;}
  if(req.method!=="POST"||!(key==="/fail"||dir&&key==="/output/"+next))return res.writeHead(404).end();
  const chunks=[];
  req.on("data",b=>chunks.push(b));
  req.on("end",()=>{
    const data=Buffer.concat(chunks);
    if(key==="/fail"){console.error(data.toString());res.end();return finish(1);}
    const input=fs.readFileSync(path.join(dir,"in.bin"));
    if(data.length!==input.length-20-8*input.readUInt32LE(12))return res.writeHead(400).end();
    fs.writeFileSync(path.join(dir,"extension.bin"),data);
    console.log(jobs[next++],data.length,"WebGPU residual",url.searchParams.get("res"));
    res.end();
  });
});
function finish(code){
  clearTimeout(timer);process.exitCode=code;server.close();child.kill();
}
server.listen(0,"127.0.0.1",()=>{
  const profile=fs.mkdtempSync(path.join(os.tmpdir(),"mill-coupled-"));
  child=cp.spawn(process.env.CHROME||"C:/Program Files/Google/Chrome/Application/chrome.exe",
    ["--headless=new","--no-first-run","--disable-background-networking","--user-data-dir="+profile,
      "http://127.0.0.1:"+server.address().port+"/"],{windowsHide:true,stdio:"ignore"});
  timer=setTimeout(()=>finish(1),600000);
  child.once("error",console.error);
  child.once("close",()=>{
    if(server.listening)finish(1);
    if(path.dirname(profile)===path.resolve(os.tmpdir())&&path.basename(profile).startsWith("mill-coupled-"))
      fs.rm(profile,{recursive:true,force:true,maxRetries:10,retryDelay:200},e=>{if(e)console.warn(e.message);});
  });
});
