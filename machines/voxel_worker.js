// SPDX-License-Identifier: MIT OR Apache-2.0
"use strict";
importScripts(...["sim_parts.js","voxel.js","voxel_gpu.js"].map(name=>name+self.location.search));
self.onmessage=async ({data:{kind,h,axis,engine}})=>{
  let device;
  try {
    const m=Voxel.mesh(kind,h,Parts,axis);
    let backend="CPU";
    if(engine!=="CPU" && navigator.gpu) {
      try {
        const adapter=await navigator.gpu.requestAdapter();
        if(adapter)device=await adapter.requestDevice();
      }catch(e){ if(engine==="WebGPU")throw e; }
    }
    if(device)backend="WebGPU";
    if(!device && engine==="WebGPU")throw Error("WebGPU unavailable. Try Auto on HTTPS or localhost.");
    const {N,cells,origin,nx,ny,nz}=m;
    const progress=(it,norm)=>postMessage({backend,it,norm});
    // Mark voxel faces adjacent to fixed or loaded nodes for boundary review.
    const marks=new Uint8Array(cells.length);
    cells.forEach((k,i)=>{
      for(const j of m.corners){
        const a=m.id[k+j]*4;
        if(m.F[a]||m.F[a+1]||m.F[a+2])marks[i]=2;
        else if(!m.inv[a]&&!m.inv[a+1]&&!m.inv[a+2])marks[i]=1;
      }
    });
    postMessage({cells,origin,nx,ny,nz,N,backend,h,marks,grid:m.grid});
    const answer=device?await solveGPU(device,m,progress):Voxel.cpu(m,progress);
    const field=Voxel.field(m,answer);
    postMessage(field,[field.stress.buffer]);
  }catch(e){ postMessage({error:e.message}); }
  finally{if(device)device.destroy();}
};
