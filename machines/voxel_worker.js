// SPDX-License-Identifier: MIT OR Apache-2.0
"use strict";
importScripts(...["sim_parts.js","voxel_materials.js","voxel.js","voxel_gpu.js"].map(name=>name+self.location.search));
self.onmessage=async ({data:{kind,h,axis,engine,options}})=>{
  let device;
  try {
    let parts=Parts;
    if(kind.startsWith("bed")){
      importScripts("voxel_bed.js"+self.location.search);
      parts={base:kind.includes("old")?VoxelBeds.original:kind.includes("r15")?VoxelBeds.revised:VoxelBeds.reinforced};
    }
    if(kind.startsWith("ram-")){
      importScripts("voxel_ram.js"+self.location.search);
      parts={base:RamStudy[kind.slice(4)]};
    }
    const m=Voxel.mesh(kind,h,parts,axis,options);
    // Both solvers consume the same heterogeneous interface rows.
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
        if(m.probe[a]||m.probe[a+1]||m.probe[a+2])marks[i]=2;
        else if(!m.inv[a]&&!m.inv[a+1]&&!m.inv[a+2])marks[i]=1;
      }
    });
    postMessage({cells,origin,nx,ny,nz,N,backend,h,marks,grid:m.grid});
    const answer=device?await solveGPU(device,m,progress):Voxel.cpu(m,progress);
    const field=Voxel.field(m,answer);
    postMessage(field,[field.stress.buffer,field.motion.buffer,field.specific.buffer]);
  }catch(e){ postMessage({error:e.message}); }
  finally{if(device)device.destroy();}
};
