// SPDX-License-Identifier: MIT OR Apache-2.0
"use strict";
importScripts(...["sim_parts.js","voxel_materials.js","voxel.js","voxel_gpu.js"].map(name=>name+self.location.search));
self.onmessage=async ({data:{kind,h,axis,engine,options}})=>{
  let device;
  try {
    let parts=Parts;
    if(kind.startsWith("bed-fork")){
      importScripts("voxel_fork.js"+self.location.search);
      parts=ForkBed;
    }else if(kind.startsWith("bed")){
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
        const adapter=await navigator.gpu.requestAdapter({powerPreference:"high-performance"});
        if(adapter){
          const caps=adapter.limits;
          const split=caps.maxStorageBuffersPerShaderStage>=10;
          const bytes=Math.max(m.id.byteLength,m.info.byteLength,m.kernel.length*4,m.N*(split?16:64));
          if(bytes>Math.min(caps.maxBufferSize,caps.maxStorageBufferBindingSize))
            throw Error("This mesh exceeds the adapter's storage binding limit");
          device=await adapter.requestDevice({
            requiredFeatures:adapter.features.has("subgroups")?["subgroups"]:[],
            requiredLimits:{
              maxStorageBuffersPerShaderStage:split?10:8,
              maxStorageBufferBindingSize:Math.max(134217728,bytes),
              maxBufferSize:Math.max(268435456,bytes)
            }
          });
        }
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
        else if(marks[i]!==2&&(m.spring[k+j]||!m.inv[a]||!m.inv[a+1]||!m.inv[a+2]))marks[i]=1;
      }
    });
    postMessage({cells,origin,nx,ny,nz,N,dofs:m.dofs,backend,h,marks,grid:m.grid});
    const answer=device?await solveGPU(device,m,progress):Voxel.cpu(m,progress);
    const field=Voxel.field(m,answer);
    postMessage(field,[field.stress.buffer,field.rotation.buffer,field.motion.buffer,field.specific.buffer]);
  }catch(e){ postMessage({error:e.message}); }
  finally{if(device)device.destroy();}
};
