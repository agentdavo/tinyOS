// SPDX-License-Identifier: MIT OR Apache-2.0
"use strict";
// Complex modal superposition with quasi-static correction and thermal bases.
// Keep the basis on the GPU across cuts, damping changes and frequency sweeps.
async function assemblyGPU(n,fields){
  if(!navigator.gpu)throw Error("WebGPU unavailable");
  const adapter=await navigator.gpu.requestAdapter();
  if(!adapter)throw Error("No GPU adapter");
  const device=await adapter.requestDevice(),B=GPUBufferUsage;
  try{
    if(fields.byteLength>device.limits.maxStorageBufferBindingSize)throw Error("Basis exceeds GPU buffer limit");
    const module=device.createShaderModule({code:`
@group(0) @binding(0) var<storage,read> basis:array<f32>;
@group(0) @binding(1) var<storage,read> weights:array<vec2<f32>>;
@group(0) @binding(2) var<storage,read_write> outputField:array<vec4<f32>>;
@compute @workgroup_size(128)
fn main(@builtin(global_invocation_id) id:vec3<u32>){
  if(id.x>=${n}u){return;}
  var re=vec3<f32>(0.0);var im=vec3<f32>(0.0);
  for(var j=0u;j<arrayLength(&weights);j++){
    let gain=weights[j];
    if(any(gain!=vec2<f32>(0.0))){
      let k=3u*(id.x+j*${n}u);
      let v=vec3<f32>(basis[k],basis[k+1u],basis[k+2u]);
      re+=gain.x*v;
      im+=gain.y*v;
    }
  }
  outputField[2u*id.x]=vec4<f32>(re,0);
  outputField[2u*id.x+1u]=vec4<f32>(im,0);
}`});
    const pipeline=await device.createComputePipelineAsync({layout:"auto",compute:{module,entryPoint:"main"}});
    const make=(size,usage)=>device.createBuffer({size,usage});
    const basis=make(fields.byteLength,B.STORAGE|B.COPY_DST);
    const weights=make(8*fields.length/(3*n),B.STORAGE|B.COPY_DST);
    const output=make(n*32,B.STORAGE|B.COPY_SRC),read=make(n*32,B.COPY_DST|B.MAP_READ);
    const group=device.createBindGroup({layout:pipeline.getBindGroupLayout(0),
      entries:[basis,weights,output].map((buffer,binding)=>({binding,resource:{buffer}}))});
    device.queue.writeBuffer(basis,0,fields);
    return {close:()=>device.destroy(),async run(w){
      device.queue.writeBuffer(weights,0,Float32Array.from(w));
      const enc=device.createCommandEncoder(),pass=enc.beginComputePass();
      pass.setPipeline(pipeline);pass.setBindGroup(0,group);pass.dispatchWorkgroups(Math.ceil(n/128));pass.end();
      enc.copyBufferToBuffer(output,0,read,0,n*32);device.queue.submit([enc.finish()]);
      await read.mapAsync(GPUMapMode.READ);
      const data=new Float32Array(read.getMappedRange().slice(0));read.unmap();
      return data;
    }};
  }catch(e){device.destroy();throw e;}
}
