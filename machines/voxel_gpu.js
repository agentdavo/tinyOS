// SPDX-License-Identifier: MIT OR Apache-2.0
// Matrix-free, diagonally preconditioned conjugate gradient. Each invocation
// gathers one nodal row. Only reduction scalars cross work groups between passes.
"use strict";
async function solveGPU(device,m,progress=()=>{},tolerance=m.thermal?1e-6:1e-5) {
  const {N,nx,ny}=m, groups=Math.ceil(N/128);
  const split=device.limits.maxStorageBuffersPerShaderStage>=10;
  const wave=device.features.has("subgroups");
  // Dispatch a rectangle when a dense grid would exceed the 1D limit.
  const rows=Math.ceil(groups/device.limits.maxComputeWorkgroupsPerDimension);
  const width=Math.ceil(groups/rows);
  let code=`
const n=${N}u;
const groups=${groups}u;
@group(0) @binding(0) var<storage,read> info:array<vec2u>;
@group(0) @binding(1) var<storage,read> ids:array<u32>;
@group(0) @binding(2) var<storage,read> K:array<vec4f>;
@group(0) @binding(3) var<storage,read_write> p:array<vec4f>;
@group(0) @binding(4) var<storage,read_write> state:array<vec4f>; // x, residual, Ap, inverse diagonal
@group(0) @binding(5) var<storage,read_write> partial:array<vec2f>;
@group(0) @binding(6) var<storage,read_write> ctl:array<f32>; // rho, alpha, beta, rr, threshold, iteration, status
var<workgroup> sum:array<vec2f,128>;
fn reduce(l:u32, v:vec2f) -> vec2f {
  sum[l]=v;
  workgroupBarrier();
  for(var d=64u;d>0u;d=d/2u) {
    if(l<d){sum[l]+=sum[l+d];}
    workgroupBarrier();
  }
  return sum[0];
}
fn total(l:u32) -> vec2f {
  var v=vec2f(0);
  for(var j=l;j<groups;j+=128u){v+=partial[j];}
  return reduce(l,v);
}
@compute @workgroup_size(128)
fn product(@builtin(global_invocation_id) g:vec3u,@builtin(local_invocation_index) l:u32){
  let i=g.x+g.y*${128*width}u;
  var val=0.0;
  if(i>0u && i<n && ctl[6]==0.0) {
    let node=info[i];
    var a=vec3f(0);
    for(var j=0u;j<27u;j++){
      let off=i32(j%3u)+i32(j/3u%3u)*${nx}+i32(j/9u)*${nx*ny}-${1+nx+nx*ny};
      let q=ids[u32(i32(node.x)+off)];
      // node.y selects a material-weighted stencil for this interface.
      let k=(node.y*27u+j)*3u;
      let b=p[q];
      a+=vec3f(dot(K[k],b),dot(K[k+1u],b),dot(K[k+2u],b));
    }
    let ap=select(vec4f(0),vec4f(a,0),state[3u*n+i]>vec4f(0));
    state[2u*n+i]=ap;
    val=dot(ap,p[i]);
  }
  let s=reduce(l,vec2f(val,0));
  if(l==0u && i/128u<groups){partial[i/128u]=s;}
}
@compute @workgroup_size(128)
fn alpha(@builtin(local_invocation_index) l:u32){
  let s=total(l);
  if(l==0u && ctl[6]==0.0){
    if(s.x>0.0){ctl[1]=ctl[0]/s.x;}else{ctl[6]=-1.0;}
  }
}
@compute @workgroup_size(128)
fn update(@builtin(global_invocation_id) g:vec3u,@builtin(local_invocation_index) l:u32){
  let i=g.x+g.y*${128*width}u;
  var v=vec2f(0);
  if(i<n && ctl[6]==0.0){
    state[i]+=ctl[1]*p[i];
    let r=state[n+i]-ctl[1]*state[2u*n+i];
    state[n+i]=r;
    v=vec2f(dot(r,r*state[3u*n+i]),dot(r,r));
  }
  let s=reduce(l,v);
  if(l==0u && i/128u<groups){partial[i/128u]=s;}
}
@compute @workgroup_size(128)
fn beta(@builtin(local_invocation_index) l:u32){
  let s=total(l);
  if(l==0u && ctl[6]==0.0){
    ctl[2]=s.x/ctl[0];ctl[0]=s.x;ctl[3]=s.y;ctl[5]+=1.0;
    if(s.y<=ctl[4]){ctl[6]=1.0;}
  }
}
@compute @workgroup_size(128)
fn direction(@builtin(global_invocation_id) g:vec3u){
  let i=g.x+g.y*${128*width}u;
  if(i<n && ctl[6]==0.0){p[i]=state[n+i]*state[3u*n+i]+ctl[2]*p[i];}
}`;
  if(split){
    code=code.replace(/state\[3u\*n\+i\]/g,"invDiag[i]").replace(/state\[2u\*n\+i\]/g,"prod[i]")
      .replace(/state\[n\+i\]/g,"resid[i]")+ `
@group(0) @binding(7) var<storage,read_write> resid:array<vec4f>;
@group(0) @binding(8) var<storage,read_write> prod:array<vec4f>;
@group(0) @binding(9) var<storage,read> invDiag:array<vec4f>;`;
  }
  if(wave){
    // Each reduction runs once per workgroup. Election is independent of
    // lane numbering. Never assume subgroup size or contiguous local IDs.
    code="enable subgroups;\n"+code.slice(0,code.indexOf("fn reduce"))+`
var<workgroup> used:atomic<u32>;
fn reduce(l:u32, v:vec2f) -> vec2f {
  let t=subgroupAdd(v);
  if(subgroupElect()){sum[atomicAdd(&used,1u)]=t;}
  workgroupBarrier();
  var result=vec2f(0);
  if(l==0u){
    let count=atomicLoad(&used);
    for(var j=0u;j<count;j++){result+=sum[j];}
  }
  return result;
}
`+code.slice(code.indexOf("fn total"));
  }
  const buffers=[], queue=device.queue, bytes=16*N;
  const S=GPUBufferUsage.STORAGE, src=GPUBufferUsage.COPY_SRC, dst=GPUBufferUsage.COPY_DST;
  function buffer(data,usage=S|src|dst) {
    const size=data.byteLength||data;
    if(size>device.limits.maxBufferSize || ((usage&S) && size>device.limits.maxStorageBufferBindingSize))
      throw Error("Grid exceeds this adapter's buffer limit. Use 5 mm.");
    const b=device.createBuffer({size,usage});
    buffers.push(b);
    if(data.byteLength)queue.writeBuffer(b,0,data);
    return b;
  }
  async function read(enc,b,size,stage) {
    enc.copyBufferToBuffer(b,0,stage,0,size);
    queue.submit([enc.finish()]);
    await stage.mapAsync(GPUMapMode.READ);
    const a=new Float32Array(stage.getMappedRange().slice(0));
    stage.unmap();
    return a;
  }
  try {
    const module=device.createShaderModule({code});
    const errors=(await module.getCompilationInfo()).messages.filter(q=>q.type==="error");
    if(errors.length)throw Error(errors[0].message);
    const data=[buffer(m.info),buffer(m.id),buffer(new Float32Array(m.kernel)),buffer(bytes),
      buffer(split?bytes:4*bytes),buffer(groups*8),buffer(32)];
    if(split)data.push(buffer(bytes),buffer(bytes),buffer(bytes));
    const layout=device.createBindGroupLayout({entries:data.map((_,binding)=>({binding,
      visibility:GPUShaderStage.COMPUTE,buffer:{type:binding<3||binding===9?"read-only-storage":"storage"}}))});
    const bind=device.createBindGroup({layout,entries:data.map((buffer,binding)=>({binding,resource:{buffer}}))});
    const pipelines=await Promise.all(["product","alpha","update","beta","direction"].map(entryPoint=>
      device.createComputePipelineAsync({layout:device.createPipelineLayout({bindGroupLayouts:[layout]}),compute:{module,entryPoint}})));
    const ctl=buffer(32,GPUBufferUsage.MAP_READ|dst), out=buffer(bytes,GPUBufferUsage.MAP_READ|dst);
    const x=new Float64Array(4*N), base=Voxel.dot(m.F,m.F);
    queue.writeBuffer(data[split?9:4],split?0:3*bytes,new Float32Array(m.inv));
    let it=0,norm=1,r=m.F;
    // Residual replacement with double precision accumulation between GPU solves.
    for(let round=0;round<8 && norm>tolerance;round++){
      const p=new Float32Array(4*N);
      for(let j=0;j<p.length;j++)p[j]=m.inv[j]*r[j];
      queue.writeBuffer(data[3],0,p);
      const clear=device.createCommandEncoder();clear.clearBuffer(data[4],0,bytes);queue.submit([clear.finish()]);
      queue.writeBuffer(data[split?7:4],split?0:bytes,new Float32Array(r));
      queue.writeBuffer(data[6],0,new Float32Array([Voxel.dot(p,r),0,0,base*norm*norm,base*norm*norm*1e-7,0,0,0]));
      let count=0;
      for(;;){
        const enc=device.createCommandEncoder(), pass=enc.beginComputePass();
        pass.setBindGroup(0,bind);
        for(let step=0;step<40;step++)for(let j=0;j<5;j++){
          pass.setPipeline(pipelines[j]);
          if(j===1||j===3)pass.dispatchWorkgroups(1);
          else pass.dispatchWorkgroups(width,rows);
        }
        pass.end();
        const s=await read(enc,data[6],32,ctl);
        if(s[6]<0 || !Number.isFinite(s[3]) || s[5]<=count)throw Error("GPU solve stalled or device lost");
        count=s[5];progress(it+count,Math.sqrt(s[3]/base));
        if(s[6]===1||count>=2200)break;
      }
      it+=count;
      const dx=await read(device.createCommandEncoder(),data[4],bytes,out);
      for(let j=0;j<x.length;j++)x[j]+=dx[j];
      ({r,norm}=Voxel.residual(m,x));
      progress(it,norm);
      if(!Number.isFinite(norm))throw Error("Invalid GPU residual");
    }
    return {x,it,norm,backend:"WebGPU"};
  } finally {for(const b of buffers)b.destroy();}
}
