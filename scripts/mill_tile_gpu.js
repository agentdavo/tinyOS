// SPDX-License-Identifier: MIT OR Apache-2.0
// Each 8x8x8 H8 submodel owns one workgroup. Solve for the correction
// about the interpolated field. All dot products stay in workgroup RAM.
async function millTiles(device, kernels) {
  const code=`
@group(0) @binding(0) var<storage,read> k:array<vec4f>;
@group(0) @binding(1) var<storage,read> src:array<u32>;
@group(0) @binding(2) var<storage,read> spans:array<vec2u>;
@group(0) @binding(3) var<storage,read_write> out:array<vec4f>;
var<workgroup> p:array<vec3f,729>;
var<workgroup> partial:array<vec2f,128>;
fn sum(l:u32,v:vec2f)->vec2f{
  workgroupBarrier();
  partial[l]=v;
  workgroupBarrier();
  for(var s=64u;s>0u;s>>=1u){
    if(l<s){partial[l]+=partial[l+s];}
    workgroupBarrier();
  }
  return workgroupUniformLoad(&partial[0]);
}
@compute @workgroup_size(128)
fn run(@builtin(workgroup_id) id:vec3u,@builtin(local_invocation_index) l:u32){
  let span=spans[id.x];
  var r:array<vec3f,3>;
  var ap:array<vec3f,3>;
  var at:array<u32,3>;
  var base:array<u32,3>;
  var inv:array<f32,3>;
  var a=vec2f(0);
  for(var j=0u;j<3u;j++){
    let i=l+128u*j;
    if(i<span.y){
      let off=span.x+10u*i;
      let key=src[off];
      let t=off+1u+id.y*3u;
      at[j]=key%1024u;
      base[j]=(key/1024u)*81u;
      inv[j]=1.0/k[base[j]+39u].x;
      r[j]=bitcast<vec3f>(vec3u(src[t],src[t+1u],src[t+2u]));
      p[at[j]]=inv[j]*r[j];
      a+=vec2f(dot(p[at[j]],r[j]),dot(r[j],r[j]));
    }
  }
  var v=sum(l,a);
  let tol=max(1e-17,v.y*1e-10);
  var energy=0.0;
  var it=0u;
  loop {
    if(it>=88u || v.y<=tol){break;}
    var den=0.0;
    for(var j=0u;j<3u;j++){
      if(l+128u*j<span.y){
        var z=vec3f(0);
        for(var q=0u;q<27u;q++){
          let n=at[j]+(q%3u)+9u*((q/3u)%3u)+81u*(q/9u)-91u;
          let b=vec4f(p[n],0);
          let m=base[j]+q*3u;
          z+=vec3f(dot(k[m],b),dot(k[m+1u],b),dot(k[m+2u],b));
        }
        ap[j]=z;
        den+=dot(z,p[at[j]]);
      }
    }
    let alpha=v.x/sum(l,vec2f(den,0)).x;
    energy+=alpha*v.x;
    a=vec2f(0);
    for(var j=0u;j<3u;j++){
      r[j]-=alpha*ap[j];
      a+=vec2f(inv[j],1.0)*dot(r[j],r[j]);
    }
    let next=sum(l,a);
    for(var j=0u;j<3u;j++){
      if(l+128u*j<span.y){p[at[j]]=inv[j]*r[j]+(next.x/v.x)*p[at[j]];}
    }
    v=next;
    it++;
    workgroupBarrier();
  }
  if(l==0u){out[id.x*3u+id.y]=vec4f(energy,v.y,tol,f32(it));}
}`;
  const module=device.createShaderModule({code});
  for(const m of (await module.getCompilationInfo()).messages)if(m.type==='error')throw Error(m.message);
  const pipe=await device.createComputePipelineAsync({layout:'auto',compute:{module,entryPoint:'run'}});
  const batch=512;
  const buf=(size,usage=GPUBufferUsage.STORAGE|GPUBufferUsage.COPY_DST)=>device.createBuffer({size,usage});
  const K=buf(kernels.byteLength);
  device.queue.writeBuffer(K,0,kernels);
  // Independent in-flight ranges. Bound memory independently of machine size.
  const rings=Array.from({length:3},()=>{
    const size=batch*48;
    const data=buf(batch*(8+343*40)), spans=buf(batch*8), result=buf(size,GPUBufferUsage.STORAGE|GPUBufferUsage.COPY_SRC);
    const read=buf(size,GPUBufferUsage.MAP_READ|GPUBufferUsage.COPY_DST);
    const bind=device.createBindGroup({layout:pipe.getBindGroupLayout(0),entries:[K,data,spans,result].map((buffer,binding)=>({binding,resource:{buffer}}))});
    return {data,spans,result,read,bind};
  });
  return async function solve(bytes){
    const a=new Uint32Array(bytes);
    let off=0, seq=0;
    const outs=[];
    async function dispatch(slot){
      while(off<a.length){
        const first=off,idx=seq++, table=new Uint32Array(2*batch);
        let count=0;
        while(off<a.length && count<batch){
          const n=a[off];
          if(n>343 || off+2+10*n>a.length)throw Error("Invalid tile");
          table[2*count]=off-first+2;table[2*count+1]=n;
          count++;off+=2+10*n;
        }
        device.queue.writeBuffer(slot.spans,0,table);
        device.queue.writeBuffer(slot.data,0,a.subarray(first,off));
        const enc=device.createCommandEncoder(),pass=enc.beginComputePass();
        pass.setPipeline(pipe);pass.setBindGroup(0,slot.bind);
        pass.dispatchWorkgroups(count,3);pass.end();
        enc.copyBufferToBuffer(slot.result,0,slot.read,0,count*48);
        device.queue.submit([enc.finish()]);
        await slot.read.mapAsync(GPUMapMode.READ);
        outs[idx]=slot.read.getMappedRange(0,count*48).slice(0);
        slot.read.unmap();
      }
    }
    await Promise.all(rings.map(dispatch));
    return new Blob(outs);
  };
}
