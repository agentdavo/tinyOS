// SPDX-License-Identifier: MIT OR Apache-2.0
// Linear local fixtures, mm / N / MPa. One displacement vector per shared node.
// Full integration Q1 hexahedra. Store a 27-neighbour stencil per incident-cell mask.
"use strict";
const Voxel = (() => {
  const E=210000, nu=.30, mu=.5/(1+nu), lambda=2*mu*nu/(1-2*nu);
  const bit=(a,i)=>(a>>i)&1;
  function coefficients() {
    const g=new Float64Array(256*27*12);
    for(let a=0;a<8;a++) for(let b=0;b<8;b++){
      const n=13+bit(b,0)-bit(a,0)+3*(bit(b,1)-bit(a,1))+9*(bit(b,2)-bit(a,2));
      // Exact integral of dNa/di * dNb/dj over the unit cube.
      function grad(i,j) {
        let q=(2*bit(a,i)-1)*(2*bit(b,j)-1);
        for(let k=0;k<3;k++) {
          if(k===i && k===j) continue;
          q*= k===i || k===j ? .5 : bit(a,k)===bit(b,k) ? 1/3 : 1/6;
        }
        return q;
      }
      const trace=grad(0,0)+grad(1,1)+grad(2,2);
      for(let i=0;i<3;i++) for(let j=0;j<3;j++){
        const v=lambda*grad(i,j)+mu*(grad(j,i)+(i===j?trace:0));
        for(let mask=1;mask<256;mask++) if(mask&(1<<a)) g[(mask*27+n)*12+i*4+j]+=v;
      }
    }
    return g;
  }
  const K=coefficients();
  function select(parts,kind) {
    const names={floor:["Floor, outside","Floor, inside","Floor rib","C seat compression bar"],
      backer:["Z saddle backing rail"]};
    const list=parts.shapes.filter(s=>{
      const l=parts.lines[s.i];
      return kind==="ram" ? l.part==="ram" && l.kind==="plate" : names[kind].includes(l.name);
    });
    return kind==="backer" ? list.slice(0,1) : list;
  }
  // Odd-even rasterisation of each closed solid, union before assigning nodes.
  function mesh(kind,h,parts,axis=0) {
    if(![2.5,5].includes(h)||![0,1].includes(axis)) throw Error("Unknown pitch or axis");
    const bar=kind==="bar", shapes=bar?[]:select(parts,kind);
    const lo=bar?[0,0,0]:[Infinity,Infinity,Infinity], hi=bar?[20,20,60]:lo.map(()=>-Infinity);
    for(const s of shapes) s.p.forEach((p,i)=>{
      const j=i%3; lo[j]=Math.min(lo[j],p/10); hi[j]=Math.max(hi[j],p/10);
    });
    const [nx,ny,nz]=hi.map((x,j)=>Math.round((x-lo[j])/h)+4);
    const plane=nx*ny, size=plane*nz;
    if(!Number.isFinite(size)||size>12000000) throw Error("Missing geometry or grid too large");
    const grid=new Uint8Array(size), id=new Uint32Array(size), masks=new Uint8Array(size);
    const origin=lo.map((v,j)=>(v+hi[j]-([nx,ny,nz][j])*h)/2);
    const X=k=>origin[0]+k%nx*h, Y=k=>origin[1]+(Math.floor(k/nx)%ny)*h, Z=k=>origin[2]+Math.floor(k/plane)*h;
    if(bar) for(let z=2;z<nz-2;z++) for(let y=2;y<ny-2;y++) for(let x=2;x<nx-2;x++) grid[x+nx*y+plane*z]=1;
    for(const s of shapes) {
      const p=s.p.map((v,i)=>(v/10-origin[i%3])/h), cols=new Map();
      for(let k=0;k<s.t.length;k+=3) {
        const a=3*s.t[k],b=3*s.t[k+1],c=3*s.t[k+2],x=p[a],z=p[a+2];
        const u=p[b]-x,v=p[b+2]-z,w=p[c]-x,r=p[c+2]-z,det=u*r-v*w;
        if(Math.abs(det)<1e-10) continue;
        const xx=Math.max(x,x+u,x+w),zz=Math.max(z,z+v,z+r);
        // A tiny consistent offset keeps rays off shared triangle edges.
        for(let i=Math.floor(Math.min(x,x+u,x+w));i<xx;i++)
          for(let l=Math.floor(Math.min(z,z+v,z+r));l<zz;l++) {
            const dx=i+.50001371-x,dz=l+.50000613-z;
            const f=(dx*r-dz*w)/det,g=(u*dz-v*dx)/det;
            if(f<0||g<0||f+g>1) continue;
            const key=i+plane*l;
            if(!cols.has(key))cols.set(key,[]);
            cols.get(key).push(p[a+1]+f*(p[b+1]-p[a+1])+g*(p[c+1]-p[a+1]));
          }
      }
      for(const [key,c] of cols) {
        c.sort((a,b)=>a-b);
        if(c.length%2)throw Error("Open surface in CAD raster");
        for(let j=0;j<c.length;j+=2) for(let i=Math.ceil(c[j]-.500001);i<c[j+1]-.500001;i++) grid[key+nx*i]=1;
      }
    }
    const corners=Array.from({length:8},(_,a)=>bit(a,0)+nx*bit(a,1)+plane*bit(a,2));
    const cells=[],nodes=[0],offsets=new Int32Array(27);
    for(let i=0;i<27;i++)offsets[i]=i%3-1+nx*(Math.floor(i/3)%3-1)+plane*(Math.floor(i/9)-1);
    for(let k=0;k<size;k++)if(grid[k]){
      cells.push(k);
      for(let a=0;a<8;a++)masks[k+corners[a]]|=1<<a;
    }
    for(let k=0;k<size;k++)if(masks[k]){id[k]=nodes.length;nodes.push(k);}
    const N=nodes.length, info=new Uint32Array(2*N), inv=new Float64Array(4*N), F=new Float64Array(4*N);
    const close=(a,b)=>Math.abs(a-b)<.51*h;
    let fixed=0,loaded=0;
    for(let i=1;i<N;i++){
      const k=nodes[i],x=X(k),y=Y(k),z=Z(k);
      let fix=false,load=false;
      if(bar){fix=close(z,0);load=close(z,60);}
      if(kind==="ram"){
        fix=close(y,62)&&Math.abs(Math.abs(x)-64)<=15&&Math.min(Math.abs(z-573),Math.abs(z-861))<=65.75;
        load=close(z,166)&&Math.hypot(x,y)<=72;
      }
      if(kind==="floor"){
        fix=close(Math.abs(y),65);
        load=close(z,-109)&&Math.hypot(x,y)<100;
      }
      if(kind==="backer"){
        fix=close(y,124);
        load=close(y,90)&&Math.min(Math.abs(z-573),Math.abs(z-861))<=65.75;
      }
      const mask=masks[k];
      info[2*i]=k;info[2*i+1]=mask;
      if(fix) fixed++;
      for(let j=0;j<3;j++){
        // Lateral symmetry planes admit Poisson contraction in the bar check.
        const blocked=bar ? [close(x,0),close(y,0),fix][j] : fix;
        if(!blocked)inv[4*i+j]=1/K[(mask*27+13)*12+5*j];
      }
      if(load && !fix) {
        const weight=bar?(close(x,0)||close(x,20)?.5:1)*(close(y,0)||close(y,20)?.5:1):1;
        F[4*i+(bar?2:axis)]=weight;loaded+=weight;
      }
    }
    if(!fixed||!loaded)throw Error("Empty fixture or load patch");
    for(let j=0;j<F.length;j++)F[j]/=loaded;
    return {N,id,info,grid,cells:Uint32Array.from(cells),h,kind,axis,offsets,corners,inv,F,origin,nx,ny,nz,X,Y,Z};
  }

  function multiply(m,p,out) {
    const {N,info,id,offsets,inv}=m;
    for(let i=1;i<N;i++) {
      const k=info[2*i],start=info[2*i+1]*324;
      let x=0,y=0,z=0;
      for(let j=0;j<27;j++){
        const t=4*id[k+offsets[j]];
        if(!t)continue;
        const l=start+j*12,a=p[t],b=p[t+1],c=p[t+2];
        x+=K[l]*a+K[l+1]*b+K[l+2]*c;
        y+=K[l+4]*a+K[l+5]*b+K[l+6]*c;
        z+=K[l+8]*a+K[l+9]*b+K[l+10]*c;
      }
      const q=4*i;
      out[q]=inv[q]?x:0;out[q+1]=inv[q+1]?y:0;out[q+2]=inv[q+2]?z:0;
    }
  }
  function dot(a,b){let v=0;for(let i=0;i<a.length;i++)v+=a[i]*b[i];return v;}
  function residual(m,x) {
    const r=new Float64Array(x.length);
    multiply(m,x,r);
    for(let i=0;i<r.length;i++)r[i]=m.F[i]-r[i];
    return {r,norm:Math.sqrt(dot(r,r)/dot(m.F,m.F))};
  }
  function cpu(m,progress=()=>{},tol=.001,limit=5000) {
    const {F,inv}=m,n=F.length,x=new Float64Array(n),r=F.slice(),p=new Float64Array(n),a=new Float64Array(n);
    for(let i=0;i<n;i++)p[i]=r[i]*inv[i];
    let rho=dot(p,r),base=dot(r,r),it=0;
    while(it<limit){
      multiply(m,p,a);
      const alpha=rho/dot(p,a);
      if(!(alpha>0&&Number.isFinite(alpha)))throw Error("Singular fixture");
      let rr=0,next=0;
      for(let i=0;i<n;i++){
        x[i]+=alpha*p[i];r[i]-=alpha*a[i];rr+=r[i]*r[i];next+=r[i]*r[i]*inv[i];
      }
      const err=Math.sqrt(rr/base);
      if(++it%25===0)progress(it,err);
      if(err<tol)break;
      for(let i=0;i<n;i++)p[i]=inv[i]*r[i]+next/rho*p[i];
      rho=next;
    }
    return {x,it,norm:residual(m,x).norm,backend:"CPU"};
  }

  // Cell-centre small-strain tensor, von Mises equivalent in MPa per newton.
  function field(m,answer){
    const {x,norm,it,backend}=answer,{h,inv,id,corners,cells,F}=m;
    if(!(norm<=.00105))throw Error("No convergence. Relative residual "+norm.toExponential(2));
    const flex=dot(F,x)*1000/(E*h);
    if(!Number.isFinite(flex)||flex<=0)throw Error("Invalid compliance");
    const stress=new Float32Array(cells.length),g=new Float64Array(9);
    let peak=0;
    for(let i=0;i<cells.length;i++){
      g.fill(0);
      for(let a=0;a<8;a++){
        const t=4*id[cells[i]+corners[a]];
        for(let j=0;j<3;j++)for(let l=0;l<3;l++)g[3*j+l]+=x[t+j]*(bit(a,l)?1:-1);
      }
      const vm=mu/(4*h*h)*Math.sqrt(2*((g[0]-g[4])**2+(g[4]-g[8])**2+(g[8]-g[0])**2)
                            +3*((g[1]+g[3])**2+(g[2]+g[6])**2+(g[5]+g[7])**2));
      stress[i]=vm;peak=Math.max(peak,vm);
    }
    return {stress,peak,flex,norm,it,backend};
  }
  return {mesh,cpu,field,residual,multiply,dot,K,E,nu};
})();
if(typeof module!=="undefined")module.exports=Voxel;
