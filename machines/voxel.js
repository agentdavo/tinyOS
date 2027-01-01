// SPDX-License-Identifier: MIT OR Apache-2.0
// Linear local fixtures, mm / N / MPa. One displacement vector per shared node.
// Full integration Q1 hexahedra. Store a 27-neighbour stencil per incident-cell mask.
"use strict";
const Voxel = (() => {
  const E=210000, nu=.30;
  const bit=(a,i)=>(a>>i)&1;
  function coefficients(poisson=nu) {
    const mu=.5/(1+poisson), lambda=2*mu*poisson/(1-2*poisson);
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
  const Materials=typeof module!=="undefined"?require("./voxel_materials.js"):VoxelMaterials;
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
  function mesh(kind,h,parts,axis=0,options={}) {
    const coupon=kind==="coupon", thermal=!!options.thermal;
    const materials=[null,options.steel||Materials.steel,options.fill||null];
    const fill=materials[2], steel=materials[1];
    for(const mat of materials.filter(Boolean))Materials.validate(mat);
    if(thermal && ![options.force,steel.delta,fill?.delta??0].every(Number.isFinite))throw Error("Invalid thermal load");
    if(![2,2.5,5].includes(h)||![0,1].includes(axis)) throw Error("Unknown pitch or axis");
    const ram=kind.startsWith("ram"),bed=kind.startsWith("bed"), local=kind.endsWith("-bay");
    if(bed && !local && h!==5)throw Error("Use the seat bay for a 2 or 2.5 mm grid");
    const fork=kind==="bed-fork"||kind==="bed-fork-bay";
    if(fork&&(!parts?.feet||parts.feet.length!==6||!parts.cavities))throw Error("Missing integrated bed geometry");
    // Bed exports retain cavities and use hundredths of a millimetre.
    const bar=kind==="bar", shapes=kind==="web"||kind==="carrier"?parts.shapes:bar||coupon?[]:bed||kind.startsWith("ram-")?[{p:parts.base.p.map(v=>v/10),t:parts.base.t}]:select(parts,kind);
    const lo=bar||coupon?[0,0,0]:[Infinity,Infinity,Infinity], hi=coupon?[60,60,200]:bar?[20,20,60]:lo.map(()=>-Infinity);
    for(const s of shapes) s.p.forEach((p,i)=>{
      const j=i%3; lo[j]=Math.min(lo[j],p/10); hi[j]=Math.max(hi[j],p/10);
    });
    if(bed) {
      lo[2]=-600; hi[2]=170;
      if(local){lo.splice(0,3,240,-150,-300); hi.splice(0,3,390,120,-90);}
    }
    const [nx,ny,nz]=hi.map((x,j)=>Math.round((x-lo[j])/h)+(kind==='carrier'?6:4));
    const plane=nx*ny, size=plane*nz;
    if(!Number.isFinite(size)||size>12000000) throw Error("Missing geometry or grid too large");
    const grid=new Uint8Array(size), id=new Uint32Array(size), masks=new Uint8Array(size);
    const origin=lo.map((v,j)=>(v+hi[j]-([nx,ny,nz][j])*h)/2);
    // Keep the support plane, flange plane and screw height on the same
    // grid as the carrier envelope changes. Leave two guard cells per end.
    if(kind==="carrier") [322,231,378].forEach((v,j)=>{
      origin[j]=v-Math.round((v-origin[j])/h)*h;
    });
    if(bed) origin[2]=lo[2]-2*h;
    const X=k=>origin[0]+k%nx*h, Y=k=>origin[1]+(Math.floor(k/nx)%ny)*h, Z=k=>origin[2]+Math.floor(k/plane)*h;
    if(bar) for(let z=2;z<nz-2;z++) for(let y=2;y<ny-2;y++) for(let x=2;x<nx-2;x++) grid[x+nx*y+plane*z]=1;
    const solids=fill&&fork?[...shapes,...parts.cavities.map(s=>({p:s.p.map(v=>v/10),t:s.t,fill:true}))]:shapes;
    for(const s of solids) {
      const p=s.p.map((v,i)=>(v/10-origin[i%3])/h), cols=new Map();
      for(let k=0;k<s.t.length;k+=3) {
        const a=3*s.t[k],b=3*s.t[k+1],c=3*s.t[k+2],x=p[a],z=p[a+2];
        const u=p[b]-x,v=p[b+2]-z,w=p[c]-x,r=p[c+2]-z,det=u*r-v*w;
        if(Math.abs(det)<1e-10) continue;
        const xx=Math.max(x,x+u,x+w),zz=Math.max(z,z+v,z+r);
        // A tiny consistent offset keeps rays off shared triangle edges.
        for(let i=Math.floor(Math.min(x,x+u,x+w));i<xx;i++)
          for(let l=Math.floor(Math.min(z,z+v,z+r));l<zz;l++) {
            if (i<2 || i>=nx-2 || l<2 || l>=nz-2) continue;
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
        for(let j=0;j<c.length;j+=2) for(let i=Math.ceil(c[j]-.500001);i<c[j+1]-.500001;i++) if(i>=2 && i<ny-2){
          const index=key+nx*i;
          if(!grid[index])grid[index]=s.fill?2:1;
        }
      }
    }
    if(local) for(let k=0;k<size;k++) {
      const x=X(k)+h/2;
      if(x<244 || x>=388)grid[k]=0;
    }
    // One symmetric quarter of a 120 square section. Both steel skins
    // are 15 mm thick. The quarter has two symmetry planes and a free end.
    if(coupon)for(let k=0;k<size;k++){
      const x=X(k),y=Y(k),z=Z(k);
      if(x>=0&&x<60&&y>=0&&y<60&&z>=0&&z<200)grid[k]=x>=45||y>=45?1:fill?2:0;
    }
    const [start,end]={all:[92,685],front:[142,391],rear:[403,602],both:[142,602]}[options.pocket||"all"];
    if(fill && bed && !local && !fork)for(let k=0;k<size;k++){
      const x=Math.abs(X(k)+h/2),y=Y(k)+h/2,z=Z(k)+h/2;
      if(!grid[k]&&x>=246&&x<373&&y>=start&&y<end&&z>=-580&&z< -120)grid[k]=2;
    }
    const phase=new Uint8Array(size);
    const patches=[[],[],[],[]];
    const corners=Array.from({length:8},(_,a)=>bit(a,0)+nx*bit(a,1)+plane*bit(a,2));
    const cells=[],nodes=[0],offsets=new Int32Array(27);
    for(let i=0;i<27;i++)offsets[i]=i%3-1+nx*(Math.floor(i/3)%3-1)+plane*(Math.floor(i/9)-1);
    for(let k=0;k<size;k++)if(grid[k]){
      cells.push(k);
      for(let a=0;a<8;a++){
        masks[k+corners[a]]|=1<<a;
        if(grid[k]===2)phase[k+corners[a]]|=1<<a;
      }
    }
    for(let k=0;k<size;k++)if(masks[k]){id[k]=nodes.length;nodes.push(k);}
    const N=nodes.length, info=new Uint32Array(2*N), inv=new Float64Array(4*N), F=new Float64Array(4*N);
    // Assign a compact row index to every distinct pair of incident steel
    // and fill masks. CPU and WGSL gather the same assembled 27-point rows.
    const table=new Map(),rows=[];
    const baseK=steel.nu===nu?K:coefficients(steel.nu);
    const fillK=fill?coefficients(fill.nu):null;
    // Same scalar spring in X, Y and Z. Integrate nodal tributary area
    // within each foot disk. Voids in the steel carry no reaction.
    const close=(a,b)=>Math.abs(a-b)<.51*h;
    const spring=new Uint8Array(size);
    if(fork&&!local){
      const counts=parts.feet.map(()=>0);
      for(const k of cells){
        if(grid[k]!==1||!close(Z(k),-600))continue;
        const foot=parts.feet.findIndex(([x,y])=>Math.hypot(X(k)+h/2-x,Y(k)+h/2-y)<=45);
        if(foot<0)continue;
        for(let j=0;j<4;j++)spring[k+corners[j]]++;
        counts[foot]++;
      }
      if(counts.some(n=>!n))throw Error("Missing foot bearing area");
    }
    function row(k){
      const b=phase[k],a=masks[k]^b,key=a+256*b+65536*spring[k];
      if(table.has(key))return table.get(key);
      const i=rows.length,r=new Float64Array(324);
      for(let j=0;j<324;j++)r[j]=baseK[324*a+j]*(steel.E/E)+(b?fillK[324*b+j]*(fill.E/E):0);
      if(spring[k]){
        const gain=parts.footRate*1000*h*h*spring[k]/(4*Math.PI*45**2*E*h);
        for(let j=0;j<3;j++)r[13*12+5*j]+=gain;
      }
      rows.push(r);table.set(key,i);return i;
    }
    let fixed=0,loaded=0;
    for(let i=1;i<N;i++){
      const k=nodes[i],x=X(k),y=Y(k),z=Z(k);
      let fix=false,load=false;
      if(bar||coupon){fix=close(z,0);load=close(z,coupon?200:60);}
      if(ram){
        fix=close(y,62)&&Math.abs(Math.abs(x)-64)<=15&&Math.min(Math.abs(z-573),Math.abs(z-861))<=65.75;
        load=close(z,lo[2])&&Math.hypot(x,y)<=72;
      }
      if(kind==="carrier"){
        // Clamp only the cheek-side patches around the four side screws.
        fix=close(x,322)&&options.bolts.some(([b,c])=>Math.hypot(y-b,z-c)<=options.radius);
      }
      if(kind==="web"){
        // Local stepped web. Clamp rear seam, push at the upper seat.
        fix=close(y,426);
        load=options.lower ? close(y,235)&&z>=448&&z<=477 : close(y,305)&&z>=615&&z<=642;
      }
      if(kind==="floor"){
        fix=close(Math.abs(y),65);
        load=close(z,-109)&&Math.hypot(x,y)<100;
      }
      if(kind==="backer"){
        fix=close(y,124);
        load=close(y,90)&&Math.min(Math.abs(z-573),Math.abs(z-861))<=65.75;
      }
      if(bed){
        fix=local ? close(z,-300)||close(y,-150)||close(y,120) :
          !fork&&close(z,-600)&&[-285,185,655].some(t=>Math.hypot(Math.abs(x)-315,y-t)<=45);
        if(close(z,-90)&&Math.abs(Math.abs(x-337.5)-28.5)<=13 && Math.abs(Math.abs(y)-49)<=13)
          patches[(x>337.5?2:0)+(y>0?1:0)].push(i);
      }
      const mask=row(k);
      info[2*i]=k;info[2*i+1]=mask;
      if(fix) fixed++;
      for(let j=0;j<3;j++){
        // Lateral symmetry planes admit Poisson contraction in the bar check.
        const blocked=bar||coupon ? [close(x,0),close(y,0),fix][j] : fix;
        if(!blocked)inv[4*i+j]=1/rows[mask][13*12+5*j];
      }
      if(load && !fix) {
        const weight=coupon?Array.from({length:4},(_,j)=>(masks[k]>>(j+4))&1).reduce((a,b)=>a+b,0):
          bar?(close(x,0)||close(x,20)?.5:1)*(close(y,0)||close(y,20)?.5:1):1;
        F[4*i+(bar||coupon?2:axis)]=weight;loaded+=weight;
      }
    }
    if(kind==="carrier"){
      // Integrate on exposed +Y facets of the clipped flange. Keep the
      // resultant through the screw axis even with asymmetric raster holes.
      const area=[];
      let sx=0,sz=0;
      for(const k of cells){
        if(!close(Y(k)+h,231)||grid[k+nx])continue;
        const x=X(k)+h/2-373,z=Z(k)+h/2-378,r=Math.hypot(x,z);
        if(Math.abs(x)>31||r>40||r<25.2)continue;
        area.push([k,x,z]);sx+=x;sz+=z;
      }
      const mx=sx/area.length,mz=sz/area.length;
      let xx=0,xz=0,zz=0;
      for(const [,x,z] of area){
        xx+=(x-mx)**2;xz+=(x-mx)*(z-mz);zz+=(z-mz)**2;
      }
      const det=xx*zz-xz*xz;
      if(!(det>0))throw Error("Missing carrier contact");
      const ax=(xz*sz-zz*sx)/det,az=(xz*sx-xx*sz)/det;
      for(const [k,x,z] of area){
        const w=(1+ax*(x-mx)+az*(z-mz))/4;
        if(!(w>0))throw Error("Invalid carrier pressure");
        for(const a of [2,3,6,7]){
          const t=4*id[k+corners[a]]+axis;
          if(!inv[t])throw Error("Flange overlaps fixed patch");
          F[t]+=w;loaded+=w;
        }
      }
    }
    if(bed){
      for(const patch of patches){
        if(!patch.length) throw Error('Missing A seat');
        for(const i of patch){F[4*i+axis]=.25/patch.length;}
      }
      // Equal shear per stud patch. Superimpose a vertical couple to
      // transfer the force from the cutting plane, 210 mm above the seat.
      const at=i=>axis?Y(nodes[i]):X(nodes[i]);
      const centre=patches.flat().reduce((a,i)=>a+F[4*i+axis]*at(i),0);
      const moment=patches.flat().reduce((a,i)=>a+F[4*i+axis]*(at(i)-centre)**2,0);
      for(const i of patches.flat())F[4*i+2]=-210*(at(i)-centre)*F[4*i+axis]/moment;
      loaded=1;
    }
    if((!fixed&&!spring.some(Boolean))||!loaded)throw Error("Empty fixture or load patch");
    for(let j=0;j<F.length;j++)F[j]/=loaded;
    const kernel=new Float64Array(rows.length*324);
    rows.forEach((r,i)=>kernel.set(r,i*324));
    const probe=thermal?F.slice():F;
    if(thermal) {
      for(let i=0;i<F.length;i++)F[i]*=options.force;
      // Equivalent nodal forces from isotropic initial strain. At each
      // corner the signed integral of the shape gradient is h²/4.
      for(const k of cells){
        const mat=materials[grid[k]];
        const q=mat.E*mat.alpha*1e-6*mat.delta*h*h/(4*(1-2*mat.nu));
        for(let a=0;a<8;a++){
          const t=4*id[k+corners[a]];
          for(let j=0;j<3;j++)if(inv[t+j])F[t+j]+=bit(a,j)?q:-q;
        }
      }
      if(!dot(F,F))throw Error("Apply a temperature change or force.");
    }
    const dofs=inv.reduce((n,q)=>n+Number(q>0),0);
    return {materials,kernel,probe,spring,dofs,thermal,N,id,info,grid,cells:Uint32Array.from(cells),h,kind,axis,offsets,corners,inv,F,origin,nx,ny,nz,X,Y,Z};
  }

  function multiply(m,p,out) {
    const {N,info,id,offsets,inv,kernel:K}=m;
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
  function cpu(m,progress=()=>{},tol=m.thermal?1e-6:1e-5,limit=m.kind==='bed-fork'?16000:5000) {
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
    return {x,it,tol,norm:residual(m,x).norm,backend:"CPU"};
  }

  // Cell-centre small-strain tensor, von Mises equivalent in MPa per newton.
  function field(m,answer){
    const {x,norm,it,backend}=answer,{h,inv,id,corners,cells,F}=m;
    // Explicit coarse CPU studies can request a looser tolerance up to 0.1%.
    const tolerance=m.thermal?1e-6:Math.min(.001,Math.max(answer.tol||0,1e-5));
    if(!(norm<=1.05*tolerance))throw Error("No convergence. Relative residual "+norm.toExponential(2));
    const flex=dot(m.probe,x)*1000/(E*h);
    if(!Number.isFinite(flex)||(!m.thermal&&flex<=0))throw Error("Invalid compliance");
    const stress=new Float32Array(cells.length),g=new Float64Array(9);
    const cross=new Float64Array(12);
    // Energy of a displacement gradient (columns x,y,z) in physical units.
    function density(G,L,a,b,c,d,e,f,g,h,i){
      return G*(a*a+e*e+i*i+.5*((b+d)**2+(c+g)**2+(f+h)**2))+.5*L*(a+e+i)**2;
    }
    let peak=0,mass=0,energy=0,loss=0,maxMotion=0;
    // Axial vector of the skew displacement gradient, in microradians.
    const rotation=new Float32Array(3*cells.length);
    const motion=new Float32Array(cells.length),specific=new Float32Array(cells.length);
    for(let i=0;i<cells.length;i++){
      const mat=m.materials[m.grid[cells[i]]];
      const mu=mat.E/E*.5/(1+mat.nu);
      mass+=mat.rho*h**3*1e-9;
      let dx=0,dy=0,dz=0;
      g.fill(0);cross.fill(0);
      for(let a=0;a<8;a++){
        const t=4*id[cells[i]+corners[a]];
        dx+=x[t];dy+=x[t+1];dz+=x[t+2];
        const sx=2*bit(a,0)-1,sy=2*bit(a,1)-1,sz=2*bit(a,2)-1;
        for(let j=0;j<3;j++){
          const value=x[t+j];
          g[3*j]+=value*sx;g[3*j+1]+=value*sy;g[3*j+2]+=value*sz;
          cross[j]+=value*sx*sy;cross[j+3]+=value*sx*sz;
          cross[j+6]+=value*sy*sz;cross[j+9]+=value*sx*sy*sz;
        }
      }
      const spin=1e6/(8*E*h*h);
      rotation[i*3]=spin*(g[7]-g[5]);
      rotation[i*3+1]=spin*(g[2]-g[6]);
      rotation[i*3+2]=spin*(g[3]-g[1]);
      const vm=mu/(4*h*h)*Math.sqrt(2*((g[0]-g[4])**2+(g[4]-g[8])**2+(g[8]-g[0])**2)
                            +3*((g[1]+g[3])**2+(g[2]+g[6])**2+(g[5]+g[7])**2));
      motion[i]=Math.hypot(dx,dy,dz)*1000/(8*E*h);
      maxMotion=Math.max(maxMotion,motion[i]);
      const tr=(g[0]+g[4]+g[8])/(4*E*h*h)-(m.thermal?3*mat.alpha*1e-6*mat.delta:0);
      // Exact mean strain energy for a trilinear cube. The gradient has
      // constant, linear and bilinear terms in [-1,1]^3. These are orthogonal
      // with mean squares 1, 1/3 and 1/9. Only the constant term sees the
      // uniform cell thermal strain. Cell-centre stress alone misses bending.
      const G=mu*E,L=2*G*mat.nu/(1-2*mat.nu),q=cross;
      const linear=density(G,L,0,q[0],q[3],0,q[1],q[4],0,q[2],q[5])+
        density(G,L,q[0],0,q[6],q[1],0,q[7],q[2],0,q[8])+
        density(G,L,q[3],q[6],0,q[4],q[7],0,q[5],q[8],0);
      const bilinear=(2*G+.5*L)*(q[9]**2+q[10]**2+q[11]**2);
      const w=vm**2*(1+mat.nu)/(3*mat.E)+mat.E*tr**2/(6*(1-2*mat.nu))+
        (linear/3+bilinear/9)/(4*E*h*h)**2;
      // MPa to J/m³, then divide by density in kg/m³.
      specific[i]=1e6*w/mat.rho;
      energy+=w;loss+=w*mat.zeta;
      stress[i]=vm;peak=Math.max(peak,vm);
    }
    return {stress,rotation,specific,energyNmm:energy*h**3,peak,flex,norm,it,backend,motion,maxMotion,mass,thermal:m.thermal,
            damping:energy>0?loss/energy:0};
  }
  return {mesh,cpu,field,residual,multiply,dot,K,E,nu};
})();
if(typeof module!=="undefined")module.exports=Voxel;
