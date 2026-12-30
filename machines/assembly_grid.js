// SPDX-License-Identifier: MIT OR Apache-2.0
"use strict";
// Project an unstructured linear tetrahedral solution onto cube centres.
// Rendering samples never create new contacts or change the mechanical solve.
const AssemblyGrid=(()=>{
  function raster(mesh,h,focus=""){
    const {xyz,tets,tags}=mesh;
    const start=[],end=[],inverse=new Float64Array(9*tags.length);
    const selected=focus?mesh.names.indexOf(focus):-1;
    if(![2,2.5,5,10,15].includes(h)||h<5&&selected<0)throw Error("Select a part for 2 or 2.5 mm detail");
    const ids=new Set(),cells=[],weights=[],elements=[];
    for(let i=0;i<tags.length;i++){
      if(focus&&tags[i]!==selected)continue;
      const a=tets[4*i]*3,b=tets[4*i+1]*3,c=tets[4*i+2]*3,d=tets[4*i+3]*3;
      const x=xyz[a],y=xyz[a+1],z=xyz[a+2];
      const u=xyz[b]-x,v=xyz[b+1]-y,w=xyz[b+2]-z;
      const l=xyz[c]-x,m=xyz[c+1]-y,n=xyz[c+2]-z;
      const p=xyz[d]-x,q=xyz[d+1]-y,r=xyz[d+2]-z;
      const det=u*(m*r-n*q)+v*(n*p-l*r)+w*(l*q-m*p);
      if(Math.abs(det)<1e-9)throw Error("Degenerate element");
      const t=9*i;
      inverse[t]=(m*r-n*q)/det;inverse[t+1]=(n*p-l*r)/det;inverse[t+2]=(l*q-m*p)/det;
      inverse[t+3]=(q*w-r*v)/det;inverse[t+4]=(r*u-p*w)/det;inverse[t+5]=(p*v-q*u)/det;
      inverse[t+6]=(v*n-w*m)/det;inverse[t+7]=(w*l-u*n)/det;inverse[t+8]=(u*m-v*l)/det;
      for(let j=0;j<3;j++){
        start[j]=Math.ceil(Math.min(xyz[a+j],xyz[b+j],xyz[c+j],xyz[d+j])/h-.5);
        end[j]=Math.floor(Math.max(xyz[a+j],xyz[b+j],xyz[c+j],xyz[d+j])/h-.5);
      }
      for(let k=start[2];k<=end[2];k++)for(let j=start[1];j<=end[1];j++)for(let s=start[0];s<=end[0];s++){
        const X=(s+.5)*h,Y=(j+.5)*h,Z=(k+.5)*h,dx=X-x,dy=Y-y,dz=Z-z;
        const B=inverse[t]*dx+inverse[t+1]*dy+inverse[t+2]*dz;
        if(B< -1e-7||B>1.0000001)continue;
        const C=inverse[t+3]*dx+inverse[t+4]*dy+inverse[t+5]*dz;
        if(C< -1e-7||B+C>1.0000001)continue;
        const D=inverse[t+6]*dx+inverse[t+7]*dy+inverse[t+8]*dz;
        if(D< -1e-7||B+C+D>1.0000001)continue;
        const key=s+2048*(j+2048*k);
        if(ids.has(key))continue;
        if(elements.length>=1500000)throw Error("Over 1.5 million display samples. Isolate a smaller part or increase the pitch.");
        ids.add(key);cells.push(X,Y,Z);elements.push(i);weights.push(1-B-C-D,B,C,D);
      }
    }
    if(!elements.length)throw Error("No samples. Choose a finer display pitch.");
    return {inverse,h,cells:Float32Array.from(cells),weights:Float32Array.from(weights),elements:Uint32Array.from(elements)};
  }
  // Linear elastic von Mises stress for isotropic solids. Ignore equivalent
  // bearing/drive layers. Isotropic initial strain drops out of the deviator.
  function project(mesh,grid,displacement){
    const {tets,tags,names}=mesh,{elements,inverse,weights}=grid;
    const stress=new Float32Array(tags.length).fill(-1),values=new Float32Array(elements.length*8);
    const g=new Float64Array(9);
    for(let k=0;k<elements.length;k++){
      const i=elements[k],a=tets[i*4]*8;
      for(let c=0;c<4;c++){
        const n=tets[i*4+c]*8,w=weights[k*4+c];
        for(let j=0;j<7;j++)values[8*k+j]+=w*displacement[n+j];
      }
      if(stress[i]<0){
        const name=names[tags[i]];
        const mu=/slides|bearing|journals|Spindle joint/.test(name)?0:
          name==="lower"||name==="upper"?42500/2.44:name==="zmotor"?70000/2.6:210000/2.6;
        // Largest instantaneous von Mises over one complex response cycle.
        const vm=[];
        for(const part of [0,4]){
          g.fill(0);
          for(let c=1;c<4;c++)for(let j=0;j<3;j++){
            const diff=displacement[8*tets[4*i+c]+j+part]-displacement[a+j+part];
            for(let l=0;l<3;l++)g[3*j+l]+=diff*inverse[i*9+3*(c-1)+l];
          }
          vm.push([Math.SQRT2*(g[0]-g[4]),Math.SQRT2*(g[4]-g[8]),Math.SQRT2*(g[8]-g[0]),
                   Math.sqrt(3)*(g[1]+g[3]),Math.sqrt(3)*(g[2]+g[6]),Math.sqrt(3)*(g[5]+g[7])]);
        }
        let A=0,B=0,C=0;
        for(let j=0;j<6;j++){A+=vm[0][j]**2;B+=vm[1][j]**2;C+=vm[0][j]*vm[1][j];}
        stress[i]=mu*Math.sqrt((A+B+Math.hypot(A-B,2*C))/2);
      }
      values[8*k+3]=stress[i];
      let rr=0,ii=0,ri=0;
      for(let j=0;j<3;j++){
        const r=values[8*k+j],b=values[8*k+4+j];
        rr+=r*r; ii+=b*b;ri+=r*b;
      }
      values[8*k+7]=1000*Math.sqrt((rr+ii+Math.hypot(rr-ii,2*ri))/2);
    }
    return values;
  }
  return {raster,project};
})();
if(typeof module!=="undefined")module.exports=AssemblyGrid;
