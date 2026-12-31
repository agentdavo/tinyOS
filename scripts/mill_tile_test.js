// SPDX-License-Identifier: MIT OR Apache-2.0
// Run from project root. Use CHROME to override the local executable.
const http=require('node:http'),fs=require('node:fs'),cp=require('node:child_process'),path=require('node:path');
const caseName=process.argv[2]||'mounted';
if(!['mounted','open','free'].includes(caseName))throw Error('case');
const stem='build/v2_'+caseName;
const count=fs.statSync(stem+'.tiles').size/288;
const file=fs.readFileSync(stem+'.rhs');
let ranges=[],pos=0;
for(let n=0;n<count;n++){
  if(n%4096===0)ranges.push(pos);
  pos+=8+40*file.readUInt32LE(pos);
}
if(file.length!==pos)throw Error("Incomplete input");
ranges.push(pos);
const script=fs.readFileSync('scripts/mill_tile_gpu.js','utf8');
const html=`<script>${script}
(async()=>{
 try{
 const ad=await navigator.gpu.requestAdapter({powerPreference:'high-performance'});
 const d=await ad.requestDevice();
 d.onuncapturederror=e=>fetch('/error',{method:'POST',body:e.error.message});
 const start=performance.now();
 const solve=await millTiles(d,await (await fetch('/kernel')).arrayBuffer());
 let runtime=0;
 for(let i=0;i<${ranges.length-1};i++){
   const bytes=await (await fetch('/packet/'+i)).arrayBuffer();
   const t=performance.now(),result=await solve(bytes);
   runtime+=performance.now()-t;
   await fetch('/write/'+i,{method:'POST',body:result});
 }
 await fetch('/done',{method:'POST',body:JSON.stringify([ad.info.vendor,ad.info.architecture,runtime,performance.now()-start])});
 }catch(e){fetch('/error',{method:'POST',body:String(e)})}
})();
</script>`;
let child,timeout,received=0;
const server=http.createServer((req,res)=>{
  const [_,key,i]=req.url.split('/');
  if(!key)return res.end(html);
  if(key==='kernel')return res.end(fs.readFileSync(stem+'.kernel'));
  if(key==='packet'&&ranges[+i+1])return res.end(file.subarray(ranges[i],ranges[+i+1]));
  if(req.method!=='POST')return res.writeHead(404).end();
  let bytes=[];
  req.on('data',b=>bytes.push(b));
  req.on('end',()=>{
    const val=Buffer.concat(bytes);res.end('ok');
    if(key==='write'&&+i===received&&val.length===48*Math.min(count-4096*received,4096)){
      fs.writeFileSync(stem+'.gpu',val,{flag:received?'a':'w'});received++;
    }else{
      console.log(key,received,val.toString().slice(0,500));
      process.exitCode=key==='done'&&received===ranges.length-1?0:1;
      child.kill();clearTimeout(timeout);server.close();
    }
  });
});
server.listen(0,'127.0.0.1',()=>{
  child=cp.spawn(process.env.CHROME||'C:/Program Files/Google/Chrome/Application/chrome.exe',
    ['--headless=new','--no-first-run','--disable-background-networking','--user-data-dir='+path.resolve('build/verifyTiles'+caseName),'http://127.0.0.1:'+server.address().port+'/'],{windowsHide:true,stdio:'ignore'});
  timeout=setTimeout(()=>{child.kill();server.close();process.exitCode=1},300000);
});
