#pragma once
#include <Arduino.h>

const char INDEX_HTML[] PROGMEM = R"rawliteral(
<!DOCTYPE html>
<html>
<head>
<meta charset="utf-8">
<title>BSMS 3D</title>
<meta name="viewport" content="width=device-width, initial-scale=1">
<style>
*{box-sizing:border-box;margin:0;padding:0}
body{font-family:'Courier New',monospace;background:#0a0a0a;color:#ccc;padding:10px}
h1{font-size:1rem;color:#888;letter-spacing:.15em;margin-bottom:6px}
.status{font-size:.76rem;color:#555;margin-bottom:8px;line-height:1.7;max-width:1000px}
.status span{color:#aaa}
.ok{color:#4f4!important}.bad{color:#f44!important}
#view{width:100%;max-width:1000px;height:62vh;min-height:320px;background:#0d0d0d;border:1px solid #222;border-radius:6px;display:block;touch-action:none}
.bar{display:flex;flex-wrap:wrap;gap:6px;margin:8px 0;align-items:center;max-width:1000px}
.bar label{font-size:.72rem;color:#666}
button,select,input{font-family:inherit;font-size:.78rem;background:#111;color:#bbb;border:1px solid #333;border-radius:4px;padding:5px 9px}
button{cursor:pointer}button:hover{border-color:#666;color:#fff}button.on{border-color:#4a8;color:#4f4}
details{max-width:1000px;border:1px solid #1a1a1a;border-radius:8px;padding:8px 10px;margin:8px 0;background:#0c0c0c}
summary{cursor:pointer;color:#777;font-size:.8rem;letter-spacing:.1em}
table{border-collapse:collapse;margin:8px 0}
td,th{padding:2px 4px;font-size:.72rem;color:#777;text-align:left}
input[type=number]{width:84px}
.hint{font-size:.7rem;color:#555;line-height:1.5;margin:4px 0}
.gwrap{display:flex;gap:10px;flex-wrap:wrap;margin-top:8px}
.gb{flex:1;min-width:260px}.gl{font-size:.7rem;color:#555;margin-bottom:3px}
.grid{display:grid;grid-template-columns:repeat(8,1fr);gap:2px}
.cell{min-height:20px;display:flex;align-items:center;justify-content:center;background:#111;border-radius:2px;font-size:.58rem}
</style>
</head>
<body>
<h1>BSMS // 3D SENSOR FUSION</h1>
<div class="status">
 WS <span id="wsS">connecting…</span> | node <span id="nodeS">—</span> | v <span id="vS">0</span> m/s | ω <span id="wS">0</span> rad/s |
 clearance <span id="cS">—</span> m | alarm <span id="lS">0</span> | I²C err <span id="eS">0</span> | map <span id="mS">0</span> pts
</div>
<canvas id="view"></canvas>
<div class="bar">
 <button id="bFrame">Frame: CHAIR</button>
 <button id="bMap" class="on">Map: ON</button>
 <button data-cam="persp">Persp</button><button data-cam="top">Top</button><button data-cam="side">Side</button>
 <button id="bClr">Clear trail+map</button>
 <button id="bZero">Zero path</button>
</div>
<p class="hint">Drag = orbit, scroll/pinch = zoom. CHAIR: chair fixed, world moves around it. WORLD: chair drives along the traced path and the map accumulates (IMU dead-reckoning, drifts over time).</p>

<details open><summary>SETTINGS (live)</summary>
 <div id="cfgBox"></div>
 <div class="bar">
  <button id="bSave">Save to flash</button>
  <button id="bInit">Re-init ToF</button>
  <button id="bReset">Factory reset</button>
 </div>
 <p class="hint">Long wire / I²C errors rising → lower I²C speed (100000 → 50000), then "Re-init ToF" if a sensor is missing. The node follows over ESP-NOW. If frames get sparse at low I²C speed, lower the ranging rate too.</p>
</details>

<details id="raw"><summary>RAW ZONES (mm)</summary><div class="gwrap" id="grids"></div></details>

<div class="bar">
 <button id="bCsv">Download CSV</button><button id="bCsvClr">Clear log</button><span id="rows" class="hint"></span>
</div>
<datalist id="i2cl"><option value="50000"><option value="100000"><option value="200000"><option value="400000"><option value="1000000"></datalist>

<script>
const $=id=>document.getElementById(id);
const clamp=(x,a,b)=>Math.max(a,Math.min(b,x));
const D2R=Math.PI/180, ZONE=45/8, MAXD=3500;
const LVL=['#4f4','#fd0','#f90','#f33'], SC=['#f55','#5f5','#59f','#fd0'];
const HC=Array.from({length:32},(_,i)=>`hsl(${240-240*i/31},85%,55%)`);

// ---------- state ----------
let CFG={}; const g=(k,d=0)=>CFG[k]!==undefined?CFG[k]:d;
const S={pose:{x:0,y:0,yaw:0,ok:false},v:0,w:0,lvl:0,clr:99,obs:[]};
const dirs=[0,1,2,3].map(()=>new Float32Array(192));
const pts =[0,1,2,3].map(()=>new Float32Array(192).fill(NaN));   // chair frame
const dist=[0,1,2,3].map(()=>new Int16Array(64).fill(-1));
const seen=[0,0,0,0];
let mode='chair', showMap=true, dirty=true;
const cam={az:Math.PI/2, el:.55, dist:6};
const trail=[]; const map=new Map(); const MAP_MAX=12000, VOX=.05;
let rows=[], t0=Date.now();

// ---------- geometry ----------
function rebuildDirs(){
  const cs=g('colS',-1), rs=g('rowS',1);
  for(let s=0;s<4;s++){
    const yw=g('m'+s+'yaw')*D2R, pt=g('m'+s+'pitch')*D2R;
    const cy=Math.cos(yw), sy=Math.sin(yw), cp=Math.cos(pt), sp=Math.sin(pt);
    for(let z=0;z<64;z++){
      const r=z>>3, c=z&7;
      const az=cs*(c-3.5)*ZONE*D2R, el=rs*(3.5-r)*ZONE*D2R;
      const lx=Math.cos(el)*Math.cos(az), ly=Math.cos(el)*Math.sin(az), lz=Math.sin(el);
      const px=lx*cp-lz*sp, pz=lx*sp+lz*cp;
      dirs[s][z*3]=px*cy-ly*sy; dirs[s][z*3+1]=px*sy+ly*cy; dirs[s][z*3+2]=pz;
    }
    if(seen[s]) updatePts(s);
  }
  dirty=true;
}
function updatePts(s){
  const d=dist[s], p=pts[s], dr=dirs[s];
  const ox=g('m'+s+'x'), oy=g('m'+s+'y'), oz=g('m'+s+'z');
  for(let z=0;z<64;z++){
    const m=d[z];
    if(m<0||m>MAXD){p[z*3]=NaN;continue;}
    const r=m/1000;
    p[z*3]=ox+dr[z*3]*r; p[z*3+1]=oy+dr[z*3+1]*r; p[z*3+2]=oz+dr[z*3+2]*r;
  }
}
function addToMap(s){
  if(!S.pose.ok||!showMap) return;
  const {x,y,yaw}=S.pose, c=Math.cos(yaw), sn=Math.sin(yaw), p=pts[s];
  for(let z=0;z<64;z++){
    if(isNaN(p[z*3])) continue;
    const a=p[z*3], b=p[z*3+1], h=p[z*3+2];
    const wx=x+a*c-b*sn, wy=y+a*sn+b*c;
    const key=((Math.round(wx/VOX)+8192)*16384+(Math.round(wy/VOX)+8192))*256+clamp(Math.round(h/VOX)+128,0,255);
    map.delete(key); map.set(key,[wx,wy,h]);
  }
  while(map.size>MAP_MAX) map.delete(map.keys().next().value);
}

// ---------- camera ----------
const view=$('view'), ctx=view.getContext('2d');
let W=0,H=0,F=800,T=[0,0,.3],cA=1,sA=0,cE=1,sE=0;
function resize(){
  const dpr=window.devicePixelRatio||1; W=view.clientWidth; H=view.clientHeight;
  view.width=W*dpr; view.height=H*dpr; ctx.setTransform(dpr,0,0,dpr,0,0); F=Math.min(W,H)*1.1; dirty=true;
}
function P(x,y,z){   // display frame -> screen [sx,sy,depth]
  x-=T[0]; y-=T[1]; z-=T[2];
  const x1=cA*x-sA*y, y1=sA*x+cA*y;
  const dep=y1*cE-z*sE+cam.dist;
  if(dep<.1) return null;
  const s=F/dep;
  return [W/2+x1*s, H/2-(y1*sE+z*cE)*s, dep];
}
function C(x,y,z){   // chair frame -> screen
  if(mode==='chair') return P(x,y,z);
  const {x:px,y:py,yaw}=S.pose, c=Math.cos(yaw), s=Math.sin(yaw);
  return P(px+x*c-y*s, py+x*s+y*c, z);
}
function Wd(x,y,z){  // world frame -> screen
  if(mode==='world') return P(x,y,z);
  const {x:px,y:py,yaw}=S.pose, c=Math.cos(yaw), s=Math.sin(yaw), dx=x-px, dy=y-py;
  return P(dx*c+dy*s, -dx*s+dy*c, z);
}
function pathOf(pr){
  ctx.beginPath(); let pen=false;
  for(const p of pr){ if(!p){pen=false;continue;} pen?ctx.lineTo(p[0],p[1]):ctx.moveTo(p[0],p[1]); pen=true; }
}
function colorForDistance(d){
  if(d<0) return 'rgb(20,20,20)';
  const t=clamp((d-100)/3400,0,1);
  return `rgb(${Math.round(255*(1-t))},${Math.round(220*(1-Math.abs(t-.45)))},${Math.round(255*t)})`;
}

// ---------- drawing ----------
function drawGrid(){
  ctx.lineWidth=1; ctx.strokeStyle='#1d1d1d';
  for(let r=1;r<=4;r++){
    const pr=[]; for(let i=0;i<=64;i++){const a=i/64*6.2832; pr.push(P(T[0]+r*Math.cos(a),T[1]+r*Math.sin(a),0));}
    pathOf(pr); ctx.stroke();
  }
}
function drawMap(){
  let last=-1;
  for(const q of map.values()){
    const p=Wd(q[0],q[1],q[2]); if(!p) continue;
    const i=clamp((q[2]/1.5*31)|0,0,31);
    if(i!==last){ctx.fillStyle=HC[i];last=i;}
    ctx.fillRect(p[0]-1.5,p[1]-1.5,3,3);
  }
}
function drawTrail(){
  if(trail.length<2) return;
  const from=Math.max(0,trail.length-3000), pr=[];
  for(let i=from;i<trail.length;i++) pr.push(Wd(trail[i][0],trail[i][1],.02));
  ctx.strokeStyle='#5af'; ctx.lineWidth=2; pathOf(pr); ctx.stroke();
}
function drawPath(){
  const vMin=g('vMin',.15), rMin=g('rMin',.6);
  const d=S.v<-vMin?-1:1, ve=Math.max(Math.abs(S.v),vMin);
  const k=clamp(S.w/ve,-1/rMin,1/rMin), L=clamp(ve*g('lookT',2),g('lookMin',1.5),g('lookMax',3));
  const half=g('chairW',.65)/2+g('margin',.05);
  const Lp=[],Rp=[],Cp=[];
  for(let s=0;s<=L+1e-6;s+=.1){
    const th=k*s; let px,py;
    if(Math.abs(k)<1e-3){px=s;py=0;} else {px=Math.sin(th)/k;py=(1-Math.cos(th))/k;}
    const X=px*d, Y=py*d, tx=Math.cos(th), ty=Math.sin(th);
    Cp.push(C(X,Y,.02)); Lp.push(C(X-ty*half,Y+tx*half,.02)); Rp.push(C(X+ty*half,Y-tx*half,.02));
  }
  const col=LVL[S.lvl];
  if(!Lp.includes(null)&&!Rp.includes(null)){
    ctx.beginPath(); Lp.forEach((p,i)=>i?ctx.lineTo(p[0],p[1]):ctx.moveTo(p[0],p[1]));
    for(let i=Rp.length-1;i>=0;i--) ctx.lineTo(Rp[i][0],Rp[i][1]);
    ctx.closePath(); ctx.globalAlpha=.2; ctx.fillStyle=col; ctx.fill(); ctx.globalAlpha=1;
  }
  ctx.strokeStyle=col; ctx.lineWidth=1.5;
  pathOf(Lp); ctx.stroke(); pathOf(Rp); ctx.stroke(); pathOf(Cp); ctx.stroke();
}
function drawSurfaces(now){
  const q=[];
  for(let s=0;s<4;s++){
    if(!seen[s]||now-seen[s]>1500) continue;
    const p=pts[s], d=dist[s], pr=new Array(64);
    for(let z=0;z<64;z++) pr[z]=isNaN(p[z*3])?null:C(p[z*3],p[z*3+1],p[z*3+2]);
    for(let gy=0;gy<7;gy++) for(let gx=0;gx<7;gx++){
      const a=gy*8+gx, b=a+1, c=a+9, e=a+8;
      const A=pr[a],B=pr[b],Cc=pr[c],E=pr[e];
      if(!A||!B||!Cc||!E) continue;
      const mx=Math.max(d[a],d[b],d[c],d[e]), mn=Math.min(d[a],d[b],d[c],d[e]);
      if(mx-mn>250) continue;                                   // depth jump -> no fake wall
      q.push({p:[A,B,Cc,E],dep:(A[2]+B[2]+Cc[2]+E[2])/4,col:colorForDistance((d[a]+d[b]+d[c]+d[e])/4)});
    }
    ctx.fillStyle=SC[s];
    for(const p2 of pr) if(p2) ctx.fillRect(p2[0]-1.5,p2[1]-1.5,3,3);
  }
  q.sort((a,b)=>b.dep-a.dep);
  ctx.globalAlpha=.75; ctx.lineWidth=1; ctx.strokeStyle='rgba(255,255,255,.12)';
  for(const f of q){
    ctx.beginPath(); ctx.moveTo(f.p[0][0],f.p[0][1]);
    for(let i=1;i<4;i++) ctx.lineTo(f.p[i][0],f.p[i][1]);
    ctx.closePath(); ctx.fillStyle=f.col; ctx.fill(); ctx.stroke();
  }
  ctx.globalAlpha=1;
}
function drawChair(){
  const hl=g('chairL',.9)/2, hw=g('chairW',.65)/2;
  ctx.lineWidth=1.5; ctx.strokeStyle='#999';
  pathOf([C(hl,hw,.01),C(hl,-hw,.01),C(-hl,-hw,.01),C(-hl,hw,.01),C(hl,hw,.01)]); ctx.stroke();
  ctx.strokeStyle='#fff'; pathOf([C(hl,0,.01),C(hl+.3,0,.01)]); ctx.stroke();
  ctx.font='11px monospace';
  for(let s=0;s<4;s++){
    const x=g('m'+s+'x'),y=g('m'+s+'y'),z=g('m'+s+'z'),yw=g('m'+s+'yaw')*D2R,pt=g('m'+s+'pitch')*D2R;
    const a=C(x,y,z), b=C(x+.25*Math.cos(pt)*Math.cos(yw),y+.25*Math.cos(pt)*Math.sin(yw),z+.25*Math.sin(pt));
    if(!a) continue;
    ctx.strokeStyle=ctx.fillStyle=SC[s];
    if(b){pathOf([a,b]);ctx.stroke();}
    ctx.beginPath();ctx.arc(a[0],a[1],4,0,7);ctx.fill();ctx.fillText('S'+s,a[0]+6,a[1]-6);
  }
  ctx.fillStyle='#f55';
  for(const o of S.obs){const p=C(o[0],o[1],.05); if(p){ctx.beginPath();ctx.arc(p[0],p[1],3,0,7);ctx.fill();}}
}
function render(){
  dirty=false;
  ctx.clearRect(0,0,W,H);
  T=mode==='chair'?[0,0,.3]:[S.pose.x,S.pose.y,.3];
  cA=Math.cos(cam.az); sA=Math.sin(cam.az); cE=Math.cos(cam.el); sE=Math.sin(cam.el);
  drawGrid();
  if(mode==='world'&&showMap) drawMap();
  drawTrail(); drawPath(); drawSurfaces(performance.now()); drawChair();
}

// ---------- data in ----------
function onFrame(buf){
  if(buf.byteLength!==130) return;
  const dv=new DataView(buf); if(dv.getUint8(0)!==1) return;
  const i=dv.getUint8(1); if(i>3) return;
  const d=dist[i]; for(let k=0;k<64;k++) d[k]=dv.getInt16(2+k*2,true);
  seen[i]=performance.now(); updatePts(i); addToMap(i); dirty=true;
  rows.push([Date.now()-t0,i,d.slice()]);
  if(rows.length>30000) rows.splice(0,5000);
}
let lastErr=0,lastErrT=0;
function onState(s){
  const p=S.pose; p.x=s.x;p.y=s.y;p.yaw=s.yaw;p.ok=true;
  S.v=s.v;S.w=s.w;S.lvl=s.lvl;S.clr=s.clr;S.obs=s.obs;
  const l=trail[trail.length-1];
  if(!l||Math.hypot(s.x-l[0],s.y-l[1])>.02){trail.push([s.x,s.y]); if(trail.length>6000) trail.splice(0,1000);}
  $('vS').textContent=s.v.toFixed(2); $('wS').textContent=s.w.toFixed(2);
  $('cS').textContent=s.clr>90?'—':s.clr.toFixed(2); $('lS').textContent=s.lvl;
  $('nodeS').textContent=s.node?'up':'LOST'; $('nodeS').className=s.node?'ok':'bad';
  $('mS').textContent=map.size;
  const now=performance.now(), rate=lastErrT?(s.err-lastErr)/((now-lastErrT)/1000):0;
  lastErr=s.err; lastErrT=now;
  $('eS').textContent=s.err+(rate>0.05?' (+'+rate.toFixed(1)+'/s → lower I²C speed)':'');
  $('eS').className=rate>0.05?'bad':'';
  $('rows').textContent=rows.length+' frames logged';
  dirty=true;
}
function onCfg(c){
  CFG=c;
  document.querySelectorAll('[data-k]').forEach(el=>{
    if(el!==document.activeElement&&c[el.dataset.k]!==undefined) el.value=c[el.dataset.k];
  });
  rebuildDirs();
}

// ---------- websocket ----------
let ws;
function setWs(t,c){$('wsS').textContent=t;$('wsS').className=c;}
function send(m){ if(ws&&ws.readyState===1) ws.send(m); }
function connect(){
  ws=new WebSocket('ws://'+location.hostname+':81/'); ws.binaryType='arraybuffer';
  ws.onopen=()=>setWs('connected','ok');
  ws.onclose=()=>{setWs('reconnecting…','');setTimeout(connect,1000);};
  ws.onerror=()=>setWs('error','bad');
  ws.onmessage=e=>{
    if(typeof e.data==='string'){ try{const d=JSON.parse(e.data); d.cfg?onCfg(d.cfg):onState(d);}catch(_){} }
    else onFrame(e.data);
  };
}
function setK(k,v){
  if(!isFinite(v)) return;
  CFG[k]=v; send('S,'+k+','+v);
  if(/^m\d|^colS|^rowS/.test(k)) rebuildDirs();
  dirty=true;
}

// ---------- settings UI ----------
function inp(k,step){
  const e=document.createElement('input'); e.type='number'; e.step=step; e.dataset.k=k;
  e.onchange=()=>setK(k,parseFloat(e.value)); return e;
}
function sel(k,opts){
  const e=document.createElement('select'); e.dataset.k=k;
  for(const [v,t] of opts){const o=document.createElement('option');o.value=v;o.textContent=t;e.appendChild(o);}
  e.onchange=()=>setK(k,parseFloat(e.value)); return e;
}
function lab(t,el){const l=document.createElement('label');l.textContent=t+' ';l.appendChild(el);return l;}
(function buildUI(){
  const box=$('cfgBox'), bar=document.createElement('div'); bar.className='bar';
  const i2c=inp('i2c','10000'); i2c.setAttribute('list','i2cl');
  bar.append(lab('I²C Hz',i2c),lab('Ranging Hz',inp('hz','1')),
    lab('Mirror L/R',sel('colS',[[-1,'col0 = left'],[1,'col0 = right']])),
    lab('Rows',sel('rowS',[[1,'row0 = top'],[-1,'row0 = bottom']])));
  box.appendChild(bar);
  const t=document.createElement('table');
  t.innerHTML='<tr><th>sensor</th><th>x m</th><th>y m</th><th>z m</th><th>yaw °</th><th>pitch °</th></tr>';
  for(let s=0;s<4;s++){
    const tr=t.insertRow(); tr.insertCell().textContent='S'+s+(s<2?' (main)':' (node)');
    tr.cells[0].style.color=SC[s];
    ['x','y','z','yaw','pitch'].forEach(f=>tr.insertCell().appendChild(inp('m'+s+f,f==='yaw'||f==='pitch'?'0.5':'0.01')));
  }
  box.appendChild(t);
  const det=document.createElement('details'); det.innerHTML='<summary>ADVANCED (IMU offset, chair, alarm)</summary>';
  const adv=document.createElement('div'); adv.className='bar';
  [['imuX','IMU x','0.01'],['imuY','IMU y','0.01'],['imuZ','IMU z','0.01'],['imuYaw','IMU yaw °','1'],
   ['chairW','chair W','0.01'],['chairL','chair L','0.01'],['margin','margin','0.01'],
   ['rowLo','row lo','1'],['rowHi','row hi','1'],['maxMm','max mm','50'],['startS','start s','0.05'],
   ['vMin','v min','0.01'],['rMin','r min','0.05'],['lookT','look t','0.1'],['lookMin','look min','0.1'],['lookMax','look max','0.1'],
   ['lvl3','lvl3 m','0.05'],['lvl2','lvl2 m','0.05'],['lvl1','lvl1 m','0.05']
  ].forEach(([k,l,st])=>adv.appendChild(lab(l,inp(k,st))));
  det.appendChild(adv); box.appendChild(det);

  const gr=$('grids');
  for(let s=0;s<4;s++){
    const b=document.createElement('div'); b.className='gb';
    b.innerHTML='<div class="gl" style="color:'+SC[s]+'">SENSOR '+s+'</div><div class="grid" id="grid'+s+'"></div>';
    gr.appendChild(b); const gd=b.querySelector('.grid');
    for(let i=0;i<64;i++){const c=document.createElement('div');c.className='cell';gd.appendChild(c);}
  }
})();
let lastGrid=0;
function updateGrids(){
  for(let s=0;s<4;s++){
    const cells=$('grid'+s).children, d=dist[s];
    for(let i=0;i<64;i++){
      const v=d[i], c=cells[i];
      c.textContent=v<0?'—':v; c.style.background=colorForDistance(v); c.style.color=(v>700||v<0)?'#fff':'#000';
    }
  }
}

// ---------- controls ----------
const ptrs=new Map();
view.addEventListener('pointerdown',e=>{view.setPointerCapture(e.pointerId);ptrs.set(e.pointerId,[e.clientX,e.clientY]);});
view.addEventListener('pointermove',e=>{
  const o=ptrs.get(e.pointerId); if(!o) return;
  if(ptrs.size===1){ cam.az+=(e.clientX-o[0])*.006; cam.el=clamp(cam.el+(e.clientY-o[1])*.006,.02,1.55); }
  else if(ptrs.size===2){
    const other=[...ptrs.entries()].find(([id])=>id!==e.pointerId)[1];
    const d0=Math.hypot(o[0]-other[0],o[1]-other[1]), d1=Math.hypot(e.clientX-other[0],e.clientY-other[1]);
    if(d1>0) cam.dist=clamp(cam.dist*d0/d1,1,30);
  }
  ptrs.set(e.pointerId,[e.clientX,e.clientY]); dirty=true;
});
['pointerup','pointercancel'].forEach(n=>view.addEventListener(n,e=>ptrs.delete(e.pointerId)));
view.addEventListener('wheel',e=>{e.preventDefault();cam.dist=clamp(cam.dist*(e.deltaY>0?1.1:.9),1,30);dirty=true;},{passive:false});

const PRESET={persp:{az:Math.PI/2,el:.55,dist:6},top:{az:Math.PI/2,el:1.55,dist:7},side:{az:0,el:.05,dist:6}};
document.querySelectorAll('[data-cam]').forEach(b=>b.onclick=()=>{Object.assign(cam,PRESET[b.dataset.cam]);dirty=true;});
$('bFrame').onclick=e=>{mode=mode==='chair'?'world':'chair';e.target.textContent='Frame: '+mode.toUpperCase();dirty=true;};
$('bMap').onclick=e=>{showMap=!showMap;e.target.textContent='Map: '+(showMap?'ON':'OFF');e.target.className=showMap?'on':'';dirty=true;};
$('bClr').onclick=()=>{trail.length=0;map.clear();dirty=true;};
$('bZero').onclick=()=>{send('Z');trail.length=0;map.clear();};
$('bSave').onclick=()=>send('W');
$('bInit').onclick=()=>send('B');
$('bReset').onclick=()=>{if(confirm('Erase saved settings and reboot?')) send('X');};
$('bCsvClr').onclick=()=>{rows=[];$('rows').textContent='0 frames logged';};
$('bCsv').onclick=()=>{
  if(!rows.length) return;
  const hd='ms,sensor,'+Array.from({length:64},(_,i)=>'z'+i).join(',');
  const body=rows.map(r=>r[0]+','+r[1]+','+r[2].join(',')).join('\n');
  const a=document.createElement('a'); a.href=URL.createObjectURL(new Blob([hd+'\n'+body],{type:'text/csv'}));
  a.download='tof_quad_log.csv'; a.click(); setTimeout(()=>URL.revokeObjectURL(a.href),1000);
};

window.addEventListener('resize',resize);
function loop(t){
  if(dirty) render();
  if($('raw').open&&t-lastGrid>200){lastGrid=t;updateGrids();}
  requestAnimationFrame(loop);
}
resize(); rebuildDirs(); connect(); requestAnimationFrame(loop);
</script>
</body>
</html>
)rawliteral";