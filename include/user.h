#pragma once
#include <Arduino.h>

// Standalone user-facing web UI. Serve USER_HTML with WebServer::send_P.
// Uses :81 WebSocket protocol with optional atomic mount commands and IMU telemetry.
const char USER_HTML[] PROGMEM = R"USERPAGE(
<!DOCTYPE html>
<html lang="en">
<head>
<meta charset="utf-8">
<meta name="viewport" content="width=device-width, initial-scale=1">
<title>Wheelchair obstacle assistance</title>
<style>
:root{color-scheme:light;--ink:#172522;--green:#237d43;--amber:#a85508;--red:#b5222b;--line:#cbd2d0;--paper:#fff;--muted:#465652}
*{box-sizing:border-box}body{margin:0;background:#eef1f0;color:var(--ink);font:16px/1.4 system-ui,-apple-system,BlinkMacSystemFont,"Segoe UI",sans-serif}button,input,select{font:inherit}button{cursor:pointer;touch-action:manipulation}button:focus-visible,input:focus-visible,select:focus-visible,summary:focus-visible{outline:3px solid #185abc;outline-offset:3px}button:disabled,input:disabled,select:disabled{opacity:.55;cursor:not-allowed}[hidden]{display:none!important}
#app{max-width:680px;margin:auto;background:var(--paper);min-height:100vh;min-height:100dvh;display:flex;flex-direction:column;border-inline:1px solid var(--line)}
header{display:grid;grid-template-columns:64px 1fr 64px;align-items:start;gap:8px;padding:12px;background:#f0f3f2;border-bottom:1px solid var(--line)}
.iconbutton{width:60px;height:60px;display:grid;place-items:center;background:white;border:2px solid #b9c3bf;border-radius:50%;color:var(--ink);padding:8px}.iconbutton svg{width:100%;height:100%}#sound[aria-pressed=true]{border-color:var(--green);color:var(--green)}#soundSlash{stroke:var(--red)}
#status{border:0;background:transparent;display:flex;flex-direction:column;justify-content:center;align-items:center;width:60px;min-height:64px;gap:3px;padding:2px;color:var(--ink);font-size:11px;font-weight:700;user-select:none}#light{width:34px;height:34px;border-radius:50%;background:#a85508;border:2px solid #713b07;display:grid;place-items:center;color:white;font-size:23px;line-height:1;font-weight:800}#light.good{background:var(--green);border-color:#15572c}#light.bad{background:var(--red);border-color:#80131a}
#warning{grid-column:2;display:flex;flex-direction:column;align-items:center;text-align:center;gap:5px;min-width:0}#warnIcon{width:54px;height:47px;color:var(--amber)}#warning[data-tone=bad] #warnIcon{color:var(--red)}#warnText{font-size:clamp(15px,4vw,20px);font-weight:750;line-height:1.18;padding:6px 9px;border-radius:7px;background:#ffdfaa;color:#542b00;overflow-wrap:anywhere}#warning[data-tone=bad] #warnText{background:var(--red);color:white}#warning[data-tone=good] #warnText{background:transparent;color:var(--green)}#warning[data-tone=good] #warnIcon{display:none}#warnDetail{font-size:12px;color:var(--muted);max-width:260px}#ackFall{padding:8px;background:white;border:1px solid var(--red);border-radius:5px}
#mapWrap{position:relative;flex:1;min-height:300px;display:flex;flex-direction:column}#view{display:block;width:100%;height:clamp(300px, calc(100vh - 220px), 790px);height:clamp(300px, calc(100dvh - 220px), 790px);background:#fff}#mapLabel{position:absolute;top:10px;left:12px;color:var(--muted);font-size:12px;font-weight:700;pointer-events:none}#scaleLabel{position:absolute;bottom:8px;right:12px;font-size:11px;color:var(--muted);pointer-events:none}
#pathStatus{margin:0 12px 8px;padding:9px 12px;border:1px solid var(--line);border-radius:8px;text-align:center;font-size:17px;font-weight:750;background:#f1f4f3;color:#465652}#pathStatus.danger{background:#fce5e5;color:#8e1820;border-color:#b5222b}#pathStatus.clear{background:#edf6ef;color:#225c36;border-color:#a9cdb2}footer{padding:0 14px 12px;text-align:center;color:var(--muted);font-size:12px}#audioStatus{display:block;margin-bottom:3px}
dialog{width:min(96vw,760px);max-height:92vh;max-height:92dvh;border:1px solid #9daaa5;border-radius:12px;padding:16px;color:var(--ink);background:white;overflow:auto}dialog::backdrop{background:#17252299}.devHead{display:flex;justify-content:space-between;align-items:center;gap:10px;position:sticky;top:-16px;background:white;padding:8px 0;z-index:1}.devHead h2{margin:0;font-size:21px}.bar{display:flex;flex-wrap:wrap;gap:9px;align-items:end;margin:10px 0}.bar label{display:flex;flex-direction:column;gap:3px;font-size:13px}.bar input[type=number]{width:115px}dialog button,dialog input,dialog select{border:1px solid #9ba8a3;border-radius:5px;background:white;color:var(--ink);padding:8px}dialog button{min-height:42px}dialog details{border-top:1px solid var(--line);padding:10px 0}summary{cursor:pointer;font-weight:700}.tableScroll{overflow:auto}table{border-collapse:collapse;font-size:13px}th,td{text-align:left;padding:4px}td input{width:78px}#diag{white-space:pre-wrap;overflow-wrap:anywhere;font:12px/1.55 ui-monospace,monospace;background:#eef1f0;padding:10px}.hint{font-size:13px;color:var(--muted)}.gwrap{display:grid;grid-template-columns:repeat(auto-fit,minmax(230px,1fr));gap:10px}.grid{display:grid;grid-template-columns:repeat(8,1fr);gap:2px}.cell{text-align:center;background:#e6e9e8;font-size:11px;padding:4px 0}.cell.floor{background:#e2ecff;color:#174e94}.cell.invalid{color:#777}.devNote{color:#8e1820;font-weight:650;font-size:13px}
@media(max-width:360px){header{grid-template-columns:52px 1fr 52px;padding:8px;gap:5px}.iconbutton,#status{width:50px}.iconbutton{height:50px}}

.mountMap{position:relative;width:min(100%,390px);height:300px;margin:12px auto;background:#f4f7f5;border:1px solid var(--line);border-radius:12px;isolation:isolate;overflow:hidden}
.mountMap svg{position:absolute;inset:0;width:100%;height:100%;pointer-events:none}
.mountChip{position:absolute;transform:translate(-50%,-50%);width:84px;min-height:60px!important;display:flex;flex-direction:column;align-items:center;justify-content:center;gap:0;touch-action:none;user-select:none;-webkit-user-select:none;cursor:grab;border:2px solid var(--chip)!important;background:white!important;font-size:12px;line-height:1.2;padding:4px!important;z-index:2}
.mountChip strong{font-size:16px}.mountChip .mountArrow{display:inline-block;font-size:19px;line-height:1;transform:rotate(var(--yaw));color:var(--chip)}.mountChip[aria-pressed=true]{outline:3px solid #185abc;outline-offset:3px;background:#e6efff!important}.mountChip.dragging{opacity:.55}.mountChip.target{outline:3px dashed #185abc;outline-offset:3px}.dragGhost{position:fixed;z-index:10;pointer-events:none;width:84px;padding:12px 4px;background:#e6efff;border:2px solid #185abc;border-radius:8px;transform:translate(-50%,-50%);text-align:center;font-weight:700;box-shadow:0 3px 12px #17252244}.mountGroup h3{margin:12px 0 4px;font-size:16px}.mountGroup p{margin:4px 0}.imuGroup{border:1px solid var(--line);border-radius:8px;padding:10px;margin:12px 0}.imuGroup h3{margin:0 0 4px;font-size:16px}
</style>
</head>
<body>
<main id="app">
<header>
<button id="sound" class="iconbutton" type="button" aria-label="Enable obstacle sounds" aria-pressed="false" title="Obstacle sound on/off">
<svg viewBox="0 0 48 48" fill="none" stroke="currentColor" stroke-width="2.7" stroke-linecap="round" stroke-linejoin="round" aria-hidden="true"><path d="M6 18h8l10-8v28l-10-8H6z"/><path id="soundWaves" d="M30 17q8 7 0 14m6-20q14 13 0 26"/><path id="soundSlash" d="M7 6l34 36" stroke-width="4"/></svg>
</button>
<div id="warning" data-tone="warn" role="status" aria-live="polite" aria-atomic="true">
<svg id="warnIcon" viewBox="0 0 64 58" fill="none" stroke="currentColor" stroke-width="3" stroke-linecap="round" stroke-linejoin="round" aria-hidden="true"><path d="M32 3L61 54H3Z" fill="#fff4df"/><g id="warnGlyph"><path d="M32 19v17m0 8v1"/></g></svg>
<div id="warnText">Connecting...</div><div id="warnDetail">Waiting for sensor data.</div><button id="ackFall" hidden type="button">Acknowledge</button>
</div>
<button id="status" type="button" aria-label="System status: connecting" title="System status"><span id="light">!</span><span id="lightText">WAIT</span></button>
</header>
<section id="mapWrap" aria-label="Surroundings"><span id="mapLabel">FRONT</span><canvas id="view" role="img" aria-label="Top-down wheelchair and estimated driving path. Obstacle information is also shown below.">Top-down obstacle view requires a canvas-enabled browser.</canvas><span id="scaleLabel"></span></section>
<div id="pathStatus" role="status" aria-live="polite" aria-atomic="true">Path unavailable</div>
<footer><span id="audioStatus">Browser sound off. Tap the speaker to enable.</span>Prototype assistance only. Unmeasured areas may contain obstacles. <span id="imuNote">IMU health and fall detection unverified.</span></footer>
</main>
<dialog id="dev" aria-labelledby="devTitle">
<div class="devHead"><h2 id="devTitle">Developer panel</h2><button id="closeDev" type="button">Close</button></div>
<p class="devNote">Stationary bench testing only. Changes affect live firmware parameters. This panel is not authentication.</p>
<pre id="diag"></pre>
<details open><summary>Firmware settings (live)</summary><div id="cfgBox"></div><div class="bar"><button id="bGet" data-cmd="G">Refresh settings</button><button id="bMountDefaults" disabled>Restore layout defaults</button><button id="bSave" data-cmd="W">Save to flash</button><button id="bInit" data-cmd="B">Re-init ToF</button><button id="bZero" data-cmd="Z">Zero path</button><button id="bReset" data-cmd="X">Factory reset</button></div><p class="hint">Save writes to firmware flash. For rising I2C errors, try a lower bus speed and ranging rate. The node follows the hardware configuration. Updated firmware reports whether flash writes succeeded. Verify persisted values after reboot.</p><div id="cmdNote" class="hint" role="status"></div></details>
<details open><summary>User-interface settings (this browser only)</summary><div class="bar"><label><span>Floor rejection</span><span><input id="floorOn" type="checkbox" checked> Enabled</span></label><label>Stable floor time (s)<input id="floorTime" type="number" min="1" max="10" step="0.5" value="2"></label><label>Floor height tolerance (m)<input id="floorTol" type="number" min="0.01" max="0.10" step="0.01" value="0.05"></label><label>Range stability (mm)<input id="floorDelta" type="number" min="10" max="100" step="5" value="35"></label><label>Near ring (m)<input id="ringNear" type="number" min="0.1" max="0.5" step="0.05" value="0.25"></label><label>Middle ring (m)<input id="ringMid" type="number" min="0.2" max="1" step="0.05" value="0.50"></label><label>Far ring (m)<input id="ringFar" type="number" min="0.3" max="1.5" step="0.05" value="0.90"></label></div><div class="bar"><button id="resetFloor">Reset floor history</button></div><p class="hint">Only persistent downward returns near the modeled ground plane are eligible. Low obstacles, ramps and chair tilt can be misclassified; disable filtering to compare. Browser settings reset on reload. Rings are distances from the chair envelope, not from its center.</p></details>
<details id="raw"><summary>Raw ToF zones (mm)</summary><p class="hint">Blue cells: currently suppressed floor candidates. A dash means no valid return or stale frame.</p><div class="gwrap" id="grids"></div></details>
<details><summary>CSV logging</summary><div class="bar"><button id="bCsv">Download CSV</button><button id="bCsvClr">Clear log</button><span id="rows" class="hint"></span></div><p class="hint">Unfiltered raw measurements, up to 30,000 frames.</p></details>
</dialog>
<datalist id="i2cl"><option value="50000"><option value="100000"><option value="200000"><option value="400000"><option value="1000000"></datalist>
<script>
'use strict';
const $=id=>document.getElementById(id), clamp=(x,a,b)=>Math.max(a,Math.min(b,x));
const D2R=Math.PI/180, ZONE=45/8, TAU=2*Math.PI;
const C={green:'#237d43',red:'#b5222b',amber:'#a85508',mid:'#c46a14',gray:'#a7b0ad',ink:'#263531'};
const finite=x=>typeof x==='number'&&Number.isFinite(x);
const now=()=>performance.now();
const S={v:0,w:0,lvl:0,clr:99,node:null,err:0,imu:null,fall:null,valid:false};
let everOpened=false, connectionFailed=false;
let CFG={}, cfgReady=false, stateAt=-Infinity, openedAt=-Infinity, startedAt=now(), ws, socketState='connecting', unstableUntil=-Infinity, fallLatched=false, lastErrAt=-Infinity, errDelta=0;
const seen=Array(4).fill(-Infinity), gaps=Array(4).fill(0), dirs=Array.from({length:4},()=>new Float64Array(192));
const dist=Array.from({length:4},()=>new Int16Array(64).fill(-1));
const floor=Array.from({length:4},()=>Array.from({length:64},()=>({since:-Infinity,base:0,filtered:false})));
let rows=[], t0=Date.now(), dirty=true, model=null;const pendingKeys=new Set();
let mountPending=null, mountTimeout=null, selectedMount=null, drag=null;
// Factory mount layout; live firmware configuration always takes precedence.
const MOUNT_DEFAULTS=[[-.45,-.35,.30,197.5,0],[.45,-.35,.30,-17.5,0],[-.45,.35,.30,162.5,0],[.45,.35,.30,17.5,0]];
const MOUNT_FIELDS=['x','y','z','yaw','pitch'];
const mountDefaults={...Object.fromEntries(MOUNT_DEFAULTS.flatMap((m,i)=>MOUNT_FIELDS.map((f,j)=>['m'+i+f,m[j]]))),colS:-1,rowS:-1};
const g=(k,d=0)=>finite(CFG[k])?CFG[k]:finite(mountDefaults[k])?mountDefaults[k]:d;
const local={floorOn:true,floorTime:2,floorTol:.05,floorDelta:35,ringNear:.25,ringMid:.50,ringFar:.90};
const period=()=>1000/clamp(g('hz',10),1,15);
const frameLimit=()=>Math.max(400,2.5*period());
const offlineLimit=()=>Math.max(1200,4*period());
function isFresh(s,t){return t-seen[s]<=frameLimit();}
function resetFloor(s){for(const i of s===undefined?[0,1,2,3]:[s])for(const f of floor[i]){f.since=-Infinity;f.filtered=false;}dirty=true;}
function resetSession(){cfgReady=false;CFG={};S.valid=false;S.node=null;S.imu=null;S.imuData=null;S.fall=null;S.err=0;S.lvl=0;S.clr=99;pendingKeys.clear();clearTimeout(mountTimeout);mountPending=null;selectedMount=null;cancelDrag();stateAt=-Infinity;seen.fill(-Infinity);gaps.fill(0);dist.forEach(d=>d.fill(-1));unstableUntil=-Infinity;lastErrAt=-Infinity;errDelta=0;resetFloor();syncInputs();dirty=true;}

// Geometry from page.h: x forward, y left, z up; measured ranges along the 3D ray.
function rebuildDirs(){
  const cs=g('colS',-1)<0?-1:1,rs=g('rowS',-1)<0?-1:1;
  for(let s=0;s<4;s++){
    const yw=g('m'+s+'yaw')*D2R,pt=g('m'+s+'pitch')*D2R,cy=Math.cos(yw),sy=Math.sin(yw),cp=Math.cos(pt),sp=Math.sin(pt);
    for(let z=0;z<64;z++){
      const az=cs*((z&7)-3.5)*ZONE*D2R,el=rs*(3.5-(z>>3))*ZONE*D2R;
      const lx=Math.cos(el)*Math.cos(az),ly=Math.cos(el)*Math.sin(az),lz=Math.sin(el);
      const px=lx*cp-lz*sp,pz=lx*sp+lz*cp;
      dirs[s][z*3]=px*cy-ly*sy;dirs[s][z*3+1]=px*sy+ly*cy;dirs[s][z*3+2]=pz;
    }
  }
}
function point(s,z,m){const d=m/1000,p=dirs[s],i=z*3;return {x:g('m'+s+'x')+p[i]*d,y:g('m'+s+'y')+p[i+1]*d,z:g('m'+s+'z')+p[i+2]*d,s,zone:z,m};}
function validRange(m){return m>=0&&m<=g('maxMm',2500);}
// Persistence alone must NEVER erase stationary walls. Only geometric floor candidates qualify.
function updateFloor(s,t){
  for(let z=0;z<64;z++){
    const m=dist[s][z],f=floor[s][z],down=dirs[s][z*3+2],h=g('m'+s+'z');
    const candidate=local.floorOn&&validRange(m)&&m>=250&&h>.05&&down<-.08&&Math.abs(h+down*m/1000)<=local.floorTol;
    if(!candidate){f.since=-Infinity;f.filtered=false;continue;}
    if(!Number.isFinite(f.since)||Math.abs(m-f.base)>local.floorDelta){f.since=t;f.base=m;f.filtered=false;}
    else f.filtered=t-f.since>=local.floorTime*1000;
  }
}
function collectPoints(t){
  const out=[];if(!cfgReady||mountPending)return out;
  for(let s=0;s<4;s++)if(isFresh(s,t))for(let z=0;z<64;z++){
    const m=dist[s][z];if(!validRange(m)||floor[s][z].filtered)continue;out.push(point(s,z,m));
  }
  return out;
}
// Same constant-curvature centerline, direction, lookahead and circle test as main.cpp.
// Unlike firmware, uses projected, floor-filtered raw returns; no changes to hardware alarm.
function makePath(){
  const vm=clamp(g('vMin',.15),.01,1),rm=clamp(g('rMin',.6),.2,5),ve=Math.max(Math.abs(S.v),vm),d=S.v<-vm?-1:1;
  const k=clamp(S.w/ve,-1/rm,1/rm),lo=g('lookMin',1.5),hi=g('lookMax',3),L=clamp(ve*g('lookT',2),Math.min(lo,hi),Math.max(lo,hi));
  const half=g('chairW',.65)/2+g('margin',.05),start=g('startS',.30),samples=[];
  const curvature=Math.abs(k)<1e-3?0:k;
  function at(s){const th=curvature*s;return {x:d*(curvature===0?s:Math.sin(th)/curvature),y:d*(curvature===0?0:(1-Math.cos(th))/curvature),tx:d*Math.cos(th),ty:d*Math.sin(th),s};}
  // Retain the original 5 cm collision samples. A finer independent drawing grid
  // follows the same analytic curve; include the actual lookahead endpoint.
  for(let i=0;start+i*.05<=L+1e-8;i++)samples.push(at(start+i*.05));
  const visual=[];
  if(samples.length){const n=Math.max(1,Math.ceil((L-start)/.025));for(let i=0;i<=n;i++)visual.push(at(start+(L-start)*i/n));}
  return {samples,visual,half,d,L,at,curvature};
}
function envelopeDistance(x,y){return Math.hypot(Math.max(0,Math.abs(x)-g('chairL',.9)/2),Math.max(0,Math.abs(y)-g('chairW',.65)/2));}
function evaluate(t){
  const points=collectPoints(t),path=makePath(),rlo=Math.trunc(g('rowLo',2)),rhi=Math.trunc(g('rowHi',5));
  let clearance=Infinity,nearest=Infinity,filtered=0;
  for(let s=0;s<4;s++)if(isFresh(s,t))filtered+=floor[s].filter(f=>f.filtered).length;
  for(const p of points){
    p.near=envelopeDistance(p.x,p.y);nearest=Math.min(nearest,p.near);p.hit=false;
    // Preserve rowLo/rowHi for corridor warnings; all rows contribute to proximity rings.
    if(!S.valid||t-stateAt>350||S.imu===false||fallLatched||rlo>rhi||g('lookMin',1.5)>g('lookMax',3)||(p.zone>>3)<rlo||(p.zone>>3)>rhi)continue;
    for(const q of path.samples)if((p.x-q.x)**2+(p.y-q.y)**2<path.half**2){p.hit=true;clearance=Math.min(clearance,q.s);break;}
  }
  const lvl=clearance<g('lvl3',.8)?3:clearance<g('lvl2',1.1)?2:clearance<g('lvl1',1.5)?1:Number.isFinite(clearance)?1:0;
  return {points,path,clearance,nearest,lvl,filtered};
}

// Health policy: fall > connection lost > pathing error > internal error > unstable.
// Optional future state fields: imu (0/1), fall (0/1). No inference from yaw rate.
function health(t){
  if(fallLatched)return {key:'fall',tone:'bad',text:'Fall detected',detail:'Check the user immediately.',valid:false};
  if(socketState==='connecting'&&!everOpened&&!connectionFailed&&t-startedAt<2500)return {key:'wait',tone:'warn',text:'Connecting...',detail:'Waiting for wheelchair data.',valid:false};
  if(socketState!=='open'||t-Math.max(stateAt,openedAt)>1500)return {key:'lost',tone:'bad',text:'Connection lost',detail:'Live assistance unavailable.',valid:false};
  if(mountPending)return {key:'imu',tone:'warn',text:'Updating layout',detail:'Waiting for controller confirmation.',valid:false};
  if(!cfgReady&&t-openedAt>1500)return {key:'imu',tone:'bad',text:'Pathing error',detail:'Configuration not received.',valid:false};
  if(!cfgReady||!Number.isFinite(stateAt))return {key:'wait',tone:'warn',text:'Connecting...',detail:'Waiting for configuration and motion data.',valid:false};
  if(!S.valid||S.imu===false||g('rowLo',2)>g('rowHi',5)||g('lookMin',1.5)>g('lookMax',3)||g('startS',.3)>makePath().L)return {key:'imu',tone:'bad',text:'Pathing error',detail:'Motion data or path settings unavailable.',valid:false};
  if(S.node===false||[2,3].some(s=>t-Math.max(seen[s],openedAt)>offlineLimit()))return {key:'node',tone:'bad',text:'Internal networking error',detail:'Remote node or one of its sensors unavailable.',valid:false};
  if([0,1].some(s=>t-Math.max(seen[s],openedAt)>offlineLimit()))return {key:'sensor',tone:'bad',text:'Sensor unavailable',detail:'Main-controller sensor data missing.',valid:false};
  const fresh=seen.every((_,s)=>isFresh(s,t));
  if(!fresh||t-stateAt>350||t<unstableUntil||t-lastErrAt<2000)return {key:'unstable',tone:'warn',text:'Connection unstable',detail:'Sensor updates delayed or incomplete.',valid:fresh&&t-stateAt<=350};
  return {key:'good',tone:'good',text:'Connected',detail:'Live sensor data received.',valid:true};
}
const glyphs={fall:'<circle cx="23" cy="28" r="5"/><path d="M27 32l11 9 10-4m-10 4-6 7m-2-12 10-7"/>',lost:'<path d="M17 25q15-13 30 0M22 33q10-8 20 0M28 40q4-3 8 0M32 46h.1M16 16l32 32"/>',unstable:'<path d="M17 25q15-13 30 0M22 33q10-8 20 0M32 44h.1"/>',node:'<rect x="18" y="25" width="10" height="10" rx="1"/><rect x="37" y="38" width="10" height="10" rx="1"/><path d="M28 30h5m5 5v3m-6-4 5-5"/>',imu:'<path d="M17 40h10l10-19 9 12m-9-12v10m0-10h-10"/>',default:'<path d="M32 19v17m0 8v1"/>'};
let lastHealth='';
function showHealth(h){
  const key=h.key+'|'+h.detail;if(key!==lastHealth){lastHealth=key;$('warning').dataset.tone=h.tone;$('warnText').textContent=h.text;$('warnDetail').textContent=h.detail;$('warnGlyph').innerHTML=glyphs[h.key]||glyphs.default;$('light').className=h.tone;$('light').textContent=h.tone==='good'?'✓':h.tone==='bad'?'×':'!';$('lightText').textContent=h.tone==='good'?'LIVE':h.tone==='bad'?'ERROR':'WAIT';$('status').setAttribute('aria-label','System status: '+h.text);}
  $('ackFall').hidden=!(fallLatched&&S.fall===false&&socketState==='open'&&now()-stateAt<350);
  $('imuNote').textContent=S.imu===null||S.fall===null?'IMU health and/or fall detection unverified.':'';
}
$('ackFall').onclick=()=>{if(S.fall===false&&socketState==='open'&&now()-stateAt<350){fallLatched=false;dirty=true;}};

// ---------- Canvas: fixed chair coordinate system, no world map ----------
const view=$('view'),ctx=view.getContext('2d');let W=0,H=0,scale=100,cx=0,cy=0;
function resize(){const dpr=Math.min(window.devicePixelRatio||1,3);W=view.clientWidth;H=view.clientHeight;view.width=Math.round(W*dpr);view.height=Math.round(H*dpr);ctx.setTransform(dpr,0,0,dpr,0,0);dirty=true;}
function P(x,y){return [cx-y*scale,cy-x*scale];}
function line(pts){ctx.beginPath();for(let i=0;i<pts.length;i++)i?ctx.lineTo(...pts[i]):ctx.moveTo(...pts[i]);}
function rounded(x,y,w,h,r){r=Math.min(r,w/2,h/2);ctx.beginPath();ctx.moveTo(x+r,y);ctx.arcTo(x+w,y,x+w,y+h,r);ctx.arcTo(x+w,y+h,x,y+h,r);ctx.arcTo(x,y+h,x,y,r);ctx.arcTo(x,y,x+w,y,r);ctx.closePath();}
function setupView(m){
  // Chair remains fixed at screen center. Fit the near-field rings first, then
  // zoom out only as needed so the full curved corridor stays on screen.
  const hl=g('chairL',.9)/2,hw=g('chairW',.65)/2,r=local.ringFar;
  let side=hw+r,front=hl+r;
  for(const p of m.path.visual){side=Math.max(side,Math.abs(p.y)+m.path.half);front=Math.max(front,Math.abs(p.x)+m.path.half);}
  scale=Math.max(1,Math.min(115,(W-28)/(2*side),(H-58)/(2*front)));
  cx=W/2;cy=H/2;
  $('scaleLabel').textContent='Near-field view';
}
function drawPath(m,h){
  if(!cfgReady||!S.valid||h.key==='lost'||h.key==='fall'||h.key==='imu'||h.key==='wait'||now()-stateAt>350||!m.path.visual.length)return;
  const path=m.path,r=path.half,pts=path.visual.map(p=>P(p.x,p.y)),hit=Number.isFinite(m.clearance),col=hit?C.red:h.valid?C.green:C.gray;
  ctx.save();ctx.lineJoin='round';ctx.lineCap='round';ctx.globalAlpha=.19;ctx.strokeStyle=col;ctx.lineWidth=2*r*scale;
  // A swept-disc corridor preserves the original collision model and avoids
  // polygon self-intersection when the turning radius is very small.
  if(path.L-path.visual[0].s<1e-8){ctx.beginPath();ctx.arc(...pts[0],r*scale,0,TAU);ctx.fillStyle=col;ctx.fill();}else{line(pts);ctx.stroke();}
  ctx.globalAlpha=1;ctx.lineWidth=1.6;ctx.strokeStyle=col;ctx.setLineDash([6,5]);
  // As in page.h: offsets perpendicular to the analytic centerline tangent.
  const left=path.visual.map(p=>P(p.x-r*p.ty,p.y+r*p.tx));
  const right=path.visual.map(p=>P(p.x+r*p.ty,p.y-r*p.tx));
  if(path.L-path.visual[0].s<1e-8){ctx.beginPath();ctx.arc(...pts[0],r*scale,0,TAU);ctx.stroke();}
  else{
    // Omit an inner offset that folds over the center of curvature.
    if(path.curvature<=0||path.curvature*r<1) {line(left);ctx.stroke();}
    if(path.curvature>=0||-path.curvature*r<1) {line(right);ctx.stroke();}
    const cap=(p,from)=>{const a=Math.atan2(p.ty,p.tx)+from,arc=[];for(let i=0;i<=24;i++){const t=a-i*Math.PI/24;arc.push(P(p.x+r*Math.cos(t),p.y+r*Math.sin(t)));}line(arc);ctx.stroke();};
    cap(path.visual[path.visual.length-1],Math.PI/2);cap(path.visual[0],-Math.PI/2);
  }
  // Visible centerline, from the turning point, just as in the old testing UI.
  // The portion before startS is a direction guide, not an extra collision test.
  const center=[],n=Math.max(1,Math.ceil(path.L/.025));
  for(let i=0;i<=n;i++){const p=path.at(path.L*i/n);center.push(P(p.x,p.y));}
  ctx.setLineDash([]);ctx.lineWidth=2;ctx.globalAlpha=.85;line(center);ctx.stroke();
  ctx.restore();
}
// Three rounded distance bands, split into eight directional sectors.
function ringPoint(a,r){const co=Math.cos(a),si=Math.sin(a);let lo=0,hi=Math.hypot(g('chairL',.9)/2,g('chairW',.65)/2)+r+.01;
  for(let i=0;i<15;i++){const m=(lo+hi)/2;if(envelopeDistance(m*co,m*si)<r)lo=m;else hi=m;}return P(hi*co,hi*si);}
function drawRings(m){
  const radii=[local.ringNear,local.ringMid,local.ringFar],colors=[C.red,C.mid,C.amber],sector=TAU/8,nearest=Array(8).fill(Infinity);
  for(const p of m.points){const a=(Math.atan2(p.y,p.x)+sector/2+TAU)%TAU,i=Math.floor(a/sector);nearest[i]=Math.min(nearest[i],p.near);}
  for(let b=2;b>=0;b--)for(let i=0;i<8;i++){
    const pts=[];for(let j=0;j<=16;j++){const a=i*sector-sector/2+.045+(sector-.09)*j/16;pts.push(ringPoint(a,radii[b]));}
    const active=nearest[i]<=radii[b];ctx.strokeStyle=active?colors[b]:C.gray;ctx.lineWidth=active?4:2.5;ctx.lineCap='round';line(pts);ctx.stroke();
  }
}
// Render a nearest surface per angular column, with short connections only between adjacent
// columns of the same sensor and similar range. Never join arbitrary points into a fake wall.
function drawObstacles(m){
  const by=Array.from({length:4},()=>Array(8).fill(null));
  for(const p of m.points){const c=p.zone&7,old=by[p.s][c];if(!old||p.m<old.m)by[p.s][c]=p;}
  ctx.lineCap='round';ctx.lineJoin='round';
  for(const a of by)for(let i=1;i<8;i++){
    const p=a[i-1],q=a[i];if(!p||!q||Math.abs(p.m-q.m)>250||Math.hypot(p.x-q.x,p.y-q.y)>.30)continue;
    ctx.strokeStyle=p.hit||q.hit?C.red:C.ink;ctx.lineWidth=4;line([P(p.x,p.y),P(q.x,q.y)]);ctx.stroke();
  }
  // Preserve all path hits and close returns even if not the nearest ray in a column.
  const dots=new Map();for(const p of m.points){if(!p.hit&&p.near>local.ringFar&&by[p.s][p.zone&7]!==p)continue;
    const key=Math.round(p.x/.07)+','+Math.round(p.y/.07),old=dots.get(key);if(!old||p.hit&&!old.hit||p.hit===old.hit&&p.near<old.near)dots.set(key,p);}
  const edges=new Map();
  for(const p of dots.values()){
    const [x,y]=P(p.x,p.y),col=p.hit||p.near<=local.ringNear?C.red:p.near<=local.ringMid?C.mid:C.ink;
    if(x<12||x>W-12||y<16||y>H-16){const dx=x-cx,dy=y-cy,k=Math.min(dx?((W/2-12)/Math.abs(dx)):Infinity,dy?((H/2-17)/Math.abs(dy)):Infinity),ex=cx+dx*k,ey=cy+dy*k,key=Math.round(ex/24)+','+Math.round(ey/24),old=edges.get(key);if(!old||p.hit&&!old.hit||p.hit===old.hit&&p.near<old.near)edges.set(key,{ex,ey,dx,dy,col,hit:p.hit,near:p.near});continue;}
    ctx.fillStyle=col;ctx.strokeStyle='#fff';ctx.lineWidth=1;ctx.beginPath();ctx.arc(x,y,p.hit?5:3.5,0,TAU);ctx.fill();ctx.stroke();
  }
  for(const e of edges.values()){const a=Math.atan2(e.dy,e.dx);ctx.save();ctx.translate(e.ex,e.ey);ctx.rotate(a);ctx.fillStyle=e.col;ctx.beginPath();ctx.moveTo(6,0);ctx.lineTo(-5,-5);ctx.lineTo(-5,5);ctx.closePath();ctx.fill();ctx.restore();}
}
function drawChair(m,h){
  const hw=g('chairW',.65)*scale/2,hl=g('chairL',.9)*scale/2,x=cx-hw,y=cy-hl,w=hw*2,hh=hl*2;
  const col=Number.isFinite(m.clearance)?C.red:h.valid?C.green:C.gray;
  ctx.save();ctx.fillStyle='#fff';ctx.strokeStyle=col;ctx.lineWidth=3.5;rounded(x,y,w,hh,Math.min(w,hh)*.22);ctx.fill();ctx.stroke();
  ctx.strokeStyle=C.ink;ctx.lineWidth=4.5;ctx.lineCap='round';for(const side of [-1,1]){const wx=cx+side*(hw+6);line([[wx,cy-hl*.48],[wx,cy+hl*.72]]);ctx.stroke();ctx.fillStyle=C.ink;rounded(cx+side*hw-3,cy-hl-7,6,12,3);ctx.fill();}
  ctx.strokeStyle=col;ctx.lineWidth=4;ctx.lineJoin='round';ctx.lineCap='round';const d=m.path.d,tip=cy-d*hl*.56,tail=cy+d*hl*.48;line([[cx,tail],[cx,tip],[cx- Math.min(10,hw*.38),tip+d*11]]);ctx.stroke();line([[cx,tip],[cx+Math.min(10,hw*.38),tip+d*11]]);ctx.stroke();ctx.restore();
}
function render(m,h){if(!W||!H)return;ctx.clearRect(0,0,W,H);setupView(m);drawPath(m,h);drawRings(m);drawObstacles(m);drawChair(m,h);dirty=false;}
let pathLabel='';
function showPath(m,h){
  const hit=Number.isFinite(m.clearance);let text,cls='';
  if(h.key==='fall')text='Stop and check the user';
  else if(h.key==='lost'||h.key==='wait'||h.key==='imu'||now()-stateAt>350)text='Path unavailable';
  else if(hit){text='Obstacle in estimated path';cls='danger';}
  else if(!h.valid)text='Path not fully available';
  else if(m.nearest<=local.ringNear){text='Obstacle close to wheelchair';cls='danger';}
  else if(m.nearest<=local.ringFar)text='Obstacle nearby';
  else{text='No obstacle detected in path';cls='clear';}
  if(pathLabel!==text){pathLabel=text;$('pathStatus').textContent=text;$('pathStatus').className=cls;}
}

// ---------- Browser audio (not the ESP32 buzzer) ----------
let audio=null,soundOn=false,soundPending=false,soundError=false,lastBeep=-Infinity,activeOsc=null;
function stopSound(){if(activeOsc){try{activeOsc.stop();}catch(_){}activeOsc=null;}}
function soundUI(){const ready=soundOn&&audio&&audio.state==='running';$('sound').setAttribute('aria-pressed',String(!!ready));$('sound').setAttribute('aria-label',ready?'Disable obstacle sounds':'Enable obstacle sounds');$('soundSlash').style.display=ready?'none':'';$('audioStatus').textContent=ready?'Browser sound on.':soundPending?'Enabling browser sound...':soundOn||soundError?'Browser sound unavailable. Tap to retry.':'Browser sound off. Tap the speaker to enable.';}
$('sound').onclick=async()=>{
  if(soundPending)return;
  if(soundOn&&audio&&audio.state==='running'){soundOn=false;stopSound();soundUI();return;}
  soundPending=true;soundError=false;soundUI();try{const AC=window.AudioContext||window.webkitAudioContext;if(!AC)throw Error('Web Audio unavailable');if(!audio){audio=new AC();audio.onstatechange=soundUI;}await audio.resume();soundOn=true;lastBeep=-Infinity;}catch(_){soundOn=false;soundError=true;}finally{soundPending=false;soundUI();}
};
function beep(t,lvl){
  if(!soundOn||!audio||audio.state!=='running'||document.hidden||!lvl){stopSound();if(!lvl)lastBeep=-Infinity;return;}
  const interval=lvl===3?150:lvl===2?300:650;if(t-lastBeep<interval)return;lastBeep=t;stopSound();
  const o=audio.createOscillator(),gain=audio.createGain(),a=audio.currentTime;o.type='sine';o.frequency.value=lvl===3?950:lvl===2?800:650;gain.gain.setValueAtTime(.001,a);gain.gain.linearRampToValueAtTime(.12,a+.008);gain.gain.exponentialRampToValueAtTime(.001,a+.095);o.connect(gain);gain.connect(audio.destination);activeOsc=o;o.onended=()=>{o.disconnect();gain.disconnect();if(activeOsc===o)activeOsc=null;};o.start(a);o.stop(a+.1);
}

// ---------- Existing WebSocket protocol ----------
function send(m){if(ws&&ws.readyState===WebSocket.OPEN){ws.send(m);return true;}return false;}
function onFrame(buf){
  if(!(buf instanceof ArrayBuffer)||buf.byteLength!==130)return;
  const dv=new DataView(buf);if(dv.getUint8(0)!==1)return;const s=dv.getUint8(1);if(s>3)return;
  const t=now(),gap=t-seen[s];if(Number.isFinite(gap)){gaps[s]=gap;if(gap>Math.max(300,2.2*period()))unstableUntil=t+1500;if(gap>frameLimit())resetFloor(s);}
  seen[s]=t;for(let z=0;z<64;z++)dist[s][z]=dv.getInt16(2+z*2,true);
  if(cfgReady)updateFloor(s,t);rows.push([Date.now()-t0,s,dist[s].slice()]);if(rows.length>30000)rows.splice(0,5000);dirty=true;
}
function onState(d){
  if(!('v' in d)||!('w' in d))return;
  const t=now();if(Number.isFinite(stateAt)&&t-stateAt>350)unstableUntil=t+1500;
  S.valid=finite(d.v)&&finite(d.w);if(S.valid){S.v=d.v;S.w=d.w;}S.lvl=finite(d.lvl)?d.lvl:0;S.clr=finite(d.clr)?d.clr:99;
  S.node=d.node===1||d.node===true?true:d.node===0||d.node===false?false:null;
  S.imu=d.imu===1||d.imu===true?true:d.imu===0||d.imu===false?false:null;
  const vec=(a,n)=>Array.isArray(a)&&a.length===n&&a.every(finite)?a:null;
  S.imuData={a:vec(d.a,3),g:vec(d.g,3),ar:vec(d.ar,3),gr:vec(d.gr,3),q:vec(d.q,4),rpy:vec(d.rpy,3),ia:vec(d.ia,3),pk:vec(d.pk,2)};
  S.fall=d.fall===1||d.fall===true?true:d.fall===0||d.fall===false?false:null;if(S.fall===true)fallLatched=true;
  if(finite(d.err)){errDelta=Number.isFinite(stateAt)?Math.max(0,d.err-S.err):0;if(errDelta>0)lastErrAt=t;S.err=d.err;}
  stateAt=t;dirty=true;
}
function onCfg(c){
  if(!c||typeof c!=='object')return;
  const required=['i2c','hz','colS','rowS','imuX','imuY','imuZ','imuYaw','rowLo','rowHi','maxMm','chairW','chairL','margin','startS','vMin','rMin','lookT','lookMin','lookMax','lvl3','lvl2','lvl1'];
  for(let s=0;s<4;s++)for(const f of ['x','y','z','yaw','pitch'])required.push('m'+s+f);
  if(!required.every(k=>finite(c[k])))return;
  const change=!cfgReady||[...required,'imuPitch','imuRoll'].some(k=>CFG[k]!==c[k]);CFG=c;cfgReady=true;
  if(change){rebuildDirs();resetFloor();}
  if(mountPending&&Object.entries(mountPending).every(([k,v])=>finite(c[k])&&Math.abs(c[k]-v)<1e-4)){
    clearTimeout(mountTimeout);mountPending=null;resetFloor();$('cmdNote').textContent='Controller confirmed layout. Save to flash to retain it after reboot.';
  }
  syncInputs();if(pendingKeys.size){pendingKeys.clear();$('cmdNote').textContent='Firmware configuration received.';}
  if(c.saved===1)$('cmdNote').textContent='Controller confirmed settings saved to flash.';
  if(c.saved===0)$('cmdNote').textContent='Flash write failed. Settings may not survive reboot.';
  dirty=true;
}
let retry=null;
function connect(){
  if(retry){clearTimeout(retry);retry=null;}resetSession();socketState='connecting';startedAt=now();let sock;
  try{sock=new WebSocket('ws://'+location.hostname+':81/');}catch(_){socketState='closed';connectionFailed=true;retry=setTimeout(connect,1000);return;}
  ws=sock;sock.binaryType='arraybuffer';
  const timeout=setTimeout(()=>{if(ws===sock&&sock.readyState!==WebSocket.OPEN){socketState='closed';sock.close();}},2500);
  sock.onopen=()=>{if(ws!==sock)return;clearTimeout(timeout);openedAt=now();everOpened=true;socketState='open';send('G');dirty=true;};
  sock.onclose=()=>{clearTimeout(timeout);if(ws!==sock)return;socketState='closed';connectionFailed=true;resetSession();stopSound();retry=setTimeout(connect,1000);};
  sock.onerror=()=>{if(ws===sock){socketState='closed';connectionFailed=true;syncInputs();dirty=true;}};
  sock.onmessage=e=>{if(ws!==sock)return;if(typeof e.data==='string'){try{const d=JSON.parse(e.data);if(d.cfg)onCfg(d.cfg);else onState(d);}catch(_){}}else onFrame(e.data);};
}

// ---------- Hidden developer panel and original settings ----------
const dev=$('dev');let taps=[];
$('status').onclick=()=>{const t=now();taps=taps.filter(x=>t-x<1800);taps.push(t);if(taps.length>=5){taps=[];if(!dev.open){dev.showModal();send('G');updateDev(now(),model||evaluate(now()),health(now()));}}};
$('closeDev').onclick=()=>dev.close();dev.addEventListener('close',()=>{cancelDrag();selectedMount=null;renderMountMap();});
function input(k,step,min,max){const e=document.createElement('input');e.type='number';e.step=step;e.min=min;e.max=max;e.dataset.k=k;e.disabled=true;e.onchange=()=>setK(k,e);e.onblur=()=>{if(cfgReady&&CFG[k]!==undefined&&e.value==='')e.value=CFG[k];};return e;}
function select(k,opts){const e=document.createElement('select');e.dataset.k=k;e.disabled=true;for(const [v,t] of opts){const o=document.createElement('option');o.value=v;o.textContent=t;e.appendChild(o);}e.onchange=()=>setK(k,e);return e;}
function lab(t,e){const l=document.createElement('label');l.textContent=t;l.appendChild(e);return l;}
function setK(k,e){const v=Number(e.value);if(!cfgReady||e.value===''||!finite(v)||!e.checkValidity()||!send('S,'+k+','+v)){$('cmdNote').textContent='Invalid value or disconnected; change not sent.';e.value=CFG[k]??'';return;}pendingKeys.add(k);$('cmdNote').textContent='Sent '+k+'; waiting for firmware configuration.';}
function syncInputs(){
  const ready=cfgReady&&socketState==='open'&&!mountPending;
  for(const e of document.querySelectorAll('[data-k]')){
    e.disabled=!ready||!finite(CFG[e.dataset.k]);
    if(e!==document.activeElement||e.disabled||pendingKeys.has(e.dataset.k))e.value=cfgReady?(CFG[e.dataset.k]??''):'';
  }
  for(const e of document.querySelectorAll('[data-cmd]'))e.disabled=!ready;
  $('bMountDefaults').disabled=!ready||CFG.mountOps!==1;
  renderMountMap();
}
// All mount operations are acknowledged by an authoritative config broadcast.
function layoutCommand(cmd,expected){
  if(!cfgReady||socketState!=='open'||mountPending||CFG.mountOps!==1)return;
  if(!send(cmd))return;
  mountPending=expected;selectedMount=null;resetFloor();syncInputs();
  $('cmdNote').textContent='Waiting for controller to confirm layout...';
  clearTimeout(mountTimeout);mountTimeout=setTimeout(()=>{
    if(!mountPending)return;
    // Do not resume using possibly obsolete geometry; reconnect for a full snapshot.
    mountPending=null;$('cmdNote').textContent='Layout confirmation timed out. Reconnecting to verify actual settings.';
    if(ws)ws.close();
  },2500);
}
function swapMounts(a,b){
  if(a===b||!cfgReady||mountPending||CFG.mountOps!==1)return;
  const expected={};for(const f of MOUNT_FIELDS){expected['m'+a+f]=CFG['m'+b+f];expected['m'+b+f]=CFG['m'+a+f];}
  layoutCommand('T,'+a+','+b,expected);
}
function chooseMount(i){
  if(!cfgReady||mountPending||CFG.mountOps!==1)return;
  if(selectedMount===null){selectedMount=i;renderMountMap();$('mountHelp').textContent='Selected S'+i+'. Tap another sensor to exchange all five mount values.';}
  else if(selectedMount===i){selectedMount=null;renderMountMap();}
  else swapMounts(selectedMount,i);
}
function cancelDrag(){
  if(!drag)return;
  const d=drag;drag=null;d.el.classList.remove('dragging');if(d.ghost)d.ghost.remove();
  document.querySelectorAll('.mountChip.target').forEach(e=>e.classList.remove('target'));
  if(d.el.hasPointerCapture(d.id))d.el.releasePointerCapture(d.id);
}
function mountTarget(e){return document.elementFromPoint(e.clientX,e.clientY)?.closest('.mountChip');}
function attachMountPointer(el,i){
  el.addEventListener('pointerdown',e=>{
    if(el.disabled||!e.isPrimary||e.button!==0||drag)return;
    drag={el,i,id:e.pointerId,x:e.clientX,y:e.clientY,moved:false,ghost:null};
    el.setPointerCapture(e.pointerId);
  });
  el.addEventListener('pointermove',e=>{
    if(!drag||drag.id!==e.pointerId)return;
    if(!drag.moved&&Math.hypot(e.clientX-drag.x,e.clientY-drag.y)<8)return;
    if(!drag.moved){drag.moved=true;el.classList.add('dragging');drag.ghost=document.createElement('div');drag.ghost.className='dragGhost';drag.ghost.textContent='S'+i;dev.appendChild(drag.ghost);}
    drag.ghost.style.left=e.clientX+'px';drag.ghost.style.top=e.clientY+'px';
    document.querySelectorAll('.mountChip.target').forEach(n=>n.classList.remove('target'));
    const target=mountTarget(e);if(target&&target!==el)target.classList.add('target');
  });
  el.addEventListener('pointerup',e=>{
    if(!drag||drag.id!==e.pointerId)return;
    const moved=drag.moved,target=mountTarget(e);cancelDrag();
    if(moved){if(target&&target!==el&&!target.disabled)swapMounts(i,Number(target.dataset.sensor));}
    else if(target===el)chooseMount(i);
  });
  el.addEventListener('pointercancel',cancelDrag);el.addEventListener('lostpointercapture',cancelDrag);
  el.addEventListener('click',e=>{if(e.detail===0)chooseMount(i);}); // keyboard / assistive technology
}
function renderMountMap(){
  const map=$('mountMap');if(!map)return;
  const mounts=Array.from({length:4},(_,i)=>({x:g('m'+i+'x'),y:g('m'+i+'y'),yaw:g('m'+i+'yaw')}));
  const mx=Math.max(.45,...mounts.map(m=>Math.abs(m.x))),my=Math.max(.35,...mounts.map(m=>Math.abs(m.y)));
  const pos=mounts.map(m=>[50-31*m.y/my,50-31*m.x/mx]);
  const overlap=pos.some((a,i)=>pos.some((b,j)=>j>i&&Math.abs(a[0]-b[0])<29&&Math.abs(a[1]-b[1])<24));
  // If custom coordinates overlap, keep all four controls reachable in a schematic list.
  const fallback=[[81,81],[81,19],[19,81],[19,19]];
  for(let i=0;i<4;i++){
    const el=$('mountChip'+i),m=mounts[i],p=overlap?fallback[i]:pos[i];
    el.style.left=p[0]+'%';el.style.top=p[1]+'%';el.style.setProperty('--yaw',(-m.yaw)+'deg');
    el.disabled=!cfgReady||socketState!=='open'||!!mountPending||CFG.mountOps!==1;
    el.setAttribute('aria-pressed',String(selectedMount===i));
    el.setAttribute('aria-label','Sensor '+i+', '+(i<2?'main':'node')+', x '+m.x+', y '+m.y+', yaw '+m.yaw+' degrees. Select to swap.');
    el.title='x '+m.x+' m, y '+m.y+' m, yaw '+m.yaw+'°';
  }
  $('mountHelp').textContent=mountPending?'Applying layout...':!cfgReady?'Waiting for live controller configuration.':CFG.mountOps!==1?'Update main.cpp to enable atomic sensor swapping.':selectedMount!==null?'Selected S'+selectedMount+'. Tap another sensor to exchange mount values.':overlap?'Custom mounts overlap; controls shown schematically. Drag or tap two sensors to swap.':'Drag one sensor onto another, or tap two sensors to exchange their mount values.';
}
function buildMountMap(box){
  const group=document.createElement('section');group.className='mountGroup';
  group.innerHTML='<h3>Sensor layout</h3><p class="hint" id="mountHelp" role="status"></p><div id="mountMap" class="mountMap"><svg viewBox="0 0 300 300" preserveAspectRatio="none" aria-hidden="true"><text x="150" y="17" text-anchor="middle" font-size="12" fill="#465652">FRONT (+x)</text><rect x="95" y="72" width="110" height="156" rx="25" fill="#fff" stroke="#237d43" stroke-width="3"/><path d="M86 113v77m128-77v77" stroke="#263531" stroke-width="7" stroke-linecap="round"/><path d="M150 177V121l-12 15m12-15 12 15" fill="none" stroke="#237d43" stroke-width="3" stroke-linecap="round" stroke-linejoin="round"/><text x="150" y="288" text-anchor="middle" font-size="12" fill="#465652">REAR</text></svg></div><p class="hint">All five values (x, y, z, yaw, pitch) are exchanged. Sensor IDs and physical wiring stay unchanged. Save to flash after checking the table.</p>';
  box.appendChild(group);
  for(let i=0;i<4;i++){
    const b=document.createElement('button');b.type='button';b.id='mountChip'+i;b.className='mountChip';b.dataset.sensor=i;b.style.setProperty('--chip',['#bd3b3b','#237d43','#2868b8','#956600'][i]);b.innerHTML='<span class="mountArrow" aria-hidden="true">↑</span><strong>S'+i+'</strong><span>'+(i<2?'main':'node')+'</span>';$('mountMap').appendChild(b);attachMountPointer(b,i);
  }
}
(function buildUI(){
  const box=$('cfgBox'),bar=document.createElement('div');bar.className='bar';const i2c=input('i2c',1,50000,1000000);i2c.setAttribute('list','i2cl');bar.append(lab('I²C Hz',i2c),lab('Ranging Hz',input('hz',1,1,15)),lab('Mirror L/R',select('colS',[[-1,'col0 = left'],[1,'col0 = right']])),lab('Rows',select('rowS',[[1,'row0 = top'],[-1,'row0 = bottom']])));box.appendChild(bar);
  buildMountMap(box);
  const wrap=document.createElement('div');wrap.className='tableScroll';const table=document.createElement('table');table.innerHTML='<tr><th>Sensor</th><th>x (m)</th><th>y (m)</th><th>z (m)</th><th>Yaw (°)</th><th>Pitch (°)</th></tr>';
  for(let s=0;s<4;s++){const tr=table.insertRow();tr.insertCell().textContent='S'+s+(s<2?' main':' node');for(const f of ['x','y','z','yaw','pitch']){const angle=f==='yaw'||f==='pitch',e=input('m'+s+f,'any',angle?-360:-5,angle?(f==='yaw'?360:90):5);e.setAttribute('aria-label','Sensor '+s+' '+f);tr.insertCell().appendChild(e);}}wrap.appendChild(table);box.appendChild(wrap);
  const imuGroup=document.createElement('section');imuGroup.className='imuGroup';imuGroup.innerHTML='<h3>IMU mounting</h3><p class="hint">Chair axes: +x forward, +y left, +z up. Zero angles mean matching sensor axes. Positive yaw points sensor +x left, positive pitch points sensor +x up, positive roll points sensor +y up (for zero other angles). Rotation order: roll, then pitch, then yaw. Change while stationary; speed estimate resets.</p>';
  const imuBar=document.createElement('div');imuBar.className='bar';
  for(const [k,l,min,max] of [['imuYaw','Mount yaw (°)',-180,180],['imuPitch','Mount pitch (°)',-180,180],['imuRoll','Mount roll (°)',-180,180],['imuX','Offset x (m)',-2,2],['imuY','Offset y (m)',-2,2],['imuZ','Offset z (m)',-2,2]])imuBar.appendChild(lab(l,input(k,'any',min,max)));
  imuGroup.appendChild(imuBar);box.appendChild(imuGroup);
  const adv=document.createElement('div');adv.className='bar';
  const fields=[['chairW','Chair width (m)',.2,2],['chairL','Chair length (m)',.2,3],['margin','Margin (m)',0,1],['rowLo','First alarm row',0,7],['rowHi','Last alarm row',0,7],['maxMm','Maximum range (mm)',100,4000],['startS','Path start (m)',0,2],['vMin','Minimum speed (m/s)',.01,1],['rMin','Minimum turn radius (m)',.2,5],['lookT','Lookahead time (s)',.5,6],['lookMin','Min lookahead (m)',.5,6],['lookMax','Max lookahead (m)',.5,8],['lvl3','Level 3 (m)',.1,5],['lvl2','Level 2 (m)',.1,5],['lvl1','Level 1 (m)',.1,5]];
  for(const [k,l,min,max] of fields)adv.appendChild(lab(l,input(k,['rowLo','rowHi','maxMm'].includes(k)?1:'any',min,max)));box.appendChild(adv);
  for(let s=0;s<4;s++){const b=document.createElement('div');b.innerHTML='<strong>Sensor '+s+'</strong><div class="grid" id="grid'+s+'"></div>';$('grids').appendChild(b);for(let z=0;z<64;z++){const c=document.createElement('div');c.className='cell';c.textContent='—';$('grid'+s).appendChild(c);}}
  syncInputs();
})();
$('bMountDefaults').onclick=()=>{
  if(!cfgReady||socketState!=='open'||CFG.mountOps!==1||!confirm('Restore the corrected mount positions and col0=left / row0=bottom? Keep the wheelchair stationary. Save to flash separately.'))return;
  layoutCommand('M',mountDefaults);
};
for(const e of document.querySelectorAll('[data-cmd]'))e.onclick=()=>{const cmd=e.dataset.cmd;if(cmd==='X'&&!confirm('Erase saved settings and reboot the controller?'))return;if(cmd==='B'&&!confirm('Reinitialize ToF sensors? Live detection will be interrupted.'))return;if(cmd==='Z'&&!confirm('Reset firmware position and speed estimates?'))return;if(send(cmd)){$('cmdNote').textContent=cmd==='W'&&CFG.mountOps===1?'Saving settings; waiting for flash result.':'Command '+cmd+' sent; no completion acknowledgement.';if(['B','X','Z'].includes(cmd))resetFloor();}else $('cmdNote').textContent='Disconnected; command not sent.';};
for(const k of Object.keys(local))$(k).onchange=e=>{const el=e.target,v=k==='floorOn'?el.checked:Number(el.value);if(k!=='floorOn'&&(el.value===''||!finite(v)||!el.checkValidity())){el.value=local[k];return;}const test={...local,[k]:v};if(!(test.ringNear<test.ringMid&&test.ringMid<test.ringFar)){el.value=local[k];return;}local[k]=v;if(k.startsWith('floor'))resetFloor();dirty=true;};
$('resetFloor').onclick=()=>resetFloor();
$('bCsvClr').onclick=()=>{rows=[];t0=Date.now();$('rows').textContent='0 frames logged';};
$('bCsv').onclick=()=>{if(!rows.length)return;const header='ms,sensor,'+Array.from({length:64},(_,i)=>'z'+i).join(','),body=rows.map(r=>r[0]+','+r[1]+','+r[2].join(',')).join('\n');const a=document.createElement('a');a.href=URL.createObjectURL(new Blob([header+'\n'+body],{type:'text/csv'}));a.download='tof_quad_user_log.csv';a.click();setTimeout(()=>URL.revokeObjectURL(a.href),1000);};
function updateDev(t,m,h){
  const age=s=>Number.isFinite(seen[s])?Math.round(t-seen[s])+' ms':'never';
  $('diag').textContent='Status: '+h.text+'\nWebSocket: '+socketState+' | state age: '+(Number.isFinite(stateAt)?Math.round(t-stateAt)+' ms':'never')+'\nNode: '+(S.node===null?'unknown':S.node?'up':'offline')+' | IMU health: '+(S.imu===null?'not transmitted':S.imu?'OK':'error')+' | Fall: '+(S.fall===null?'not transmitted':S.fall?'detected':'no flag')+'\nFrame age: '+seen.map((_,s)=>'S'+s+' '+age(s)).join(' | ')+'\nLast frame gap: '+gaps.map(x=>Math.round(x)+' ms').join(' | ')+'\nFirmware ToF errors: '+S.err+' | v: '+S.v.toFixed(2)+' m/s | w: '+S.w.toFixed(3)+' rad/s\nFirmware clearance: '+(S.clr>90?'none':S.clr.toFixed(2)+' m')+' | level '+S.lvl+'\nBrowser clearance: '+(Number.isFinite(m.clearance)?m.clearance.toFixed(2)+' m':'none')+' | level '+m.lvl+'\nProjected points: '+m.points.length+' | suppressed floor zones: '+m.filtered+'\nNo packet sequence numbers; gaps are estimates, not measured packet loss.\nPhysical ESP32 buzzer is independent of browser mute/filter.';
  const im=S.imuData,fmt=(a,scale=1)=>a?a.map(v=>(v*scale).toFixed(3)).join(', '):'unavailable';
  if(im&&t-stateAt<=350){$('diag').textContent+='\nIMU report age (rotation, gyro, accel) ms: '+(im.ia?im.ia.join(', '):'unavailable')+'\nChair acceleration x/y/z (m/s²): '+fmt(im.a)+'\nChair gyro x/y/z (rad/s): '+fmt(im.g)+'\nChair roll/pitch/yaw (°): '+fmt(im.rpy,180/Math.PI)+'\nRaw sensor acceleration (m/s²): '+fmt(im.ar)+'\nRaw sensor gyro (rad/s): '+fmt(im.gr)+'\nSensor quaternion w/x/y/z: '+fmt(im.q)+'\nWindow peaks: off-axis gyro (rad/s), acceleration (m/s²): '+fmt(im.pk);}
  $('rows').textContent=rows.length+' frames logged';if($('raw').open)for(let s=0;s<4;s++){const cells=$('grid'+s).children;for(let z=0;z<64;z++){const m=dist[s][z],fresh=isFresh(s,t),c=cells[z];c.textContent=fresh&&m>=0?m:'—';c.className='cell'+(!fresh||m<0?' invalid':floor[s][z].filtered?' floor':'');}}
}
let lastDraw=-Infinity,lastDev=-Infinity;
function tick(t){
  // Timed refresh is needed even without incoming packets to remove stale returns and warnings.
  if(t-lastDraw>=50){lastDraw=t;const h=health(t);model=evaluate(t);showHealth(h);showPath(model,h);render(model,h);
    const canWarn=!['lost','wait','imu','fall'].includes(h.key)&&t-stateAt<=350;beep(t,canWarn?model.lvl:0);
    if(dev.open&&t-lastDev>=200){lastDev=t;updateDev(t,model,h);}}
  requestAnimationFrame(tick);
}
window.addEventListener('resize',resize);document.addEventListener('visibilitychange',()=>{if(document.hidden)stopSound();else{dirty=true;unstableUntil=now()+1500;}});
resize();connect();requestAnimationFrame(tick);
</script>
</body>
</html>
)USERPAGE";
