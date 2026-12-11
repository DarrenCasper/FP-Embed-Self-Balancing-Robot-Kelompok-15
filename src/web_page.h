// web_page.h - halaman web kontrol (slider PID, grafik sudut, tombol uji).
// Hanya dipakai bila USE_WIFI = 1 di main.cpp. Disajikan oleh ESP32 di http://192.168.4.1/
// Halaman ini memanggil: /d?from=N (data grafik) dan /c?c=<perintah> (kirim perintah).
#pragma once
#include <Arduino.h>

static const char PAGE[] PROGMEM = R"HTML(<!doctype html>
<html lang="en"><head><meta charset="utf-8">
<meta name="viewport" content="width=device-width,initial-scale=1">
<title>Balance Bot</title>
<style>
:root{--bg:#0f1218;--card:#181d27;--fg:#e8ecf3;--mut:#8b95a7;--ok:#3ecf8e;--warn:#f5b942;--bad:#ff5d5d;--acc:#4da3ff;--line:#2a3140}
*{box-sizing:border-box}
body{margin:0 auto;max-width:900px;background:var(--bg);color:var(--fg);font:15px system-ui,sans-serif;padding:12px 16px 40px}
h1{font-size:18px;margin:4px 0 10px}
h2{font-size:13px;margin:0 0 8px;color:var(--mut);font-weight:600;text-transform:uppercase;letter-spacing:.05em}
.card{background:var(--card);border:1px solid var(--line);border-radius:12px;padding:12px;margin-bottom:12px}
.row{display:flex;flex-wrap:wrap;gap:8px;align-items:center}
.chip{padding:4px 10px;border-radius:999px;border:1px solid var(--line);font-weight:600}
.chip.on{background:#1d5c3f;border-color:#2c8a5e}
.big{font-size:22px;font-weight:700;font-variant-numeric:tabular-nums}
.mut{color:var(--mut);font-size:13px}
button{background:#232a38;color:var(--fg);border:1px solid var(--line);border-radius:8px;padding:10px 12px;font:inherit;cursor:pointer;min-height:44px}
button:active{filter:brightness(1.3)}
button.go{background:#1d5c3f;border-color:#2c8a5e}
button.stop{background:#6b2424;border-color:#a33}
button.acc{background:#1e4a78;border-color:#2f6fb0}
.sl{margin:10px 0}
.sl label{display:flex;justify-content:space-between;margin-bottom:4px}
input[type=range]{width:100%;height:32px;accent-color:var(--acc)}
canvas{width:100%;height:auto;display:block;background:#10141c;border-radius:8px}
.verdict{font-size:18px;font-weight:700;margin-bottom:4px}
.good{color:var(--ok)}.meh{color:var(--warn)}.bad{color:var(--bad)}
details{margin-top:6px}summary{cursor:pointer;color:var(--mut)}
ol{margin:6px 0 0 18px;padding:0;color:var(--mut);line-height:1.5}
</style></head><body>
<h1>Balance Bot <span id="conn" class="mut">connecting…</span></h1>

<div class="card"><div class="row">
<span id="state" class="chip">…</span>
<span class="mut">angle</span><span id="angle" class="big">–</span>
<span class="mut">rate</span><span id="rate" class="big">–</span>
</div></div>

<div class="card"><h2>Controls</h2><div class="row">
<button class="go" data-c="g">Arm</button>
<button class="stop" data-c="x">Stop</button>
<button class="acc" data-c="T">Auto-tune</button>
<button id="btnAuto">Auto-arm</button>
<button id="btnTrim">Auto-trim</button>
<button id="btnKal">Kalman filter</button>
<button data-c="t0">Target = 0</button>
<button data-c="z">Target = now</button>
</div></div>

<div class="card"><h2>Drive (hold a button or use the arrow keys)</h2><div class="row">
<button data-d="F">▲ Forward</button><button data-d="B">▼ Back</button>
<button data-d="L">◀ Left</button><button data-d="R">▶ Right</button><button data-c="S">■ Stop</button>
</div><div class="mut">It stops by itself 0.6 s after you let go. Arm the robot first.</div></div>

<div class="card"><h2>Tuning</h2><button data-c="Z">Load balance baseline</button><div id="sliders"></div></div>

<div class="card"><h2>Is it damped?</h2>
<div id="verdict" class="verdict">…</div>
<div id="vdetail" class="mut"></div>
<canvas id="g1" width="800" height="240"></canvas>
<div class="mut" style="margin-top:4px">Blue = angle, grey = target, dots = swing peaks. Last 8 seconds.</div>
<canvas id="g2" width="800" height="110" style="margin-top:8px"></canvas>
<div class="mut" style="margin-top:4px">Motor command (-255 to 255).</div>
</div>

<div class="card"><h2>Tests (wheels lifted)</h2><div class="row">
<button data-c="f">Wheels forward</button>
<button data-c="b">Wheels backward</button>
<button id="btnCal">Find min power</button>
<button data-c="u">Flip left wheel</button>
<button data-c="U">Flip right wheel</button>
<button data-c="r">Reset all settings</button>
</div>
<details><summary>Suggested order</summary><ol>
<li>Wheels forward / backward: both wheels must spin the way the robot leans, equally strong. Flip a wheel if not.</li>
<li>Find min power: press it, then press it again the moment both wheels turn.</li>
<li>Hold the robot upright and press Arm. The target finds the balance point by itself.</li>
<li>Press Auto-tune for starting gains, then fine-tune with the sliders until the verdict says "Damped".</li>
</ol></details></div>

<script>
const $=id=>document.getElementById(id);
const css=getComputedStyle(document.documentElement);
const col=n=>css.getPropertyValue(n).trim();
const C={fg:col('--fg'),mut:col('--mut'),acc:col('--acc'),ok:col('--ok'),warn:col('--warn'),bad:col('--bad'),line:col('--line')};
const WIN=400, HZ=50;
let head=0, buf=[], st={armed:0}, drag={}, peaksView=[];
const SL=[['Kp','p',0,120,0.5,'Kp (reaction strength)'],['Kd','d',0,10,0.05,'Kd (damping)'],
 ['Ki','i',0,3,0.01,'Ki (drift removal)'],['target','t',-15,15,0.1,'Target angle (deg)'],
 ['tol','D',0,5,0.1,'Tolerance around target (deg)'],
 ['cat','C',0,25,0.5,'Catch boost: lean where boost starts (deg, 0 = off)'],
 ['min','m',0,200,1,'Min motor power (both motors)'],
 ['max','M',60,255,1,'Max motor power'],['catp','W',100,255,5,'Catch boost power'],
 ['lean','E',0,3,0.1,'Drive: extra lean when going forward/back (deg)'],['turn','Q',0,150,5,'Drive: turn strength (PWM difference)'],
 ['yaw','y',-5,5,0.1,'Straight-line yaw hold (signed, 0 = off)'],['kv','v',-300,300,5,'Speed damping Kv (experimental, 0 = off)'],
 ['kr','N',0.01,2,0.01,'Kalman noise R (higher = smoother, slower)'],
 ['slew','G',0,4000,50,'Soft start: max power ramp (PWM/s, 0 = off)'],['spow','X',1,3,0.1,'Gentle curve for small errors (1 = linear)'],
 ['kick','J',0,255,5,'Reversal kick power (when the tilt flips side, 0 = off)'],['kms','j',0,300,10,'Reversal kick length (ms)'],
 ['band','O',0,100,1,'PID deadband: demand below this = no power']];
const dec=step=>step<0.1?2:(step<1?1:0);

function send(c){return fetch('/c?c='+encodeURIComponent(c)).catch(()=>{});}

const box=$('sliders');
SL.forEach(([key,cmd,min,max,step,label])=>{
  const d=document.createElement('div');d.className='sl';
  d.innerHTML='<label><span>'+label+'</span><b>–</b></label><input type="range" min="'+min+'" max="'+max+'" step="'+step+'" value="'+min+'">';
  box.appendChild(d);
  const s=d.querySelector('input'),v=d.querySelector('b');
  s.dataset.key=key;
  s.addEventListener('input',()=>{drag[key]=Date.now();v.textContent=(+s.value).toFixed(dec(step));});
  s.addEventListener('change',()=>{send(cmd+s.value);drag[key]=Date.now()+500;});
});

document.querySelectorAll('button[data-c]').forEach(b=>b.addEventListener('click',()=>{
  const c=b.dataset.c;
  if(c==='r'&&!confirm('Erase all saved settings and restart the robot?'))return;
  if(c==='Z'&&st.armed){alert('Stop the robot before loading the balance baseline.');return;}
  send(c);
}));
const held=new Set();let driveTimer=null;
function driveTick(){held.forEach(c=>send(c));if(!held.size){clearInterval(driveTimer);driveTimer=null;send('S');}}
function press(c){if(held.has(c))return;held.add(c);send(c);if(!driveTimer)driveTimer=setInterval(driveTick,150);}
function release(c){held.delete(c);}
document.querySelectorAll('button[data-d]').forEach(b=>{const c=b.dataset.d;
  b.addEventListener('pointerdown',e=>{e.preventDefault();b.setPointerCapture(e.pointerId);press(c);});
  ['pointerup','pointercancel'].forEach(ev=>b.addEventListener(ev,()=>release(c)));});
const KEYS={ArrowUp:'F',ArrowDown:'B',ArrowLeft:'L',ArrowRight:'R'};
addEventListener('keydown',e=>{if(KEYS[e.key]&&e.target.tagName!=='INPUT'){e.preventDefault();press(KEYS[e.key]);}});
addEventListener('keyup',e=>{if(KEYS[e.key])release(KEYS[e.key]);});
$('btnAuto').addEventListener('click',()=>send(st.auto?'a0':'a1'));
$('btnTrim').addEventListener('click',()=>send(st.trim?'A0':'A1'));
$('btnKal').addEventListener('click',()=>send(st.kal?'K0':'K1'));
$('btnCal').addEventListener('click',()=>send(st.cal?'k':'c'));

function median(a){const s=[...a].sort((x,y)=>x-y);return s[Math.floor(s.length/2)];}

function analyze(){
  const el=$('verdict'),det=$('vdetail');
  peaksView=[];
  const set=(t,cls,d)=>{el.textContent=t;el.className='verdict '+cls;det.textContent=d;};
  if(!st.armed){set('Not balancing','','Arm the robot to see whether the swing is damped.');return;}
  const n=Math.min(buf.length,300);
  if(n<100){set('Collecting data…','','');return;}
  const off=buf.length-n;
  const a=buf.slice(-n).map(s=>s.a-s.t);
  const peaks=[];let sign=0,amp=0,idx=0;
  for(let i=0;i<a.length;i++){
    const v=a[i];
    if(Math.abs(v)<0.15)continue;
    const sg=v>0?1:-1;
    if(sg!==sign){if(sign!==0)peaks.push({amp,idx});sign=sg;amp=Math.abs(v);idx=i;}
    else if(Math.abs(v)>amp){amp=Math.abs(v);idx=i;}
  }
  if(peaks.length)peaks.shift(); // first segment is cut off by the window edge
  peaksView=peaks.map(p=>({i:p.idx+off,v:a[p.idx]}));
  const biggest=peaks.reduce((m,p)=>Math.max(m,p.amp),0);
  if(peaks.length<3||biggest<1.0){
    set('Holding steady','good','Swings stay under 1 degree. Nothing to damp.');return;
  }
  const ratios=[],halves=[];
  for(let i=0;i<peaks.length-1;i++){ratios.push(peaks[i+1].amp/peaks[i].amp);halves.push((peaks[i+1].idx-peaks[i].idx)/HZ);}
  const r=median(ratios);
  const T=2*halves.reduce((x,y)=>x+y,0)/halves.length;
  const info='Swing size '+biggest.toFixed(1)+'°, period '+T.toFixed(2)+' s, each swing is '+(r*100).toFixed(0)+'% of the one before.';
  if(r<0.85){
    const dl=2*Math.log(1/r),z=dl/Math.sqrt(4*Math.PI*Math.PI+dl*dl);
    set('Damped: the swing dies out','good',info+' Damping ratio about '+z.toFixed(2)+(z<0.3?' (could use a bit more Kd).':' (good).'));
  }else if(r<=1.15){
    set('Not damped: steady swing','meh',info+' Raise Kd or lower Kp.');
  }else{
    set('Growing: unstable','bad',info+' Raise Kd, lower Kp, or check the wheel direction.');
  }
}

function draw(){
  const cv=$('g1'),c=cv.getContext('2d'),W=cv.width,H=cv.height;
  c.clearRect(0,0,W,H);
  const N=buf.length;if(N<2)return;
  let m=8;for(const s of buf)m=Math.max(m,Math.abs(s.a),Math.abs(s.t));
  m=Math.ceil(m*1.1);
  const off=WIN-N,x=i=>(i+off)*W/(WIN-1),y=v=>H/2-v/m*(H/2-12);
  c.font='12px system-ui';c.lineWidth=1;
  [-m/2,0,m/2].forEach(g=>{c.strokeStyle=C.line;c.beginPath();c.moveTo(0,y(g));c.lineTo(W,y(g));c.stroke();
    c.fillStyle=C.mut;c.fillText(g.toFixed(0)+'°',4,y(g)-3);});
  c.strokeStyle=C.mut;c.lineWidth=1.5;c.beginPath();
  buf.forEach((s,i)=>{i?c.lineTo(x(i),y(s.t)):c.moveTo(x(i),y(s.t));});c.stroke();
  c.strokeStyle=C.acc;c.lineWidth=2;c.beginPath();
  buf.forEach((s,i)=>{i?c.lineTo(x(i),y(s.a)):c.moveTo(x(i),y(s.a));});c.stroke();
  c.fillStyle=C.warn;
  peaksView.forEach(p=>{const s=buf[p.i];if(!s)return;c.beginPath();c.arc(x(p.i),y(s.t+p.v),4,0,7);c.fill();});
  const g2=$('g2'),d=g2.getContext('2d'),w=g2.width,h=g2.height;
  d.clearRect(0,0,w,h);
  const y2=v=>h/2-v/255*(h/2-6);
  d.strokeStyle=C.line;d.beginPath();d.moveTo(0,y2(0));d.lineTo(w,y2(0));d.stroke();
  d.strokeStyle=C.ok;d.lineWidth=1.5;d.beginPath();
  buf.forEach((s,i)=>{const X=(i+off)*w/(WIN-1);i?d.lineTo(X,y2(s.m)):d.moveTo(X,y2(s.m));});d.stroke();
}

function render(){
  $('state').textContent=st.cal?'CALIBRATING':st.tuning?'TUNING':st.armed?'BALANCING':st.pending?'WAITING TO RETUNE':'STOPPED';
  $('state').className='chip'+(st.armed?' on':'');
  const last=buf[buf.length-1];
  if(last){$('angle').textContent=last.a.toFixed(1)+'°';$('rate').textContent=last.r.toFixed(0)+'°/s';}
  $('btnAuto').textContent='Auto-arm: '+(st.auto?'ON':'OFF');
  $('btnKal').textContent='Noise filter: '+(st.kal?'Kalman':'complementary');
  $('btnTrim').textContent='Auto-trim target: '+(st.trim?'ON':'OFF (target stays put)');
  $('btnCal').textContent=st.cal?'Wheels are turning: save':'Find min power';
  const vals={Kp:st.Kp,Kd:st.Kd,Ki:st.Ki,target:st.target,tol:st.tol,cat:st.cat,min:st.min,max:st.max,catp:st.catp,lean:st.lean,turn:st.turn,yaw:st.yaw,kv:st.kv,kr:st.kr,slew:st.slew,spow:st.spow,kick:st.kick,kms:st.kms,band:st.band};
  SL.forEach(([key,,,,step])=>{
    if(drag[key]&&Date.now()<drag[key]+1000)return;
    const s=document.querySelector('input[data-key="'+key+'"]');
    if(!s||isNaN(vals[key]))return;
    s.value=vals[key];s.parentNode.querySelector('b').textContent=(+vals[key]).toFixed(dec(step));
  });
  analyze();draw();
}

async function poll(){
  try{
    const r=await fetch('/d?from='+head,{cache:'no-store'});
    const lines=(await r.text()).trim().split('\n');
    const h=lines[0].split(',');
    const nh=+h[0];
    if(nh<head)buf=[];
    st={armed:+h[1],tuning:+h[2],auto:+h[3],Kp:+h[4],Ki:+h[5],Kd:+h[6],min:+h[7],max:+h[8],
        target:+h[9],pending:+h[12],cal:+h[13],tol:+h[14],trim:+h[17],cat:+h[18],minR:+h[19],catp:+h[20],lean:+h[21],turn:+h[22],yaw:+h[23],kv:+h[24],kal:+h[25],kr:+h[26],slew:+h[27],spow:+h[28],kick:+h[29],kms:+h[30],band:+h[31]};
    for(let i=1;i<lines.length;i++){const p=lines[i].split(',');buf.push({a:p[0]/100,t:p[1]/100,r:p[2]/10,m:+p[3]});}
    if(buf.length>WIN)buf.splice(0,buf.length-WIN);
    head=nh;
    $('conn').textContent='connected';
    render();
  }catch(e){$('conn').textContent='no link';}
  setTimeout(poll,120);
}
poll();
</script></body></html>)HTML";
