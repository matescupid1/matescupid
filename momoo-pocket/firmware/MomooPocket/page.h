#pragma once
const char PAGE[] PROGMEM = R"HTML(<!doctype html><html lang=en><head><meta charset=utf-8><meta name=viewport content="width=device-width,initial-scale=1"><title>Momoo Pocket</title>
<style>body{font-family:system-ui,sans-serif;margin:0 auto;max-width:560px;padding:14px;background:#fff5fa;color:#33202b}h1{margin:0;color:#b8326f;font-size:26px}h2{font-size:16px;margin:0 0 8px}
button{font:inherit;padding:11px 14px;margin:3px;border:1px solid #e6bfd1;border-radius:12px;background:#fff;color:#33202b;touch-action:manipulation}.go{background:#b8326f;color:#fff;border-color:#b8326f}
.s{background:#fff;border:1px solid #f2d6e2;border-radius:14px;padding:12px;margin:12px 0}small,.n{color:#7a5668;font-size:14px}table{width:100%;border-collapse:collapse}td{padding:4px 2px;border-top:1px solid #f7e6ee}
.pad{display:grid;grid-template-columns:repeat(3,1fr);gap:6px}.pad button{margin:0;padding:16px 4px}input{font:inherit;padding:9px;border:1px solid #e6bfd1;border-radius:10px;width:100%;box-sizing:border-box;margin:3px 0 8px}
#warn{background:#ffe9c7;border-radius:12px;padding:10px;display:none}summary{font-weight:600;cursor:pointer}</style></head><body>
<h1>Momoo Pocket</h1><small id=st>connecting...</small><p id=warn></p>
<div class=s><h2>Drive</h2><div class=pad><button onclick="d(.6,1)">Curve left</button><button onclick="d(1,0)">Forward</button><button onclick="d(.6,-1)">Curve right</button>
<button onclick="d(0,1)">Turn left</button><button class=go onclick="d(0,0)">Stop</button><button onclick="d(0,-1)">Turn right</button><span></span><button onclick="d(-.8,0)">Back</button></div><small>Each press walks for 4 seconds.</small></div>
<div class=s><h2>Skills</h2><span id=sk></span></div>
<div class=s><h2>Practise walking</h2><p class=n>Put Momoo facing a wall, 30-100 cm away, with free floor behind it. It walks to the wall and back, tries small changes and keeps what works better on your floor.</p>
<button class=go onclick="c('practise',1)">Start practising</button><button onclick="c('practise',0)">Stop</button><p class=n id=pr></p></div>
<div class=s><h2>What Momoo thinks you like</h2><p class=n>Pat its head after a trick and it will do that one more often.</p><table id=q></table></div>
<details class=s><summary>Set-up</summary><h2 style="margin-top:12px">1. Servos</h2><p class=n>Press Test. If the part moves the other way than it says, press Flip. Then use - and + until Momoo stands straight.</p><table id=tr></table><button onclick="c('limp',1)">Servos off</button><button onclick="c('limp',0)">Servos on</button>
<h2 style="margin-top:14px">2. Tilt sensor</h2><p class=n>Stand Momoo on a flat table and press A. Then hold it tipped forward onto its toes, about 30 degrees, and press B.</p><button onclick="c('calA')">A: standing</button><button onclick="c('calB')">B: tipped forward</button><p class=n id=tilt></p>
<h2 style="margin-top:14px">After a fall</h2><p class=n>Getting up needs free space around Momoo. Turn it off when Momoo stands on a table: it can roll over the edge.</p><button onclick="c('getup',1)">Get up by itself</button><button onclick="c('getup',0)">Stay down</button>
<h2 style="margin-top:14px">3. Screen</h2><button onclick="c('flip_screen')">Turn the face upside down</button>
<h2 style="margin-top:14px">4. Home Wi-Fi and Hub (optional)</h2><p class=n>Lets Momoo hear, talk and learn new moves with the Hub on your laptop.</p>
<form onsubmit="w(event)"><label>Wi-Fi name<input id=ssid autocomplete=off></label><label>Wi-Fi password<input id=pw type=password autocomplete=off></label><label>Hub address<input id=hub placeholder="http://192.168.1.20:8766"></label><button class=go>Save and restart</button></form>
<h2>5. Start over</h2><button onclick="if(confirm('Forget what Momoo practised and likes? Servo set-up stays.'))c('reset')">Forget learning</button></details>
<script>
const $=i=>document.getElementById(i),post=(u,o)=>fetch(u,{method:'POST',body:new URLSearchParams(o)}).then(()=>setTimeout(s,250));
const c=(x,a,b)=>post('/cmd',{c:x,a:a??0,b:b??0}),d=(v,w)=>c('drive',v,w);
const w=e=>{e.preventDefault();post('/wifi',{ssid:$('ssid').value,pw:$('pw').value,hub:$('hub').value});alert('Saved. Momoo restarts now. Its own Wi-Fi stays on too.')};
const esc=t=>String(t).replace(/[&<>"']/g,m=>'&#'+m.charCodeAt(0)+';');let built='';
function s(){fetch('/status').then(r=>r.json()).then(j=>{
$('st').textContent=j.state+' · '+(j.dist<0?'nothing in front':j.dist.toFixed(0)+' cm in front')+' · '+(j.ip?'home Wi-Fi '+j.ip:'own Wi-Fi only')+' · '+(j.bat<0?'battery not measured':'battery about '+j.bat+'%')+' · chip '+j.temp+'°C';
let m=[];if(!j.oled)m.push('face screen');if(!j.imu)m.push('tilt sensor');if(!j.tof)m.push('distance sensor');if(!j.mic)m.push('microphone');
let t=m.length?'Not found: '+m.join(', ')+'. Check its wires.':!j.cal?'Tilt sensor not set up yet: open Set-up, step 2. Walking is locked until then.':'';if(j.hot)t='Momoo is too warm and rests for a while. '+t;if(j.dip)t='The power dipped and Momoo restarted: charge the battery, then check the big capacitor and the wires. '+t;if(j.blevel)t=(j.blevel>1?'Battery empty: switch Momoo off and charge it. ':'Battery low: charge me soon. ')+t;$('warn').textContent=t;$('warn').style.display=t?'block':'none';
$('tilt').textContent='Lean now: '+j.lean[0].toFixed(0)+'° forward, '+j.lean[1].toFixed(0)+'° to its left';
$('pr').textContent=j.trials?j.trials+' tries · best '+j.best.toFixed(1)+' cm/s · last '+j.last.toFixed(1)+' cm/s':'No tries yet.';
let key=j.skills.join()+j.tn.length;if(key!=built){built=key;$('sk').innerHTML=j.skills.map((n,i)=>'<button onclick="c(\'skill\','+i+')">'+esc(n.replaceAll('_',' '))+'</button>').join('');
$('tr').innerHTML=j.tn.map((n,i)=>'<tr><td>'+esc(n)+'<br><small>'+esc(j.th[i])+'</small><td><button onclick="c(\'test\','+i+')">Test</button><button onclick="c(\'flip\','+i+')">Flip</button><td style="white-space:nowrap"><button aria-label="minus" onclick="c(\'trim\','+i+',-1)">-</button><span id=t'+i+'></span><button aria-label="plus" onclick="c(\'trim\','+i+',1)">+</button>').join('')}
j.t.forEach((v,i)=>{let e=$('t'+i);if(e)e.textContent=' '+v+'° '});
$('q').innerHTML=j.q.map(x=>'<tr><td>'+esc(x[0].replaceAll('_',' '))+'<td><meter min=-0.5 max=1 value='+x[1]+'></meter><td><small>'+x[2]+' times</small>').join('');
}).catch(()=>$('st').textContent='not connected')}s();setInterval(s,1500)</script></body></html>)HTML";
