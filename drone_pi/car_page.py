"""
Phone page for car_mission.py (served by web_status.WebStatus(page=PAGE)).
Light, high-contrast theme for sunlight; no web fonts or CDNs (the drone's own Wi-Fi has no internet).
Reads /api/state every 0.4 s: state, the GUIDED plan, telemetry, a top-down map of the car, and the event log.
"""

PAGE = r"""<!doctype html><html lang="en"><head><meta charset="utf-8">
<meta name="viewport" content="width=device-width, initial-scale=1"><title>Car follow</title>
<style>
:root{
 --bg:#f3efe6; --panel:#fffdf8; --ink:#1b1f24; --muted:#6b6f76; --line:#e3dccd;
 --accent:#e8590c; --ok:#2b8a3e; --warn:#d9480f; --bad:#c92a2a; --info:#1864ab; --pilot:#7048e8;
}
*{box-sizing:border-box}
html{-webkit-text-size-adjust:100%;text-size-adjust:100%}
body{margin:0;background:var(--bg);color:var(--ink);font:15px/1.4 system-ui,-apple-system,"Segoe UI",Roboto,sans-serif;
 overflow-wrap:anywhere}
/* grid/flex children default to min-width:auto and grow to their longest unbreakable word (e.g. a D-Bus path in
   the log), which widened the whole page on phones; min-width:0 lets them shrink and wrap instead */
main>div,.card,.two>*,.grid>*,.tile,.net>*{min-width:0}
.num{font-variant-numeric:tabular-nums}
header{position:sticky;top:0;z-index:5;display:flex;flex-wrap:wrap;align-items:center;gap:8px;
 padding:10px 16px;background:var(--ink);color:#fff}
header h1{font-size:16px;margin:0 8px 0 0;letter-spacing:.02em}
header h1 b{color:var(--accent)}
.pill{border-radius:999px;padding:4px 12px;font-weight:700;font-size:14px;background:#495057;color:#fff}
.chip{border-radius:999px;padding:3px 10px;font-size:13px;background:#2c3138;color:#dee2e6}
.chip.armed{background:var(--bad);color:#fff}
.dot{width:10px;height:10px;border-radius:50%;background:#868e96;display:inline-block;margin-right:6px}
.dot.on{background:#51cf66}
.spacer{flex:1}
main{display:grid;gap:14px;padding:14px 16px 96px;max-width:1200px;margin:0 auto}
@media(min-width:900px){main{grid-template-columns:minmax(0,1.35fr) minmax(0,1fr)}}
.card{background:var(--panel);border:1px solid var(--line);border-radius:14px;padding:14px}
.card h2{margin:0 0 10px;font-size:13px;text-transform:uppercase;letter-spacing:.08em;color:var(--muted)}
.video{padding:0;overflow:hidden;background:#000}
.video img{display:block;width:100%;aspect-ratio:16/9;object-fit:contain}
.dry{display:none;background:#fff3bf;color:#5c3c00;border:1px solid #ffd43b;border-radius:10px;padding:8px 12px;
 font-weight:600;margin-bottom:10px}
.plan{border-left:6px solid var(--accent)}
.plan ol{margin:0;padding-left:20px}.plan li{margin:6px 0}
.now{font-size:16px;font-weight:600;margin:0}
.grid{display:grid;grid-template-columns:repeat(auto-fit,minmax(min(110px,100%),1fr));gap:8px}
.tile{border:1px solid var(--line);border-radius:10px;padding:8px 10px;background:#fff}
.tile .k{font-size:12px;color:var(--muted)} .tile .v{font-size:clamp(15px,4.6vw,18px);font-weight:700}
.two{display:grid;gap:14px;grid-template-columns:minmax(0,1fr)}
@media(min-width:560px){.two{grid-template-columns:220px minmax(0,1fr)}}
svg{width:100%;max-width:220px;height:auto;display:block;margin:0 auto}
.filters{display:flex;flex-wrap:wrap;gap:6px;margin-bottom:8px}
.filters button{border:1px solid var(--line);background:#fff;color:var(--ink);border-radius:999px;padding:5px 12px;
 font:inherit;font-size:13px;cursor:pointer}
.filters button[aria-pressed=true]{background:var(--ink);color:#fff;border-color:var(--ink)}
.log{list-style:none;margin:0;padding:0;max-height:420px;overflow:auto}
.log li{display:grid;grid-template-columns:44px 70px minmax(0,1fr);gap:8px;padding:6px 2px;
 border-bottom:1px solid var(--line);font-size:14px}
@media(max-width:460px){                     /* phones: time + kind on one line, the message full width below */
 .log li{grid-template-columns:auto auto 1fr;row-gap:2px}
 .log li>span:last-child{grid-column:1/-1}
}
.log .t{color:var(--muted)} .log .kind{font-size:11px;font-weight:700;text-transform:uppercase;letter-spacing:.06em;
 align-self:center;border-radius:6px;padding:2px 6px;text-align:center;color:#fff}
.k-state{background:var(--info)} .k-car{background:var(--ok)} .k-vehicle{background:var(--pilot)}
.k-warn{background:var(--warn)} .k-fc{background:#495057} .k-net{background:#0b7285}
.net{display:flex;flex-wrap:wrap;align-items:center;gap:10px}
.net .where{flex:1 1 180px;font-weight:600}
.net .where small{display:block;font-weight:400;color:var(--muted)}
.netbtn{border:2px solid #0b7285;background:#fff;color:#0b7285;border-radius:10px;padding:10px 16px;font:inherit;
 font-weight:700;cursor:pointer}
.netbtn:disabled{opacity:.45;cursor:not-allowed}
.netbtn:focus-visible{outline:3px solid var(--accent);outline-offset:2px}
.empty{color:var(--muted);font-style:italic}
footer{position:fixed;left:0;right:0;bottom:0;z-index:5;display:flex;gap:10px;align-items:center;padding:10px 16px;
 background:rgba(255,253,248,.96);border-top:1px solid var(--line)}
.land{border:0;border-radius:12px;background:var(--bad);color:#fff;font:inherit;font-weight:800;font-size:18px;
 padding:14px 28px;cursor:pointer;min-width:140px}
.land:focus-visible,.filters button:focus-visible{outline:3px solid var(--accent);outline-offset:2px}
#msg{color:var(--muted);font-size:14px}
</style></head><body>
<header>
 <h1>Car <b>follow</b></h1>
 <span class="pill" id="state">–</span>
 <span class="chip" id="mode">mode –</span>
 <span class="chip" id="armed">disarmed</span>
 <span class="spacer"></span>
 <span class="chip num"><span class="dot" id="link"></span><span id="linktxt">Pixhawk</span></span>
 <span class="chip num" id="fps">– FPS</span>
</header>
<main>
 <div style="display:grid;gap:14px">
  <section class="card video"><img src="/stream.mjpg" alt="Down camera with the car box and the command arrow"></section>
  <section class="card">
   <h2>Where the car is</h2>
   <div class="two">
    <svg id="map" viewBox="-110 -80 220 160" role="img" aria-label="Top-down map: drone at the centre, car dot, command arrow">
     <rect id="foot" x="-100" y="-56" width="200" height="112" rx="6" fill="#f8f4ea" stroke="#d6ccb8" stroke-dasharray="4 3"/>
     <line x1="-8" y1="0" x2="8" y2="0" stroke="#1b1f24" stroke-width="2"/>
     <line x1="0" y1="-8" x2="0" y2="8" stroke="#1b1f24" stroke-width="2"/>
     <text x="0" y="-64" text-anchor="middle" font-size="11" fill="#6b6f76">nose ↑</text>
     <line id="arrow" x1="0" y1="0" x2="0" y2="0" stroke="#1864ab" stroke-width="4" stroke-linecap="round"/>
     <circle id="car" cx="0" cy="0" r="9" fill="#e8590c" stroke="#fff" stroke-width="2" visibility="hidden"/>
    </svg>
    <div class="grid">
     <div class="tile"><div class="k" id="altk">height</div><div class="v num" id="alt">–</div></div>
     <div class="tile"><div class="k" id="fwdk">car ahead/behind</div><div class="v num" id="fwd">–</div></div>
     <div class="tile"><div class="k" id="rightk">car right/left</div><div class="v num" id="right">–</div></div>
     <div class="tile"><div class="k">car speed</div><div class="v num" id="cspd">–</div></div>
     <div class="tile"><div class="k">command m/s (fwd, right)</div><div class="v num" id="cmd">–</div></div>
     <div class="tile"><div class="k">climb</div><div class="v num" id="vz">–</div></div>
    </div>
   </div>
  </section>
 </div>
 <div style="display:grid;gap:14px;align-content:start">
  <section class="card plan">
   <div class="dry" id="dry">DRY RUN: decisions only, nothing is sent to the Pixhawk.</div>
   <h2>In GUIDED it will</h2>
   <ol id="plan"><li class="empty">waiting for the drone…</li></ol>
  </section>
  <section class="card"><h2>Right now</h2><p class="now" id="now">–</p></section>
  <section class="card">
   <h2>Wi-Fi</h2>
   <div class="net">
    <div class="where" id="netwhere">checking…<small id="nethint"></small></div>
    <button class="netbtn" id="netbtn" disabled>–</button>
   </div>
  </section>
  <section class="card">
   <h2>Event log</h2>
   <div class="filters" role="group" aria-label="Filter events">
    <button data-f="all" aria-pressed="true">All</button><button data-f="state" aria-pressed="false">Mission</button>
    <button data-f="car" aria-pressed="false">Car</button><button data-f="vehicle" aria-pressed="false">Mode / arm</button>
    <button data-f="warn" aria-pressed="false">Warnings</button><button data-f="fc" aria-pressed="false">Pixhawk</button>
    <button data-f="net" aria-pressed="false">Wi-Fi</button>
   </div>
   <ul class="log" id="log" aria-live="polite"><li class="empty">no events yet</li></ul>
  </section>
 </div>
</main>
<footer><button class="land" id="land">LAND</button><span id="msg" role="status"></span></footer>
<script>
const $=id=>document.getElementById(id);
const COL={IDLE:'#868e96',TAKEOFF:'#1864ab',SEARCH:'#e67700',FOLLOW:'#2b8a3e',LOST:'#d9480f',PILOT:'#7048e8',LAND:'#c92a2a'};
const NAMES={state:'mission',car:'car',vehicle:'mode/arm',warn:'warning',fc:'pixhawk',net:'wi-fi'};
let netTarget=null;
function drawNet(s){
 const n=s.network, w=$('netwhere'), b=$('netbtn');
 if(!n||n.mode==='unknown'){w.firstChild.textContent='Wi-Fi status unknown';b.disabled=true;b.textContent='–';return;}
 w.firstChild.textContent = n.mode==='ap' ? 'Drone Wi-Fi “'+n.ssid+'” at '+n.ip
                        : n.mode==='client' ? 'Normal Wi-Fi “'+n.ssid+'” at '+n.ip : 'not connected';
 $('nethint').textContent = s.armed ? 'Wi-Fi can only change on the ground (disarmed).'
   : n.mode==='ap' ? 'Phones join the drone Wi-Fi. Switch to use the home/lab network instead.'
   : (n.ap_profile ? 'For the field: start the drone Wi-Fi before leaving range.' : 'No drone Wi-Fi set up yet: run sudo bash setup_ap.sh once.');
 netTarget = n.mode==='ap' ? 'client' : 'ap';
 b.textContent = netTarget==='client' ? 'Switch to normal Wi-Fi' : 'Start drone Wi-Fi';
 b.disabled = s.armed || (netTarget==='ap' && !n.ap_profile);
}
$('netbtn').onclick=async()=>{
 if(!netTarget) return;
 const text = netTarget==='client'
  ? 'Switch to normal Wi-Fi? This page disconnects. Join the same network as the drone and open its address on port 8000. If no saved network is in range, the drone Wi-Fi comes back after about 90 s.'
  : 'Start the drone Wi-Fi? This page disconnects. Join the drone Wi-Fi and open http://10.42.0.1:8000.';
 if(!confirm(text)) return;
 try{ const r=await fetch('/api/network',{method:'POST',headers:{'Content-Type':'application/json'},body:JSON.stringify({mode:netTarget})});
  $('msg').textContent=(await r.json()).msg; }catch(e){ $('msg').textContent='could not reach the drone'; }
};
const m=(v,u)=>v==null?'–':v.toFixed(2)+u;
const side=(id,v,pos,neg)=>{$(id+'k').textContent='car '+(v==null?pos+'/'+neg:(v>=0?pos:neg));
 $(id).textContent=v==null?'–':Math.abs(v).toFixed(2)+' m';};
const clock=t=>{t=Math.max(0,Math.floor(t));return String(Math.floor(t/60)).padStart(2,'0')+':'+String(t%60).padStart(2,'0');};
let events=new Map(), filter='all', lastKey='';
document.querySelectorAll('.filters button').forEach(b=>b.onclick=()=>{filter=b.dataset.f;
 document.querySelectorAll('.filters button').forEach(x=>x.setAttribute('aria-pressed',x===b));drawLog();});
function drawLog(){
 const ul=$('log'), list=[...events.values()].filter(e=>filter==='all'||e[1]===filter).reverse();
 ul.replaceChildren();
 if(!list.length){const li=document.createElement('li');li.className='empty';li.textContent='no events yet';ul.append(li);return;}
 for(const [t,kind,text] of list){
  const li=document.createElement('li'), a=document.createElement('span'), b=document.createElement('span'), c=document.createElement('span');
  a.className='t num';a.textContent=clock(t); b.className='kind k-'+kind;b.textContent=NAMES[kind]||kind; c.textContent=text;
  li.append(a,b,c); ul.append(li);
 }
}
function drawMap(s){
 const vm=s.view_m||[2,1.1], sc=200/Math.max(vm[0],vm[1]*200/112);    // px per metre
 const w=vm[0]*sc, h=vm[1]*sc, f=$('foot');
 f.setAttribute('x',-w/2);f.setAttribute('y',-h/2);f.setAttribute('width',w);f.setAttribute('height',h);
 const car=$('car');
 if(s.err_fwd!=null){car.setAttribute('cx',Math.max(-105,Math.min(105,s.err_right*sc)));
  car.setAttribute('cy',Math.max(-75,Math.min(75,-s.err_fwd*sc)));car.setAttribute('visibility','visible');}
 else car.setAttribute('visibility','hidden');
 const a=$('arrow'), k=sc*0.6;                                            // 0.6 m on the map per m/s
 a.setAttribute('x2',s.vy*k);a.setAttribute('y2',-s.vx*k);
}
async function tick(){
 try{
  const s=await (await fetch('/api/state',{cache:'no-store'})).json();
  if(!s.state) return;
  const p=$('state'); p.textContent=s.state; p.style.background=COL[s.state]||'#495057';
  $('mode').textContent='mode '+s.mode;
  const ar=$('armed'); ar.textContent=s.armed?'ARMED':'disarmed'; ar.classList.toggle('armed',s.armed);
  $('link').classList.toggle('on',!!s.link_ok); $('linktxt').textContent=s.link_ok?'Pixhawk OK':'Pixhawk lost';
  $('fps').textContent=(s.fps??0).toFixed(0)+' FPS';
  $('dry').style.display=s.dry_run?'block':'none';
  $('alt').textContent=m(s.alt,' m'); $('altk').textContent='height (target '+(s.target_alt??0).toFixed(2)+' m)';
  side('fwd',s.err_fwd,'ahead','behind'); side('right',s.err_right,'right','left');
  $('cspd').textContent=m(s.car_speed,' m/s');
  $('cmd').textContent=(s.vx>=0?'+':'')+s.vx.toFixed(2)+', '+(s.vy>=0?'+':'')+s.vy.toFixed(2);
  $('vz').textContent=(-s.vz).toFixed(2)+' m/s';
  $('now').textContent=s.thinking||'–';
  const key=(s.plan||[]).join('|');
  if(key!==lastKey){lastKey=key;const ol=$('plan');ol.replaceChildren();
   for(const line of s.plan||[]){const li=document.createElement('li');li.textContent=line;ol.append(li);}}
  let added=false;
  for(const e of s.events||[]){const k=e.join('|'); if(!events.has(k)){events.set(k,e);added=true;}}
  while(events.size>400) events.delete(events.keys().next().value);
  if(added) drawLog();
  drawMap(s); drawNet(s);
 }catch(e){ $('link').classList.remove('on'); $('linktxt').textContent='page offline'; }
}
$('land').onclick=async()=>{ try{ const r=await fetch('/api/land',{method:'POST'}); $('msg').textContent=(await r.json()).msg; }
 catch(e){ $('msg').textContent='could not reach the drone'; } };
setInterval(tick,400); tick();
</script></body></html>"""
