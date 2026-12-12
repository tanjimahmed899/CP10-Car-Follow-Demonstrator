"""
Mission status page for a phone on the drone's Wi-Fi: live overlay video, state, LAND and camera-calibrate
buttons. Started by balloon_mission.py --web PORT.

    /              page
    /stream.mjpg   overlay video (MJPEG)
    /api/state     JSON status
    POST /api/land, POST /api/calibrate   -> on_action("land" | "calibrate") -> (http code, dict)
    POST /api/config {"alt", "follow_dist", "held_dist"}  -> on_config(dict) -> (http code, dict)
    POST /api/network {"mode": "client" | "ap"}            -> on_network(dict) -> (http code, dict)
"""

import json
import threading
from http import server

import cv2

PAGE = """<!doctype html><html><head><meta charset="utf-8">
<meta name="viewport" content="width=device-width, initial-scale=1"><title>Drone mission</title>
<style>
 body{margin:0;background:#0e1114;color:#e6e9ec;font:15px system-ui,sans-serif}
 img{display:block;width:100%;max-height:70vh;object-fit:contain;background:#000}
 .bar{display:flex;flex-wrap:wrap;gap:10px;padding:10px}
 .s{font-size:22px;font-weight:700} .k{color:#8b949e;font-size:12px}
 .box{background:#181d22;border:1px solid #2a3138;border-radius:10px;padding:8px 12px;min-width:90px}
 button{font:inherit;font-weight:700;border:0;border-radius:10px;padding:14px 20px;cursor:pointer}
 .land{background:#f85149;color:#fff} .cal{background:#2a3138;color:#e6e9ec}
 #msg{padding:0 12px 12px;color:#8b949e}
 .think{margin:0 10px;background:#13202b;border:1px solid #1f6feb;border-radius:10px;padding:10px 12px}
 .think .k{color:#58a6ff} #thinking{font-size:17px;line-height:1.4;margin-top:4px}
 .log{margin:10px;background:#181d22;border:1px solid #2a3138;border-radius:10px;padding:8px 12px;
      max-height:32vh;overflow-y:auto;font:13px ui-monospace,Consolas,monospace}
 .log div{padding:2px 0;border-bottom:1px solid #20262c} .log span{color:#8b949e;margin-right:8px}
 .set{margin:10px;display:flex;flex-wrap:wrap;gap:12px;align-items:end}
 .set label{display:flex;flex-direction:column;gap:4px;color:#8b949e;font-size:12px}
 .set select{font:inherit;padding:8px;border-radius:8px;background:#0e1114;color:#e6e9ec;border:1px solid #2a3138}
 .save{background:#238636;color:#fff} button:disabled,select:disabled{opacity:.45;cursor:not-allowed}
 .net{background:#1f6feb;color:#fff}
</style></head><body>
<img src="/stream.mjpg" alt="camera">
<div class="bar">
 <div class="box"><div class="k">state</div><div class="s" id="state">-</div></div>
 <div class="box"><div class="k">mode</div><div id="mode">-</div></div>
 <div class="box"><div class="k">height</div><div id="alt">-</div></div>
 <div class="box"><div class="k">balloon</div><div id="bal">-</div></div>
 <div class="box"><div class="k">person ahead</div><div id="per">-</div></div>
</div>
<div class="think"><div class="k">what the drone is thinking</div><div id="thinking">-</div></div>
<div class="log" id="log"><div><span>events</span>newest first</div></div>
<div class="bar">
 <button class="land" onclick="act('land','Land now?')">LAND</button>
 <button class="cal" onclick="act('calibrate','Balloon held 1.0 m from the camera, centred?')">Calibrate camera</button>
</div>
<div class="box set"><div class="k" style="width:100%">settings: change on the ground, disarmed <span id="lock"></span></div>
 <label>Flight height<select id="c_alt"></select></label>
 <label>Free balloon distance<select id="c_follow_dist"></select></label>
 <label>Balloon held by a person<select id="c_held_dist"></select></label>
 <button class="save" id="save" onclick="saveCfg()">Save</button></div>
<div class="box set"><div class="k" style="width:100%">Wi-Fi: change on the ground, disarmed</div>
 <div style="flex:1 1 200px"><b id="netname">-</b><div class="k" id="netkind">-</div></div>
 <button class="net" id="netbtn" onclick="switchNet()">-</button></div>
<div id="msg">Start / take over with the RC mode switch: GUIDED = mission, LOITER = pilot.</div>
<script>
const $=id=>document.getElementById(id), f=(v,u)=>v==null?'-':v.toFixed(2)+u;
let cfgDirty=false, cfgBuilt=false;
const lab={alt:v=>Math.round(v/0.3048)+' ft ('+v.toFixed(1)+' m)', follow_dist:v=>v.toFixed(1)+' m', held_dist:v=>v.toFixed(1)+' m'};
function showCfg(s){ if(!s.choices) return;
  for(const k of Object.keys(s.choices)){ const el=$('c_'+k);
    if(!cfgBuilt) el.innerHTML=s.choices[k].map(v=>'<option value="'+v+'">'+lab[k](v)+'</option>').join('');
    if(!cfgDirty) el.value=String(s.settings[k]); el.disabled=s.locked; el.onchange=()=>{cfgDirty=true;}; }
  cfgBuilt=true; $('save').disabled=s.locked; $('lock').textContent=s.locked?'(locked: armed)':''; }
async function saveCfg(){ const body={}; for(const k of ['alt','follow_dist','held_dist']) body[k]=+$('c_'+k).value;
  const r=await fetch('/api/config',{method:'POST',headers:{'Content-Type':'application/json'},body:JSON.stringify(body)});
  $('msg').textContent=(await r.json()).msg; cfgDirty=false; }
let netMode=null;
function showNet(s){ const n=s.network; if(!n) return; netMode=n.mode;
  $('netname').textContent=n.mode==='ap'?'Access point '+n.ssid:(n.ssid||'not connected');
  $('netkind').textContent=(n.mode==='ap'?'the drone Wi-Fi':'normal Wi-Fi')+(n.ip?' · '+n.ip:'');
  const b=$('netbtn'); b.textContent=n.mode==='ap'?'Switch to normal Wi-Fi':'Switch to access point';
  b.disabled=s.locked||(n.mode!=='ap'&&!n.ap_profile); }
async function switchNet(){ const toAp=netMode!=='ap';
  if(!confirm(toAp?'Start the access point? This page disconnects: join the drone Wi-Fi and open http://10.42.0.1:8000.'
                  :'Switch to normal Wi-Fi? This page disconnects: join the same Wi-Fi as the drone and open its address. If no saved Wi-Fi is in range, the access point comes back after 60 s.')) return;
  const r=await fetch('/api/network',{method:'POST',headers:{'Content-Type':'application/json'},body:JSON.stringify({mode:toAp?'ap':'client'})});
  $('msg').textContent=(await r.json()).msg; }
async function act(a,q){ if(!confirm(q))return;
  const r=await fetch('/api/'+a,{method:'POST'}); $('msg').textContent=(await r.json()).msg; }
setInterval(async()=>{ try{ const s=await (await fetch('/api/state')).json();
  $('state').textContent=s.state; $('mode').textContent=s.mode+(s.armed?' armed':' disarmed');
  $('alt').textContent=f(s.alt,' m'); $('bal').textContent=s.balloon_dist==null?'-':s.balloon_dist.toFixed(1)+' m';
  $('per').textContent=f(s.person_ahead,' m'); $('thinking').textContent=s.thinking||'-';
  const ev=(s.events||[]).slice().reverse().map(([t,x])=>'<div><span>'+t.toFixed(1)+' s</span>'+
    x.replace(/&/g,'&amp;').replace(/</g,'&lt;')+'</div>').join('');
  if(ev && $('log').dataset.last!==ev){ $('log').innerHTML=ev; $('log').dataset.last=ev; }
  showCfg(s); showNet(s);
  }catch(e){ $('msg').textContent='no connection'; } },700);
</script></body></html>"""


class WebStatus:
    def __init__(self, port, on_action, on_config=None, on_network=None, width=640, page=PAGE):
        self.jpeg, self.state, self.width = None, {}, width
        self.page = page                      # car_mission.py passes its own page
        self.cond = threading.Condition()
        ws = self

        class Handler(server.BaseHTTPRequestHandler):
            def do_GET(self):
                if self.path == "/":
                    self._send(200, "text/html; charset=utf-8", ws.page.encode())
                elif self.path == "/api/state":
                    self._send(200, "application/json", json.dumps(ws.state).encode())
                elif self.path == "/stream.mjpg":
                    self.send_response(200)
                    self.send_header("Content-Type", "multipart/x-mixed-replace; boundary=FRAME")
                    self.end_headers()
                    try:
                        while True:
                            with ws.cond:
                                ws.cond.wait(timeout=5)
                                jpg = ws.jpeg
                            if jpg:
                                self.wfile.write(b"--FRAME\r\nContent-Type: image/jpeg\r\n"
                                                 + f"Content-Length: {len(jpg)}\r\n\r\n".encode() + jpg + b"\r\n")
                    except ConnectionError:      # viewer closed the page
                        pass
                else:
                    self._send(404, "text/plain", b"not found")

            def do_POST(self):
                handler = {"/api/config": on_config, "/api/network": on_network}.get(self.path)
                if handler:
                    n = int(self.headers.get("Content-Length", 0))
                    if n > 2000:
                        return self._send(413, "application/json", b'{"msg": "too large"}')
                    try:
                        body = json.loads(self.rfile.read(n) or b"{}")
                    except ValueError:
                        return self._send(400, "application/json", b'{"msg": "bad JSON"}')
                    if not isinstance(body, dict):
                        return self._send(400, "application/json", b'{"msg": "expected an object"}')
                    code, reply = handler(body)
                    return self._send(code, "application/json", json.dumps(reply).encode())
                name = self.path.rsplit("/", 1)[-1]
                if name not in ("land", "calibrate"):
                    return self._send(404, "application/json", b'{"msg": "unknown action"}')
                code, body = on_action(name)
                self._send(code, "application/json", json.dumps(body).encode())

            def _send(self, code, ctype, body):
                self.send_response(code)
                self.send_header("Content-Type", ctype)
                self.send_header("Content-Length", str(len(body)))
                self.end_headers()
                self.wfile.write(body)

            def log_message(self, *a):
                pass

        self.httpd = server.ThreadingHTTPServer(("", port), Handler)
        self.httpd.daemon_threads = True
        threading.Thread(target=self.httpd.serve_forever, daemon=True).start()

    def publish(self, frame, state):
        """Latest overlay frame (BGR) and status dict; the frame is shrunk to keep Wi-Fi traffic low."""
        self.state = state
        if frame is not None:
            h, w = frame.shape[:2]
            small = cv2.resize(frame, (self.width, int(h * self.width / w)))
            ok, jpg = cv2.imencode(".jpg", small, [cv2.IMWRITE_JPEG_QUALITY, 70])
            if ok:
                with self.cond:
                    self.jpeg = jpg.tobytes()
                    self.cond.notify_all()

    def close(self):
        self.httpd.shutdown()
