#!/usr/bin/env python3
"""Slider page for the Servo 2040's servos. Runs on the Pi (needs pyserial), open it from any browser on the LAN:

    ~/mpvenv/bin/python ~/bob/rl/servo_ui.py            # then open http://10.0.0.97:8090

Each slider sets a target angle (degrees from centre; 0 = leg straight out and level). The servo moves to it at
the speed set on the page (default 60 deg/s), so dragging fast never snaps a joint. Limits are +/-81 deg
(600..2400 us), the same as the firmware and the walking policy. Nothing is sent until you move a slider.
Assumes the servos start at centre (true after the board powers up); if not, press "All to centre" first.
Stop it with Ctrl-C: the servos keep holding where they are. Only one program may use the board at a time,
so don't run this alongside leg_mirror.py or servo_jog.py.
The board only drives as many servos as its firmware's N (firmware/servo2040/main.py); extra sliders do nothing.

On the Pi it runs at boot as a systemd service (/etc/systemd/system/bob-servo-ui.service, restarts itself
if it dies or the board isn't plugged in yet). Before using leg_mirror.py or servo_jog.py:
    sudo systemctl stop bob-servo-ui          # start again with: sudo systemctl start bob-servo-ui
"""
import json
import os
import sys
import threading
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

import serial

PORT = "/dev/ttyACM0"
HTTP_PORT = 8090
# Servo 2040 channels, three per leg (hip yaw, hip pitch, knee), as wired on the assembled robot (checked
# Dec 2026): SERVO 1-3 front-left, 4-6 front-right, 7-9 rear-left, 10-12 rear-right.
LEGS = ["Front-left", "Front-right", "Rear-left", "Rear-right"]
JOINTS = ["hip yaw", "hip pitch", "knee"]
N = len(LEGS) * len(JOINTS)
NAMES = [f"Servo {i + 1} · {j}" for i, j in enumerate(JOINTS * len(LEGS))]
if os.environ.get("BOB_RAW"):   # wiring check: one slider per printed header, with firmware RAW = True
    LEGS = ["Pins 1-6", "Pins 7-12", "Pins 13-18"]
    N = 18
    NAMES = [f"Pin {i + 1}" for i in range(N)]
LIMIT = 81.0
US_PER_DEG = 1000 / 90
HZ = 50

board = serial.Serial(sys.argv[1] if len(sys.argv) > 1 else PORT, 115200, timeout=0.3)
time.sleep(0.2)
board.reset_input_buffer()
lock = threading.Lock()
state = {"pos": [0.0] * N, "target": [0.0] * N, "rate": 60.0, "status": "", "drew": [None] * N}
DETECT_AMPS = 0.03   # a plugged-in servo draws well over this when nudged; an empty channel reads ~0


def us(deg):
    return 1500 + deg * US_PER_DEG


def ramp():
    while True:
        step = state["rate"] / HZ
        pos, tgt = state["pos"], state["target"]
        if any(abs(p - t) > 1e-6 for p, t in zip(pos, tgt)):
            for i in range(N):
                pos[i] += max(-step, min(step, tgt[i] - pos[i]))
            with lock:
                board.write(("P " + " ".join(f"{us(d):.0f}" for d in pos) + "\n").encode())
        time.sleep(1 / HZ)


def poll_status():
    while True:
        with lock:
            board.reset_input_buffer()
            board.write(b"?\n")
            state["status"] = board.readline().decode(errors="replace").strip()
        time.sleep(1.0)


def detect():
    """Ask the board to nudge each servo ~3.6 deg and back; record the extra current each drew (None = not on the board)."""
    with lock:
        board.reset_input_buffer()
        board.write(b"D\n")
        board.timeout = 10
        try:
            line = ""
            while line is not None and not line.startswith("D"):
                raw = board.readline()
                line = raw.decode(errors="replace").strip() if raw else None
        finally:
            board.timeout = 0.3
    vals = [float(x) for x in line.split()[1:]] if line else []
    state["drew"] = [vals[i] if i < len(vals) else None for i in range(N)]
    return line is not None


def board_n():
    try:
        return int(state["status"].split()[1])
    except (IndexError, ValueError):
        return None


PAGE = """<!doctype html><html><head><meta charset="utf-8"><meta name="viewport" content="width=device-width,initial-scale=1">
<title>Bob servos</title><style>
:root{--bg:#f7f6f2;--card:#fff;--ink:#222;--mute:#777;--acc:#1D9E75;--line:#ddd}
@media (prefers-color-scheme:dark){:root{--bg:#1d1d1b;--card:#2a2a28;--ink:#eee;--mute:#aaa;--line:#444}}
body{margin:0;background:var(--bg);color:var(--ink);font:16px system-ui,sans-serif}
main{max-width:1100px;margin:0 auto;padding:16px}
.legs{display:grid;grid-template-columns:repeat(auto-fit,minmax(320px,1fr));gap:12px}
.leg{background:var(--card);border:1px solid var(--line);border-radius:12px;padding:12px 14px}
.leg h2{font-size:16px;margin:0 0 4px;display:flex;justify-content:space-between;align-items:center}
.leg .card{border:none;padding:8px 0 4px;margin:0;border-top:1px solid var(--line);border-radius:0}
h1{font-size:20px;font-weight:600;margin:8px 0 4px}.sub{color:var(--mute);font-size:14px;margin-bottom:16px}
.card{background:var(--card);border:1px solid var(--line);border-radius:12px;padding:14px 16px;margin-bottom:12px}
.row{display:flex;justify-content:space-between;align-items:baseline}
.name{font-weight:600}.val{font-variant-numeric:tabular-nums;color:var(--mute);font-size:14px}
.val b{color:var(--ink);font-size:18px}
input[type=range]{width:100%;accent-color:var(--acc);margin:12px 0 6px;height:28px}
.btns{display:flex;gap:6px;flex-wrap:wrap}
button{border:1px solid var(--line);background:var(--bg);color:var(--ink);border-radius:8px;padding:6px 12px;font-size:14px;cursor:pointer}
button.big{background:var(--acc);color:#fff;border-color:var(--acc)}
.ticks{display:flex;justify-content:space-between;color:var(--mute);font-size:12px}
#st{font-size:14px;color:var(--mute)}
.dot{display:inline-block;width:9px;height:9px;border-radius:50%;margin-right:6px;background:var(--line);vertical-align:middle}
.dot.on{background:var(--acc)}.dot.off{background:#c0392b}
.conn{font-size:12px;color:var(--mute);font-weight:400}
.check{display:flex;gap:10px;align-items:center;flex-wrap:wrap}
</style></head><body><main>
<h1>Bob servo test</h1>
<div class="sub">0° = leg straight out and level. Moves at the speed below; limits ±81°.</div>
<div class="card row"><span id="st">connecting…</span>
<button class="big" onclick="all0()">All to centre</button></div>
<div class="card check"><button onclick="detect()" id="det">Check connections</button>
<span class="conn" id="detmsg">Each servo twitches about 4° and back, one at a time.</span></div>
<div id="servos" class="legs"></div>
<div class="card"><div class="row"><span class="name">Speed</span><span class="val"><b id="rv">60</b> °/s</span></div>
<input type="range" id="rate" min="10" max="180" step="5" value="60" oninput="setRate(this.value)"></div>
<script>
const N=__N__, NAMES=__NAMES__, L=__LIMIT__, LEGS=__LEGS__, PER=N/LEGS.length;
const box=document.getElementById('servos');
LEGS.forEach((name,k)=>box.insertAdjacentHTML('beforeend',`<div class="leg" id="leg${k}"><h2>${name}
<button onclick="legCentre(${k})">centre leg</button></h2></div>`));
for(let i=0;i<N;i++){document.getElementById('leg'+Math.floor(i/PER)).insertAdjacentHTML('beforeend',`<div class="card">
<div class="row"><span class="name"><span class="dot" id="d${i}"></span>${NAMES[i]} <span class="conn" id="c${i}"></span></span><span class="val">target <b id="t${i}">0°</b> · now <span id="p${i}">0°</span> · <span id="u${i}">1500</span> µs</span></div>
<input type="range" id="s${i}" min="${-L}" max="${L}" step="1" value="0" oninput="setT(${i},this.value)">
<div class="ticks"><span>−81°</span><span>−45°</span><span>0</span><span>+45°</span><span>+81°</span></div>
<div class="btns" style="margin-top:8px"><button onclick="go(${i},-81)">min</button><button onclick="go(${i},-45)">−45</button>
<button onclick="nudge(${i},-5)">−5</button><button onclick="go(${i},0)">centre</button><button onclick="nudge(${i},5)">+5</button>
<button onclick="go(${i},45)">+45</button><button onclick="go(${i},81)">max</button></div></div>`)}
let timer=null, pending={};
function post(body){fetch('/set',{method:'POST',headers:{'Content-Type':'application/json'},body:JSON.stringify(body)})}
function setT(i,v){document.getElementById('t'+i).textContent=(v>0?'+':'')+v+'°';pending[i]=+v;
  if(!timer)timer=setTimeout(()=>{post({target:pending});pending={};timer=null},40)}
function go(i,v){const s=document.getElementById('s'+i);s.value=v;setT(i,v)}
function nudge(i,d){const s=document.getElementById('s'+i);go(i,Math.max(-L,Math.min(L,+s.value+d)))}
function all0(){for(let i=0;i<N;i++)go(i,0)}
function legCentre(k){for(let i=k*PER;i<(k+1)*PER;i++)go(i,0)}
function detect(){const b=document.getElementById('det'),m=document.getElementById('detmsg');b.disabled=true;
  m.textContent='checking… (about '+Math.ceil(N*0.45)+' s)';
  fetch('/detect',{method:'POST'}).then(r=>r.json()).then(r=>{m.textContent=r.ok?'Checked '+new Date().toLocaleTimeString()+'.':'No reply from the board (old firmware?).'})
  .catch(()=>m.textContent='Check failed.').finally(()=>b.disabled=false)}
function conn(r){for(let i=0;i<N;i++){const d=document.getElementById('d'+i),c=document.getElementById('c'+i);
  if(r.board_n!=null&&i>=r.board_n){d.className='dot';c.textContent='not driven by the board';continue}
  const a=r.drew[i];if(a==null){d.className='dot';c.textContent='';continue}
  const on=a>r.detect_amps;d.className='dot '+(on?'on':'off');c.textContent=on?'connected':'nothing detected'}}
function setRate(v){document.getElementById('rv').textContent=v;post({rate:+v})}
async function tick(){try{const r=await (await fetch('/state')).json();
  document.getElementById('st').textContent=r.status||'no reply from board';conn(r);
  r.pos.forEach((p,i)=>{document.getElementById('p'+i).textContent=(p>0?'+':'')+p.toFixed(0)+'°';
    document.getElementById('u'+i).textContent=Math.round(1500+p*1000/90)});
}catch(e){document.getElementById('st').textContent='lost connection to the Pi'}}
setInterval(tick,300);tick();
</script></main></body></html>"""


class Handler(BaseHTTPRequestHandler):
    def log_message(self, *a):
        pass

    def _send(self, code, body, ctype="application/json"):
        data = body.encode()
        self.send_response(code)
        self.send_header("Content-Type", ctype)
        self.send_header("Content-Length", str(len(data)))
        self.end_headers()
        self.wfile.write(data)

    def do_GET(self):
        if self.path == "/":
            page = PAGE.replace("__N__", str(N)).replace("__NAMES__", json.dumps(NAMES)).replace("__LIMIT__", str(LIMIT)).replace("__LEGS__", json.dumps(LEGS))
            self._send(200, page, "text/html; charset=utf-8")
        elif self.path == "/state":
            self._send(200, json.dumps({"pos": state["pos"], "target": state["target"], "status": state["status"],
                                        "drew": state["drew"], "board_n": board_n(), "detect_amps": DETECT_AMPS}))
        else:
            self._send(404, "{}")

    def do_POST(self):
        if self.path == "/detect":
            return self._send(200, json.dumps({"ok": detect()}))
        if self.path != "/set":
            return self._send(404, "{}")
        try:
            body = json.loads(self.rfile.read(int(self.headers.get("Content-Length", 0))) or b"{}")
            for k, v in (body.get("target") or {}).items():
                i = int(k)
                if 0 <= i < N:
                    state["target"][i] = max(-LIMIT, min(LIMIT, float(v)))
            if "rate" in body:
                state["rate"] = max(5.0, min(180.0, float(body["rate"])))
            self._send(200, "{}")
        except (ValueError, TypeError):
            self._send(400, "{}")


if __name__ == "__main__":
    threading.Thread(target=ramp, daemon=True).start()
    threading.Thread(target=poll_status, daemon=True).start()
    print(f"open http://<pi>:{HTTP_PORT}  (Ctrl-C to stop; servos keep holding)", flush=True)
    try:
        ThreadingHTTPServer(("0.0.0.0", HTTP_PORT), Handler).serve_forever()
    except KeyboardInterrupt:
        pass
