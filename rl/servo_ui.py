#!/usr/bin/env python3
"""Slider page for Bob's 12 servos. Runs on the Pi (needs pyserial); open http://10.0.0.97:8090 on the LAN.

    ~/mpvenv/bin/python ~/bob/rl/servo_ui.py [serial port]

One slider per joint, named by leg and joint, in the sim's angles (0 = leg straight out and level; positive yaw
counter-clockwise from above; positive hip and knee swing the leg down). Which pin each joint is on, its sign
and its trim come from rl/servo_calib.json (rl/servo_map.py); the file is re-read when you press "Reload map".
Every joint moves at the page's speed (default 30 deg/s), so a fast drag never snaps a leg. Limits +/-81 deg.

On the Pi it runs at boot as a systemd service (bob-servo-ui). If the board drops off USB the program exits and
systemd starts it again. Only one program may use the board at a time:
    sudo systemctl stop bob-servo-ui          # before servo2040_bridge.py; start again with ... start
"""
import glob
import json
import os
import pathlib
import sys
import threading
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

import serial

sys.path.insert(0, str(pathlib.Path(__file__).resolve().parent))
from servo_map import LIMIT_DEG, ServoMap, line  # noqa: E402

HTTP_PORT = 8090
HZ = 50
port = sys.argv[1] if len(sys.argv) > 1 else (glob.glob("/dev/serial/by-id/*MicroPython*") or ["/dev/ttyACM0"])[0]
board = serial.Serial(port, 115200, timeout=0.3)
time.sleep(0.2)
board.reset_input_buffer()

smap = ServoMap()
state = {"pos": [0.0] * 12, "target": [0.0] * 12, "rate": 30.0, "status": ""}   # the board starts at 0


def loop():
    """Ramp every joint toward its target and send the pulses; ask for the board's voltage once a second."""
    last_ask = 0.0
    try:
        while True:
            pos, tgt, step = state["pos"], state["target"], state["rate"] / HZ
            for i in range(12):
                pos[i] += max(-step, min(step, tgt[i] - pos[i]))
            board.write(line(smap.pulses(pos)).encode())
            if time.monotonic() - last_ask > 1.0:
                state["status"] = board.read(board.in_waiting or 0).decode(errors="replace").strip().splitlines()[-1:] or [""]
                state["status"] = state["status"][0]
                board.write(b"?\n")
                last_ask = time.monotonic()
            time.sleep(1 / HZ)
    except (OSError, serial.SerialException) as e:
        print(f"lost the board: {e}", flush=True)
        os._exit(1)


PAGE = """<!doctype html><html><head><meta charset="utf-8"><meta name="viewport" content="width=device-width,initial-scale=1">
<title>Bob servos</title><style>
:root{--bg:#f7f6f2;--card:#fff;--ink:#222;--mute:#777;--acc:#1D9E75;--line:#ddd}
@media (prefers-color-scheme:dark){:root{--bg:#1d1d1b;--card:#2a2a28;--ink:#eee;--mute:#aaa;--line:#444}}
body{margin:0;background:var(--bg);color:var(--ink);font:16px system-ui,sans-serif}
main{max-width:1100px;margin:0 auto;padding:16px}
h1{font-size:20px;font-weight:600;margin:8px 0 4px}.sub{color:var(--mute);font-size:14px;margin-bottom:12px}
.bar{display:flex;gap:10px;align-items:center;flex-wrap:wrap;margin-bottom:12px}
.legs{display:grid;grid-template-columns:repeat(auto-fit,minmax(320px,1fr));gap:12px}
.leg{background:var(--card);border:1px solid var(--line);border-radius:12px;padding:12px 14px}
.leg h2{font-size:16px;margin:0 0 4px;text-transform:capitalize}
.j{border-top:1px solid var(--line);padding:8px 0 4px}
.row{display:flex;justify-content:space-between;align-items:baseline}
.name{font-weight:600}.val{font-variant-numeric:tabular-nums;color:var(--mute);font-size:14px}.val b{color:var(--ink)}
input[type=range]{width:100%;accent-color:var(--acc);margin:10px 0 4px;height:28px}
button{border:1px solid var(--line);background:var(--bg);color:var(--ink);border-radius:8px;padding:6px 12px;font-size:14px;cursor:pointer}
</style></head><body><main>
<h1>Bob servos</h1>
<div class="sub">Sim angles: 0 = straight out and level; + yaw = counter-clockwise from above; + hip/knee = down.</div>
<div class="bar"><span id="st">connecting…</span><button onclick="all0()">All to 0</button>
<button onclick="fetch('/reload',{method:'POST'}).then(()=>location.reload())">Reload map</button>
<span>Speed <b id="rv">30</b> °/s</span><input type="range" min="10" max="120" step="5" value="30" style="width:160px"
oninput="document.getElementById('rv').textContent=this.value;post({rate:+this.value})"></div>
<div id="legs" class="legs"></div>
<script>
const NAMES=__NAMES__, PINS=__PINS__, L=__LIMIT__;
const box=document.getElementById('legs');
for(let k=0;k<4;k++){let h=`<div class="leg"><h2>${NAMES[3*k].split(' ')[0]}</h2>`;
  for(let i=3*k;i<3*k+3;i++)h+=`<div class="j"><div class="row"><span class="name">${NAMES[i].split(' ')[1]} · pin ${PINS[i]}</span>
  <span class="val">target <b id="t${i}">0°</b> · now <span id="p${i}">0°</span></span></div>
  <input type="range" id="s${i}" min="${-L}" max="${L}" step="1" value="0" oninput="setT(${i},this.value)">
  <button onclick="nudge(${i},-5)">−5</button> <button onclick="go(${i},0)">0</button> <button onclick="nudge(${i},5)">+5</button></div>`;
  box.insertAdjacentHTML('beforeend',h+'</div>')}
let timer=null,pending={};
function post(b){return fetch('/set',{method:'POST',headers:{'Content-Type':'application/json'},body:JSON.stringify(b)})}
function setT(i,v){document.getElementById('t'+i).textContent=(v>0?'+':'')+v+'°';pending[i]=+v;
  if(!timer)timer=setTimeout(()=>{post({target:pending});pending={};timer=null},40)}
function go(i,v){document.getElementById('s'+i).value=v;setT(i,v)}
function nudge(i,d){go(i,Math.max(-L,Math.min(L,+document.getElementById('s'+i).value+d)))}
function all0(){for(let i=0;i<12;i++)go(i,0)}
async function tick(){try{const r=await (await fetch('/state')).json();
  document.getElementById('st').textContent=r.status||'no reply from the board';
  r.pos.forEach((p,i)=>document.getElementById('p'+i).textContent=(p>0?'+':'')+p.toFixed(0)+'°');
  r.target.forEach((t,i)=>{const s=document.getElementById('s'+i);if(document.activeElement!==s&&!(i in pending)){s.value=t;
    document.getElementById('t'+i).textContent=(t>0?'+':'')+t.toFixed(0)+'°'}})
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
            page = (PAGE.replace("__NAMES__", json.dumps(smap.names)).replace("__PINS__", json.dumps(smap.pins))
                    .replace("__LIMIT__", str(LIMIT_DEG)))
            self._send(200, page, "text/html; charset=utf-8")
        elif self.path == "/state":
            self._send(200, json.dumps({k: state[k] for k in ("pos", "target", "status", "rate")}
                                       | {"names": smap.names, "pins": smap.pins}))
        else:
            self._send(404, "{}")

    def do_POST(self):
        global smap
        try:
            body = json.loads(self.rfile.read(int(self.headers.get("Content-Length", 0))) or b"{}")
            if self.path == "/reload":
                smap = ServoMap()
            elif self.path == "/set":
                for k, v in (body.get("target") or {}).items():
                    if 0 <= int(k) < 12:
                        state["target"][int(k)] = max(-LIMIT_DEG, min(LIMIT_DEG, float(v)))
                if "rate" in body:
                    state["rate"] = max(5.0, min(180.0, float(body["rate"])))
            else:
                return self._send(404, "{}")
            self._send(200, "{}")
        except (ValueError, TypeError, KeyError) as e:
            self._send(400, json.dumps({"error": str(e)}))


if __name__ == "__main__":
    threading.Thread(target=loop, daemon=True).start()
    print(f"open http://<pi>:{HTTP_PORT}  (board on {port}; Ctrl-C to stop; servos keep holding)", flush=True)
    try:
        ThreadingHTTPServer(("0.0.0.0", HTTP_PORT), Handler).serve_forever()
    except KeyboardInterrupt:
        pass
