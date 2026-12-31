#!/usr/bin/env python3
"""Fleet hub for the robotic hands. Run it on a computer on the same Wi-Fi as the hands:

    python3 hub.py            control from this computer
    python3 hub.py --lan      also control from a phone or tablet on the same Wi-Fi

It needs Python 3.8 or newer and nothing else. It prints the address of the control page.
Poses go out only while a control page is open. Close it, or lose the link, and the hands freeze, then go limp.
"""
import argparse, hashlib, hmac, json, os, re, secrets, socket, threading, time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

HERE = os.path.dirname(os.path.abspath(__file__))
JOINTS = ["index", "middle", "ring", "pinky", "swing", "curl"]
LOW, HIGH = [0, 0, 0, 0, 0, -66], [88, 88, 88, 88, 82, -30]
PAGE_GONE = 1.5      # seconds without a sign of life from any control page
OFFLINE = 3.0        # seconds without a report from a hand
MAX_HANDS = 250


def sign(key, text):
    return hmac.new(key.encode()[:64], text.encode(), hashlib.sha256).hexdigest()[:16]


class Hand:
    def __init__(self, hid):
        self.id, self.addr, self.boot, self.seen = hid, None, "", 0.0
        self.name, self.state, self.signal = hid, "R", 0
        self.pos, self.trim, self.reversed = [0] * 6, [0] * 6, [0] * 6
        self.counter = 0
        self.want = None         # (speed, angles) that the page last asked for
        self.sent = 0.0


class Hub:
    def __init__(self, key, port=4710, bind="0.0.0.0", listen=None):
        self.key, self.port = key, port
        self.hands, self.lock = {}, threading.RLock()
        self.page_seen = 0.0
        self.sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.sock.bind((bind, port + 1 if listen is None else listen))
        self.sock.settimeout(0.5)
        self.running = True

    def start(self):
        for f in (self.hear, self.beat):
            threading.Thread(target=f, daemon=True).start()

    # ---- radio
    def hear(self):
        while self.running:
            try:
                data, addr = self.sock.recvfrom(512)
            except socket.timeout:
                continue
            except OSError:
                if not self.running:
                    return
                continue
            self.report(data, addr)

    def report(self, data, addr):
        try:
            text, sig = data.decode("ascii").rsplit(",", 1)
            if not hmac.compare_digest(sign(self.key, text), sig):
                return
            f = text.split(",")
            if len(f) != 25 or f[0] != "A1":
                return
            numbers = [int(x) for x in f[5:23]]
            counter, signal = int(f[3]), int(f[23])
        except (ValueError, UnicodeDecodeError):
            return
        with self.lock:
            h = self.hands.get(f[1])
            if h is None:
                if len(self.hands) >= MAX_HANDS:
                    return
                h = self.hands[f[1]] = Hand(f[1])
            if h.boot != f[2]:           # it restarted, so forget what it was doing
                h.boot, h.want = f[2], None
            if f[4] in "RS":
                h.want = None
            h.addr, h.seen, h.state, h.signal, h.name = addr, time.monotonic(), f[4], signal, f[24]
            h.counter = max(h.counter, counter)
            h.pos = [x / 10 for x in numbers[:6]]
            h.trim = [x / 10 for x in numbers[6:12]]
            h.reversed = numbers[12:18]

    def send(self, h, command):
        if not h.addr:
            return
        h.counter = max(h.counter + 1, int(time.time() * 1000))
        text = f"B1,{h.id},{h.boot},{h.counter},{command}"
        try:
            self.sock.sendto(f"{text},{sign(self.key, text)}".encode("ascii"), h.addr)
        except OSError:
            pass
        h.sent = time.monotonic()

    def beat(self):
        """Keeps awake hands awake, and repeats poses in case a message was lost."""
        while self.running:
            time.sleep(0.05)
            now = time.monotonic()
            if now - self.page_seen > PAGE_GONE:
                continue
            with self.lock:
                for h in self.hands.values():
                    if now - h.seen < OFFLINE and h.state in "WLS" and now - h.sent > 0.2:
                        if h.want and h.state != "S":
                            self.pose_out(h)
                        else:
                            self.send(h, "K")

    def pose_out(self, h):
        speed, a = h.want
        self.send(h, "M," + str(int(speed)) + "," + ",".join(str(round(x * 10)) for x in a))

    # ---- what the page can ask for
    def alive(self):
        self.page_seen = time.monotonic()

    def do(self, ask):
        op, ids = ask.get("op"), ask.get("ids")
        with self.lock:
            if op == "stop":             # always everyone, sent three times
                for _ in range(3):
                    for h in self.hands.values():
                        h.want = None
                        self.send(h, "S")
                return {"ok": True}
            if ids == "all":
                hands = list(self.hands.values())
            else:
                if not isinstance(ids, list):
                    raise ValueError("ids")
                hands = [self.hands[i] for i in ids if isinstance(i, str) and i in self.hands]
            if op == "pose":
                angles, speed = ask["angles"], float(ask.get("speed", 180))
                if not isinstance(angles, dict) or not 10 <= speed <= 300:
                    raise ValueError("pose")
                moves = {JOINTS.index(k): float(v) for k, v in angles.items()}
                if any(v != v for v in moves.values()):
                    raise ValueError("angle")
                for h in hands:
                    if h.state not in "WL":
                        continue
                    a = list(h.want[1] if h.want else h.pos)
                    for j, v in moves.items():
                        a[j] = min(HIGH[j], max(LOW[j], v))
                    h.want = (speed, a)
                    self.pose_out(h)
            elif op in ("wake", "rest", "identify"):
                for h in hands:
                    if op != "identify":
                        h.want = None
                    self.send(h, {"wake": "W", "rest": "R", "identify": "I"}[op])
            elif op == "name":
                name = re.sub(r"[^A-Za-z0-9 _-]", "", str(ask["name"]))[:20].strip()
                if len(hands) == 1 and name:
                    self.send(hands[0], "N," + name)
            elif op == "trim":
                j, t = JOINTS.index(ask["joint"]), float(ask["trim"])
                if not -20 <= t <= 20:
                    raise ValueError("trim")
                if len(hands) == 1:
                    self.send(hands[0], f"T,{j},{round(t * 10)},{1 if ask.get('reversed') else 0}")
            else:
                raise ValueError("op")
        return {"ok": True, "hands": len(hands)}

    def fleet(self):
        now = time.monotonic()
        with self.lock:
            return [dict(id=h.id, name=h.name, state=h.state if now - h.seen < OFFLINE else "X", pos=h.pos, trim=h.trim,
                         reversed=h.reversed, signal=h.signal) for h in sorted(self.hands.values(), key=lambda h: (len(h.name), h.name, h.id))]


def handler(hub, token):
    class H(BaseHTTPRequestHandler):
        protocol_version = "HTTP/1.1"

        def log_message(self, *a):
            pass

        def out(self, code, body, kind="application/json"):
            body = body if isinstance(body, bytes) else json.dumps(body).encode()
            self.send_response(code)
            self.send_header("Content-Type", kind)
            self.send_header("Content-Length", str(len(body)))
            self.send_header("Cache-Control", "no-store")
            self.send_header("X-Content-Type-Options", "nosniff")
            self.send_header("X-Frame-Options", "DENY")
            self.end_headers()
            self.wfile.write(body)

        def allowed(self):
            if hmac.compare_digest(self.headers.get("X-Token", "").encode(), token.encode()):
                return True
            self.out(403, {"error": "Open the page with the full address that hub.py printed."})
            return False

        def do_GET(self):
            if self.path == "/":
                with open(os.path.join(HERE, "control.html"), "rb") as f:
                    return self.out(200, f.read(), "text/html; charset=utf-8")
            if self.path == "/fleet":
                if self.allowed():
                    hub.alive()
                    self.out(200, hub.fleet())
                return
            self.out(404, {"error": "Not found"})

        def do_POST(self):
            try:
                size = int(self.headers.get("Content-Length", 0))
            except ValueError:
                size = -1
            if not 0 <= size <= 65536:
                self.close_connection = True
                return self.out(413, {"error": "Too long"})
            body = self.rfile.read(size)
            if self.path != "/do":
                return self.out(404, {"error": "Not found"})
            if not self.allowed():
                return
            hub.alive()
            try:
                ask = json.loads(body)
                if not isinstance(ask, dict):
                    raise ValueError("ask")
                self.out(200, hub.do(ask))
            except (ValueError, KeyError, TypeError, OverflowError):
                self.out(400, {"error": "Not understood"})
    return H


def fleet_key(path):
    if os.path.exists(path):
        with open(path) as f:
            return f.read().strip()
    key = secrets.token_hex(16)
    fd = os.open(path, os.O_WRONLY | os.O_CREAT | os.O_EXCL, 0o600)
    with os.fdopen(fd, "w") as f:
        f.write(key + "\n")
    return key


def my_address():
    s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    try:
        s.connect(("192.0.2.1", 9))      # sends nothing, only picks the network card
        return s.getsockname()[0]
    except OSError:
        return "this-computer"
    finally:
        s.close()


def main():
    p = argparse.ArgumentParser(description="Fleet hub for the robotic hands")
    p.add_argument("--lan", action="store_true", help="let phones and tablets on this Wi-Fi open the control page")
    p.add_argument("--web-port", type=int, default=8080)
    p.add_argument("--port", type=int, default=4710, help="the hands' UDP_PORT")
    p.add_argument("--key-file", default=os.path.join(HERE, "fleet.key"))
    a = p.parse_args()
    key, token = fleet_key(a.key_file), secrets.token_urlsafe(12)
    hub = Hub(key, a.port)
    hub.start()
    web = ThreadingHTTPServer(("0.0.0.0" if a.lan else "127.0.0.1", a.web_port), handler(hub, token))
    web.daemon_threads = True
    print(f"Fleet key, for FLEET_KEY in config.h: {key}\n")
    print(f"Control page: http://localhost:{a.web_port}/#{token}")
    if a.lan:
        print(f"On a phone:   http://{my_address()}:{a.web_port}/#{token}")
    print("\nAnyone with that address can move the hands. Ctrl+C ends it, and the hands go limp.", flush=True)
    try:
        web.serve_forever()
    except KeyboardInterrupt:
        with hub.lock:
            for h in hub.hands.values():
                hub.send(h, "R")


if __name__ == "__main__":
    main()
