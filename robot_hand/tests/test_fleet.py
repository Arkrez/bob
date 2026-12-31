"""Runs the hub against pretend hands that use the real firmware logic. python3 tests/test_fleet.py (needs g++)."""
import json, os, subprocess, sys, tempfile, threading, time, unittest, urllib.error, urllib.request
from http.server import ThreadingHTTPServer
ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, os.path.join(ROOT, "hub"))
import hub as H

KEY, TOKEN, N = "test-key", "tok", 50
JOINTS = H.JOINTS


class Fleet(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.sim = os.path.join(tempfile.mkdtemp(), "sim")
        subprocess.check_call(["g++", "-O2", "-Wall", "-Wextra", "-Werror", "-o", cls.sim, os.path.join(ROOT, "tests/sim_hands.cpp")])

    def setUp(self):
        self.hub = H.Hub(KEY, bind="127.0.0.1", listen=0)
        self.port = self.hub.sock.getsockname()[1]
        self.hub.start()
        self.web = ThreadingHTTPServer(("127.0.0.1", 0), H.handler(self.hub, TOKEN))
        threading.Thread(target=self.web.serve_forever, daemon=True).start()
        self.procs, self.page = [], True
        threading.Thread(target=self.open_page, daemon=True).start()

    def tearDown(self):
        self.page = False
        for p in self.procs:
            p.kill(); p.wait()
        self.hub.running = False
        self.hub.sock.close(); self.web.shutdown(); self.web.server_close()

    def open_page(self):
        while self.page is not False:
            if self.page is True:
                self.hub.alive()
            time.sleep(0.2)

    def hands(self, n, key=KEY, first=21000):
        self.procs.append(subprocess.Popen([self.sim, str(n), key, str(self.port), str(first)]))

    def until(self, f, t=6):
        end = time.time() + t
        while time.time() < end:
            if f():
                return
            time.sleep(0.02)
        self.fail("timed out: " + json.dumps(self.hub.fleet()[:3]))

    def states(self, s, n):
        return lambda: sum(h["state"] == s for h in self.hub.fleet()) == n

    def pose(self, ids, **a):
        self.hub.do({"op": "pose", "ids": ids, "angles": a})

    def test_fifty_together(self):
        self.hands(N); self.until(self.states("R", N))
        self.hub.do({"op": "wake", "ids": "all"}); self.until(self.states("W", N))
        t = time.time(); self.pose("all", index=80, swing=60)
        self.until(lambda: all(h["pos"][0] == 80 and h["pos"][4] == 60 for h in self.hub.fleet()))
        self.assertLess(time.time() - t, 1.6)

    def test_one_and_group(self):
        self.hands(5); self.until(self.states("R", 5))
        self.hub.do({"op": "wake", "ids": "all"}); self.until(self.states("W", 5))
        ids = [h["id"] for h in self.hub.fleet()]
        self.pose(ids[:2], ring=70); self.pose([ids[4]], ring=33)
        self.until(lambda: [h["pos"][2] for h in self.hub.fleet()] == [70, 70, 10, 10, 33])

    def test_asleep_hand_ignores_poses(self):
        self.hands(1); self.until(self.states("R", 1)); self.pose("all", index=80); time.sleep(0.8)
        self.assertEqual(self.hub.fleet()[0]["pos"][0], 10)

    def test_stop_latches(self):
        self.hands(3); self.until(self.states("R", 3)); self.hub.do({"op": "wake", "ids": "all"}); self.until(self.states("W", 3))
        self.hub.do({"op": "pose", "ids": "all", "speed": 20, "angles": {"middle": 88}}); time.sleep(0.5)
        self.hub.do({"op": "stop"}); self.until(self.states("S", 3)); a = [h["pos"] for h in self.hub.fleet()]
        self.assertTrue(all(10 < p[1] < 60 for p in a))
        self.pose("all", middle=88); time.sleep(1); self.assertEqual(a, [h["pos"] for h in self.hub.fleet()])
        self.hub.do({"op": "wake", "ids": "all"}); self.until(self.states("W", 3))

    def test_closed_page_freezes_then_goes_limp(self):
        self.hands(1); self.until(self.states("R", 1)); self.hub.do({"op": "wake", "ids": "all"}); self.until(self.states("W", 1))
        self.hub.do({"op": "pose", "ids": "all", "speed": 10, "angles": {"index": 88}}); time.sleep(0.3); self.page = None
        self.until(self.states("L", 1), 4); a = self.hub.fleet()[0]["pos"][0]; self.assertLess(a, 45)
        time.sleep(1); self.assertEqual(a, self.hub.fleet()[0]["pos"][0]); self.until(self.states("R", 1), 12)

    def test_limits(self):
        self.hands(1); self.until(self.states("R", 1)); self.hub.do({"op": "wake", "ids": "all"}); self.until(self.states("W", 1))
        self.pose("all", index=500, curl=0, swing=-90)
        self.until(lambda: (lambda p: p[0] == 88 and p[5] == -30 and p[4] == 0)(self.hub.fleet()[0]["pos"]))
        # past the hub's own check: the hand must hold its limit too
        h = next(iter(self.hub.hands.values())); h.want = (180, [999, -50, 10, 10, 20, -45])
        self.until(lambda: self.hub.fleet()[0]["pos"][:2] == [88, 0])

    def test_wrong_key_and_replay(self):
        self.hands(1, key="other"); time.sleep(1.2); self.assertEqual(self.hub.fleet(), [])
        self.hands(1, first=21100); self.until(self.states("R", 1)); h = next(iter(self.hub.hands.values()))
        sent, real = [], self.hub.sock
        class Tap:
            def sendto(s, d, a): sent.append((d, a)); return real.sendto(d, a)
            def __getattr__(s, k): return getattr(real, k)
        self.hub.sock = Tap(); self.hub.do({"op": "wake", "ids": "all"}); self.until(self.states("W", 1))
        wake = next(d for d in sent if d[0].split(b",")[4] == b"W")
        self.hub.do({"op": "rest", "ids": "all"}); self.until(self.states("R", 1))
        real.sendto(*wake); time.sleep(1); self.assertEqual(self.hub.fleet()[0]["state"], "R")
        bad = wake[0].replace(b",W,", b",I,"); real.sendto(bad, wake[1]); real.sendto(b"\xff" * 300, wake[1]); real.sendto(b",,,,,", wake[1])
        time.sleep(.6); self.assertEqual(self.hub.fleet()[0]["state"], "R")

    def test_name_trim_reverse(self):
        self.hands(1); self.until(self.states("R", 1)); i = self.hub.fleet()[0]["id"]
        self.hub.do({"op": "name", "ids": [i], "name": "Lab, <b>1</b>"}); self.until(lambda: self.hub.fleet()[0]["name"] == "Lab b1b")
        self.hub.do({"op": "wake", "ids": [i]}); self.until(self.states("W", 1))
        self.hub.do({"op": "trim", "ids": [i], "joint": "ring", "trim": -3.5}); self.until(lambda: self.hub.fleet()[0]["trim"][2] == -3.5)
        self.assertEqual(self.hub.fleet()[0]["state"], "W")
        self.hub.do({"op": "trim", "ids": [i], "joint": "ring", "trim": -3.5, "reversed": True}); self.until(self.states("R", 1))

    def web_ask(self, path, token=TOKEN, body=None):
        r = urllib.request.Request(f"http://127.0.0.1:{self.web.server_port}{path}", data=body, headers={"X-Token": token})
        try:
            with urllib.request.urlopen(r) as f:
                return f.status
        except urllib.error.HTTPError as e:
            return e.code

    def test_web(self):
        self.assertEqual(self.web_ask("/"), 200); self.assertEqual(self.web_ask("/fleet"), 200)
        self.assertEqual(self.web_ask("/fleet", "bad"), 403); self.assertEqual(self.web_ask("/do", "bad", b'{"op":"stop"}'), 403)
        for b in (b"", b"[]", b"{}", b'{"op":"pose","ids":"all","angles":{"index":"x"}}', b'{"op":"pose","ids":"all","angles":3}', b'{"op":"wake","ids":5}', b'{"op":"pose","ids":"all","speed":NaN,"angles":{}}'):
            self.assertEqual(self.web_ask("/do", TOKEN, b), 400, b)
        self.assertEqual(self.web_ask("/../hub.py"), 404); self.assertEqual(self.web_ask("/fleet.key"), 404)


if __name__ == "__main__":
    unittest.main(verbosity=2)
