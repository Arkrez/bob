#!/usr/bin/env python3
"""LAN bridge for the Bambu A1 mini: you start it, it holds the login; Claude only reads and drops files.

    python3 bambu_bridge.py

Needs the access code in your macOS Keychain once (see bambu_send.py):
    security add-generic-password -s bambu-a1mini -a bblp -w

What it does, until you stop it with Ctrl-C:
  * Status: subscribes to the printer's MQTT reports and keeps a1mini/status.json up to date
    (state, percent, layer, minutes left, current job, errors). No secrets go in that file.
  * Queue: any .gcode.3mf put in a1mini/queue/ is uploaded and started when the printer is idle
    (IDLE / FINISH / FAILED), oldest first, then moved to a1mini/queue/sent/. Only put a file there once the
    plate is clear: the bridge can't see the bed.
"""
import json
import os
import pathlib
import shutil
import socket
import struct
import sys
import time

import bambu_send as bs

HERE = pathlib.Path(__file__).resolve().parent / "a1mini"
STATUS = HERE / "status.json"
QUEUE = HERE / "queue"
SENT = QUEUE / "sent"
IDLE_STATES = {"IDLE", "FINISH", "FAILED"}
KEEP = ("gcode_state", "mc_percent", "mc_remaining_time", "layer_num", "total_layer_num", "subtask_name",
        "gcode_file", "print_error", "hms", "nozzle_temper", "nozzle_target_temper", "bed_temper",
        "bed_target_temper", "spd_lvl", "wifi_signal", "sdcard", "fail_reason")


def enc_str(x):
    b = x.encode()
    return struct.pack("!H", len(b)) + b


def remaining(n):
    out = b""
    while True:
        d, n = n % 128, n // 128
        out += bytes([d | (0x80 if n else 0)])
        if not n:
            return out


class MQTT:
    def __init__(self, sn, code):
        self.sn, self.code = sn, code
        self.sock = None
        self.buf = b""
        self.pid = 1

    def connect(self):
        self.sock = bs.tls_ctx().wrap_socket(socket.create_connection((bs.HOST, 8883), timeout=15),
                                             server_hostname=bs.HOST)
        body = enc_str("MQTT") + bytes([4, 0xC2]) + struct.pack("!H", 60) + enc_str(f"bob-bridge-{os.getpid()}") \
            + enc_str("bblp") + enc_str(self.code)
        self.sock.sendall(bytes([0x10]) + remaining(len(body)) + body)
        ack = self._read_packet(15)
        if not ack or ack[0] >> 4 != 2 or ack[1][1] != 0:
            raise RuntimeError(f"MQTT login refused: {ack}")
        sub = struct.pack("!H", self._next()) + enc_str(f"device/{self.sn}/report") + bytes([0])
        self.sock.sendall(bytes([0x82]) + remaining(len(sub)) + sub)
        self.sock.settimeout(1.0)

    def _next(self):
        self.pid = self.pid % 65535 + 1
        return self.pid

    def publish(self, payload):
        msg = enc_str(f"device/{self.sn}/request") + json.dumps(payload).encode()
        self.sock.sendall(bytes([0x30]) + remaining(len(msg)) + msg)

    def ping(self):
        self.sock.sendall(bytes([0xC0, 0]))

    def _read_packet(self, timeout=None):
        if timeout:
            self.sock.settimeout(timeout)
        while True:
            if len(self.buf) >= 2:
                mult, n, i = 1, 0, 1
                while i < len(self.buf):
                    b = self.buf[i]
                    n += (b & 0x7F) * mult
                    mult *= 128
                    i += 1
                    if not b & 0x80:
                        break
                else:
                    i = None
                if i and len(self.buf) >= i + n:
                    head, body = self.buf[0], self.buf[i:i + n]
                    self.buf = self.buf[i + n:]
                    return head, body
            try:
                chunk = self.sock.recv(65536)
            except (socket.timeout, TimeoutError):
                return None
            if not chunk:
                raise ConnectionError("printer closed the connection")
            self.buf += chunk

    def messages(self):
        """Yield decoded report dicts as they arrive (None on a quiet second)."""
        pkt = self._read_packet()
        if pkt is None:
            yield None
            return
        head, body = pkt
        if head >> 4 == 3:                               # PUBLISH
            tlen = struct.unpack("!H", body[:2])[0]
            off = 2 + tlen + (2 if (head >> 1) & 3 else 0)
            try:
                yield json.loads(body[off:])
            except ValueError:
                yield None


def write_status(state, note=""):
    out = {k: state[k] for k in KEEP if k in state}
    out["updated"] = time.strftime("%Y-%m-%d %H:%M:%S")
    out["bridge_note"] = note
    out["queue"] = sorted(p.name for p in QUEUE.glob("*.gcode.3mf"))
    tmp = STATUS.with_suffix(".tmp")
    tmp.write_text(json.dumps(out, indent=1))
    tmp.replace(STATUS)


def start_job(m, code, path):
    name = bs.upload(str(path), code)
    m.publish({"print": {
        "sequence_id": "0", "command": "project_file", "param": "Metadata/plate_1.gcode",
        "project_id": "0", "profile_id": "0", "task_id": "0", "subtask_id": "0",
        "subtask_name": name.replace(".gcode.3mf", ""), "file": name, "url": f"file:///sdcard/{name}", "md5": "",
        "timelapse": False, "bed_type": "auto", "bed_levelling": True, "flow_cali": False,
        "vibration_cali": True, "layer_inspect": False, "use_ams": False, "ams_mapping": ""}})
    SENT.mkdir(parents=True, exist_ok=True)
    shutil.move(str(path), SENT / path.name)
    return name


def log(*a):
    print(time.strftime("%H:%M:%S"), *a, flush=True)


def main():
    QUEUE.mkdir(parents=True, exist_ok=True)
    code = bs.access_code()
    sn = bs.serial()
    state, note, last_sent = {}, "starting", 0.0
    while True:
        try:
            m = MQTT(sn, code)
            m.connect()
            log("connected; watching", QUEUE)
            m.publish({"pushing": {"sequence_id": "0", "command": "pushall"}})
            last_ping = last_push = last_write = time.time()
            while True:
                for msg in m.messages():
                    if msg and isinstance(msg.get("print"), dict):
                        p = msg["print"]
                        old = state.get("gcode_state")
                        state.update({k: v for k, v in p.items() if k in KEEP})
                        if state.get("gcode_state") != old:
                            log("state", old, "->", state.get("gcode_state"), state.get("subtask_name", ""))
                now = time.time()
                if now - last_ping > 30:
                    m.ping(); last_ping = now
                if now - last_push > 300:                # full refresh every 5 min
                    m.publish({"pushing": {"sequence_id": "0", "command": "pushall"}}); last_push = now
                jobs = sorted(QUEUE.glob("*.gcode.3mf"), key=lambda p: p.stat().st_mtime)
                if jobs and state.get("gcode_state") in IDLE_STATES and now - last_sent > 120:
                    log("sending", jobs[0].name)
                    write_status(state, f"uploading {jobs[0].name}")
                    name = start_job(m, code, jobs[0])
                    note, last_sent = f"sent {name} at {time.strftime('%H:%M')}", now
                    log(note)
                    state["gcode_state"] = "PREPARE"      # don't double-send before the next report
                if now - last_write > 5:
                    write_status(state, note); last_write = now
        except KeyboardInterrupt:
            write_status(state, "bridge stopped")
            log("stopped")
            return
        except Exception as e:                            # network blips: reconnect
            note = f"reconnecting after: {e}"
            log(note)
            try:
                write_status(state, note)
            except OSError:
                pass
            time.sleep(10)


if __name__ == "__main__":
    sys.path.insert(0, str(pathlib.Path(__file__).resolve().parent))
    main()
