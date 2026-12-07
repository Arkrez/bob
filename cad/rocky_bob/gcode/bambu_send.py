#!/usr/bin/env python3
"""Send a sliced .gcode.3mf to the Bambu A1 mini over LAN and start it. Run it yourself:

    python3 bambu_send.py a1mini/M1_femur_hippod.gcode.3mf

The printer's access code is read from your macOS Keychain (never from a file or the command line).
Save it once (the last -w makes `security` prompt for it, so it never lands in shell history):

    security add-generic-password -s bambu-a1mini -a bblp -w

A microSD card must be in the printer: LAN prints are uploaded to it first.
Uses only the standard library: FTPS (port 990) for the upload, a minimal MQTT publish (port 8883) to start.
"""
import ftplib
import json
import os
import pathlib
import socket
import ssl
import struct
import subprocess
import sys
import time

HOST = "10.0.0.18"
KEYCHAIN_SERVICE = "bambu-a1mini"


def access_code():
    r = subprocess.run(["security", "find-generic-password", "-s", KEYCHAIN_SERVICE, "-w"],
                       capture_output=True, text=True)
    if r.returncode:
        sys.exit("No access code in the Keychain yet. Run: security add-generic-password -s bambu-a1mini -a bblp -w")
    return r.stdout.strip()


# The printer's serial, from OrcaSlicer's device list, kept out of git in printer_serial.txt next to this file.
_SERIAL_FILE = pathlib.Path(__file__).with_name("printer_serial.txt")
SERIAL = _SERIAL_FILE.read_text().strip() if _SERIAL_FILE.exists() else ""


def serial():
    """The printer's serial. Falls back to its SSDP broadcast on UDP 2021, which fails while OrcaSlicer is open."""
    if SERIAL:
        return SERIAL
    s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    s.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
    if hasattr(socket, "SO_REUSEPORT"):
        s.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEPORT, 1)
    s.bind(("", 2021))
    s.settimeout(3)
    end = time.time() + 20
    while time.time() < end:
        try:
            data, addr = s.recvfrom(4096)
        except socket.timeout:
            continue
        if addr[0] != HOST:
            continue
        for line in data.decode(errors="replace").splitlines():
            if line.upper().startswith("USN:"):
                return line.split(":", 1)[1].strip()
    sys.exit(f"No broadcast from {HOST} in 20 s: is the printer on and on the network?")


def tls_ctx():
    ctx = ssl.create_default_context()
    ctx.check_hostname = False
    ctx.verify_mode = ssl.CERT_NONE        # the printer uses a self-signed certificate
    return ctx


class ImplicitFTPS(ftplib.FTP_TLS):
    """FTPS with TLS from the first byte (port 990), reusing the session on the data channel as the printer requires."""
    def connect(self, host="", port=0, timeout=-999, source_address=None):
        super().connect(host, port, timeout, source_address)
        return self.welcome

    def _set_sock(self, sock):
        self.sock = self.context.wrap_socket(sock, server_hostname=self.host)
        self.file = self.sock.makefile("r", encoding=self.encoding)

    def ntransfercmd(self, cmd, rest=None):
        conn, size = ftplib.FTP.ntransfercmd(self, cmd, rest)
        if self._prot_p:
            conn = self.context.wrap_socket(conn, server_hostname=self.host, session=self.sock.session)
        return conn, size

    def storbinary(self, cmd, fp, blocksize=8192, callback=None, rest=None):
        """Like ftplib's, minus conn.unwrap(): the printer never answers TLS close_notify, so unwrap hangs forever."""
        self.voidcmd("TYPE I")
        with self.transfercmd(cmd, rest) as conn:
            while buf := fp.read(blocksize):
                conn.sendall(buf)
        return self.voidresp()


def upload(path, code):
    ftp = ImplicitFTPS(context=tls_ctx(), timeout=60)     # timeout also covers the data connection
    ftp.host, ftp.port = HOST, 990
    raw = socket.create_connection((HOST, 990), timeout=30)
    ftp._set_sock(raw)
    ftp.af = raw.family
    ftp.welcome = ftp.getresp()
    ftp.login("bblp", code)
    ftp.prot_p()
    name = os.path.basename(path)
    with open(path, "rb") as f:
        ftp.storbinary(f"STOR {name}", f, blocksize=64 * 1024)
    ftp.quit()
    return name


def mqtt_publish(sn, code, payload):
    def s(x):
        b = x.encode()
        return struct.pack("!H", len(b)) + b

    def remaining(n):
        out = b""
        while True:
            d, n = n % 128, n // 128
            out += bytes([d | (0x80 if n else 0)])
            if not n:
                return out

    sock = tls_ctx().wrap_socket(socket.create_connection((HOST, 8883), timeout=15), server_hostname=HOST)
    var = s("MQTT") + bytes([4, 0xC2]) + struct.pack("!H", 60)          # MQTT 3.1.1, username+password, clean
    body = var + s("bob-send") + s("bblp") + s(code)
    sock.sendall(bytes([0x10]) + remaining(len(body)) + body)
    ack = sock.recv(4)
    if len(ack) < 4 or ack[0] != 0x20 or ack[3] != 0:
        sys.exit(f"Printer refused the MQTT login (CONNACK {ack.hex()}): check the access code, LAN Only / Developer Mode")
    msg = s(f"device/{sn}/request") + json.dumps(payload).encode()
    sock.sendall(bytes([0x30]) + remaining(len(msg)) + msg)              # PUBLISH, QoS 0
    time.sleep(1)
    sock.sendall(bytes([0xE0, 0]))                                        # DISCONNECT
    sock.close()


def main():
    if len(sys.argv) != 2 or not sys.argv[1].endswith(".gcode.3mf"):
        sys.exit(__doc__)
    path = sys.argv[1]
    code = access_code()
    sn = serial()
    print(f"printer {HOST} serial {sn[:4]}…")
    name = upload(path, code)
    print(f"uploaded {name} to the SD card")
    mqtt_publish(sn, code, {"print": {
        "sequence_id": "0", "command": "project_file", "param": "Metadata/plate_1.gcode",
        "project_id": "0", "profile_id": "0", "task_id": "0", "subtask_id": "0",
        "subtask_name": name.replace(".gcode.3mf", ""), "file": name, "url": f"file:///sdcard/{name}", "md5": "",
        "timelapse": False, "bed_type": "auto", "bed_levelling": True, "flow_cali": False,
        "vibration_cali": True, "layer_inspect": False, "use_ams": False, "ams_mapping": ""}})
    print("start command sent: check the printer screen")


if __name__ == "__main__":
    main()
