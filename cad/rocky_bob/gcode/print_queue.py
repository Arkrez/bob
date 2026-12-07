"""Print queue for the AD5M: for each job, wait until the printer is READY (the user has cleared the bed and
tapped the screen), upload it raw over 8899 the way Orca does, and start it."""
import socket, sys, time
HOST = ("10.0.0.11", 8899)
JOBS = [a.split("=", 1) for a in sys.argv[1:]]   # name=path


def cmd(c, wait=0.6):
    s = socket.create_connection(HOST, timeout=10)
    s.sendall(f"~{c}\r\n".encode()); time.sleep(wait)
    out = s.recv(4096); s.close(); return out.decode(errors="replace")


def status():
    try:
        return next((l for l in cmd("M119").splitlines() if "MachineStatus" in l), "?")
    except OSError as e:
        return f"unreachable {e}"


def log(*a):
    print(time.strftime("%m-%d %H:%M:%S"), *a, flush=True)


for name, path in JOBS:
    log("waiting for READY before", name)
    while "READY" not in status():
        time.sleep(15)
    data = open(path, "rb").read()
    s = socket.create_connection(HOST, timeout=120)
    def c(x, w=0.7):
        s.sendall((x + "\r\n").encode()); time.sleep(w); return s.recv(4096).decode(errors="ignore").strip()
    c("~M601 S1")
    c(f"~M28 {len(data)} 0:/user/{name}")
    s.sendall(data); time.sleep(3)
    r29 = c("~M29", 2)
    r23 = c(f"~M23 0:/user/{name}", 2)
    c("~M602"); s.close()
    log("started", name, "|", r29.replace("\r\n", " "), "|", r23.replace("\r\n", " "))
    time.sleep(90)
    log("status after start:", status())
    while "BUILDING_FROM_SD" in status():   # wait for this job to end before waiting on READY again
        time.sleep(60)
    log("finished", name, status())
log("queue done")
