"""Start a firing over serial and log it, over ONE connection, until it ends.

  python -I tools/fire_logger.py COM82 logs/ <cmdfile> [--start]

Writes logs/fire_<timestamp>.csv (first lines: firmware version from `status`) and a
.log with every raw line. Any line written into <cmdfile> (e.g. "stop", "status") is
sent to the board and the file is emptied. Exits when the firing completes, faults or
is stopped, or after 6 h.
"""
import csv, os, re, sys, time
import serial

port, outdir, cmdfile = sys.argv[1], sys.argv[2], sys.argv[3]
do_start = "--start" in sys.argv
os.makedirs(outdir, exist_ok=True)
stamp = time.strftime("%Y%m%d_%H%M")
csv_path = os.path.join(outdir, f"fire_{stamp}.csv")
raw = open(os.path.join(outdir, f"fire_{stamp}.log"), "w", encoding="utf-8", buffering=1)
open(cmdfile, "w").close()

READ = re.compile(r"\[(\w+)\] #(\d+) raw=(\S+) T=(\S+) SP=(\S+) duty=(\S+)% relay=(\w+) err=(\w+)")
t0 = time.time()
s = None


def connect():
    global s
    while True:
        try:
            s = serial.Serial(port, 115200, timeout=0.2)
            return
        except Exception as e:
            print(f"{time.time()-t0:7.0f}s serial open failed: {e}", flush=True)
            time.sleep(2)


def send(cmd):
    try:
        s.write((cmd + "\n").encode())
        print(f"{time.time()-t0:7.0f}s >> {cmd}", flush=True)
    except Exception as e:
        print(f"{time.time()-t0:7.0f}s send failed: {e}", flush=True)


connect()
time.sleep(0.5)
send("status")
buf, header_done, started, last_state, last_print = "", False, False, None, 0
f = open(csv_path, "w", newline="", encoding="utf-8", buffering=1)
w = csv.writer(f)
pending_header = []
end_reason = "timeout 6 h"
peak = 0.0

while time.time() - t0 < 6 * 3600:
    try:
        buf += s.read(4096).decode("utf-8", "replace")
    except Exception as e:
        print(f"{time.time()-t0:7.0f}s serial lost: {e}", flush=True)
        time.sleep(2); connect(); continue
    try:
        cmds = open(cmdfile).read().strip()
        if cmds:
            open(cmdfile, "w").close()
            for c in cmds.splitlines():
                send(c.strip())
    except FileNotFoundError:
        pass
    while "\n" in buf:
        line, buf = buf.split("\n", 1)
        line = line.strip()
        if not line:
            continue
        el = time.time() - t0
        raw.write(f"{el:.1f}\t{line}\n")
        if not header_done and line.startswith("[status]"):
            pending_header.append(line)
            if "wifi" in line:
                for h in pending_header:
                    w.writerow([f"# {h}"])
                w.writerow([f"# logger started {time.strftime('%Y-%m-%d %H:%M:%S')}"])
                w.writerow(["elapsed_s", "state", "reading", "raw_C", "T_C", "SP_C", "duty_pct", "relay", "err"])
                header_done = True
                if do_start and not started:
                    send("start"); started = True
            continue
        m = READ.search(line)
        if m:
            state = m.group(1)
            if header_done:
                w.writerow([f"{el:.1f}"] + list(m.groups()))
            try:
                peak = max(peak, float(m.group(4)))
            except ValueError:
                pass
            if state != last_state or el - last_print > 300:
                print(f"{el:7.0f}s {state} T={m.group(4)} SP={m.group(5)} duty={m.group(6)}% relay={m.group(7)} err={m.group(8)} peak={peak:.0f}", flush=True)
                last_print = el
            if started and last_state == "RUNNING" and state != "RUNNING":
                end_reason = f"state {state}"
            last_state = state
        elif not line.startswith("WiFi") and "wifi:" not in line:
            print(f"{el:7.0f}s {line}", flush=True)
    if end_reason != "timeout 6 h":
        break
    time.sleep(0.05)

send("status")
time.sleep(1.5)
try:
    for line in s.read(8192).decode("utf-8", "replace").splitlines():
        raw.write(f"end\t{line}\n")
        if line.startswith("[status]"):
            print(line, flush=True)
except Exception:
    pass
print(f"ENDED: {end_reason}, peak {peak:.1f} C, csv {csv_path}", flush=True)
