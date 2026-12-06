"""Emit one line per notable event in the newest logs/fire_*.csv (for a live watch).

  python -I tools/fire_watch.py logs [resume_state_file]
"""
import csv, glob, json, os, sys, time

d = sys.argv[1]
state_file = sys.argv[2] if len(sys.argv) > 2 else None
st = {"pos": 0, "relay_on": False, "next_mark": 100, "last_state": None, "faultrun": 0,
      "heat_check_t": None, "heat_check_T": None, "warned_noheat": False, "peak": 0, "sp": None,
      "lowduty": False}
if state_file and os.path.exists(state_file):
    st.update(json.load(open(state_file)))
path = max(glob.glob(os.path.join(d, "fire_*.csv")), key=os.path.getmtime)


def say(msg):
    print(msg, flush=True)


while True:
    with open(path, encoding="utf-8") as f:
        f.seek(st["pos"])
        chunk = f.read()
        st["pos"] = f.tell()
    for row in csv.reader(chunk.splitlines()):
        if not row or row[0].startswith("#") or row[0] == "elapsed_s" or len(row) < 9:
            continue
        t, state, _, rawc, T, SP, duty, relay, err = row[:9]
        t = float(t); mins = t / 60
        try: T = float(T)
        except ValueError: continue
        st["peak"] = max(st["peak"], T)
        if state != st["last_state"]:
            say(f"[{mins:5.1f} min] state {st['last_state']} -> {state}, T={T:.0f} C")
            st["last_state"] = state
        if SP != st["sp"]:
            if st["sp"] is not None:
                say(f"[{mins:5.1f} min] setpoint {st['sp']} -> {SP}, T={T:.0f} C")
            st["sp"] = SP
        if relay == "ON" and not st["relay_on"]:
            say(f"[{mins:5.1f} min] relays ON, T={T:.0f} C")
            st["heat_check_t"], st["heat_check_T"] = t, T
        st["relay_on"] = relay == "ON" or st["relay_on"]
        if st["heat_check_t"] is not None and not st["warned_noheat"] and t - st["heat_check_t"] > 180:
            if T - st["heat_check_T"] < 3:
                say(f"[{mins:5.1f} min] WARNING relays on for 3 min but T only {st['heat_check_T']:.0f} -> {T:.0f} C: elements not heating? (isolator?)")
            else:
                say(f"[{mins:5.1f} min] heating confirmed: {st['heat_check_T']:.0f} -> {T:.0f} C in 3 min")
            st["warned_noheat"] = True
        while T >= st["next_mark"]:
            say(f"[{mins:5.1f} min] passed {st['next_mark']} C (duty {duty}%)")
            st["next_mark"] += 100
        # stall alarm: relays asked ON, well below setpoint, but under 2 C gained in 3 min
        # (a coil connector dropping out looks exactly like this)
        win = st.setdefault("win", [])
        win.append([t, T, relay == "ON"])
        while win and t - win[0][0] > 180:
            win.pop(0)
        try: below = float(SP) - T > 20
        except ValueError: below = False
        stalled = (state == "RUNNING" and below and len(win) > 300 and all(w[2] for w in win)
                   and T - win[0][1] < 2)
        if stalled and not st.get("stall_warned"):
            say(f"[{mins:5.1f} min] WARNING heating stalled: relays ON but {win[0][1]:.0f} -> {T:.0f} C in 3 min (coil connector?)")
            st["stall_warned"] = True
        elif not stalled and st.get("stall_warned") and T - win[0][1] >= 5:
            say(f"[{mins:5.1f} min] heating resumed, T={T:.0f} C")
            st["stall_warned"] = False
        st["faultrun"] = st["faultrun"] + 1 if err != "0b0" else 0
        if st["faultrun"] == 3:
            say(f"[{mins:5.1f} min] WARNING 3 thermocouple faults in a row ({err}); 6 stops the firing")
    if state_file:
        json.dump(st, open(state_file, "w"))
    if st["last_state"] and st["last_state"] not in ("RUNNING",) and st["relay_on"]:
        say(f"firing no longer RUNNING ({st['last_state']}); peak {st['peak']:.1f} C")
        break
    time.sleep(5)
