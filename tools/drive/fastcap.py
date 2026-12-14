"""Fast, time-aligned drive recording for knock (ignition retard) and boost work.

Run on the laptop (joined to the same phone hotspot as the HUD):
    python3 tools/drive/fastcap.py [minutes]
Writes logs/fast_<date>.jsonl, one line per request.

What it reads (read-only, through the HUD's /api/diag, services 01 and 22 only):
  "f"  every loop (aim 5-10 per second): ONE mode 01 request with six PIDs, so rpm, speed,
       load, manifold pressure, ignition advance and throttle come from the same moment.
  "s"  about every 1 s: coolant, catalyst, pedal, fuel level, fuel trims (one request).
  "b"  about every 3 s: ECM E091 (oil, neutral bit, exhaust candidate) and E011 (gear).
  "w"  about every 30 s: every ECM E0xx block (to find learning values, as drivecap.py).
Each line: {"t": time, "k": kind, ...decoded values or hex}.

If the ECM refuses six PIDs in one request, it falls back to one PID per request
(slower, still time-stamped) and says so once.

Gear mode, for neutral / clutch questions (does E011 show a gear while coasting in N?):
    python3 tools/drive/fastcap.py [minutes] --gear
Writes logs/gear_<date>.jsonl, about 10 lines per second, each
    {"t", "k": "g", "rpm", "speed", "e011": byte 13 or null, "ms": time of the whole pair}
rpm/speed and E011 are read back to back (tens of ms apart, "ms" says how far).
Suggested runs at about 40 km/h on a quiet road: lever to N with the clutch UP and roll
for 5 s; then lever to N with the clutch DOWN and roll for 5 s; say the times aloud or note them.
"""
import json, os, sys, time, urllib.request

HUD = os.environ.get("HUD", "http://hud.local")   # or HUD=http://<IP the hotspot gave the HUD>
HERE = os.path.dirname(os.path.abspath(__file__))
ECM_DIDS = json.load(open(os.path.join(HERE, "e0_dids.json")))
ARGS = [a for a in sys.argv[1:] if not a.startswith("--")]
GEAR_MODE = "--gear" in sys.argv[1:]
minutes = float(ARGS[0]) if ARGS else 60
out = os.path.join(HERE, "..", "..", "logs",
                   time.strftime(("gear" if GEAR_MODE else "fast") + "_%Y%m%d_%H%M.jsonl"))

# PID -> (data bytes, name, decode)
PIDS = {
    0x04: (1, "load", lambda d: d[0] * 100 / 255),
    0x05: (1, "coolant", lambda d: d[0] - 40),
    0x06: (1, "stft", lambda d: (d[0] - 128) * 100 / 128),
    0x07: (1, "ltft", lambda d: (d[0] - 128) * 100 / 128),
    0x0B: (1, "map", lambda d: d[0]),                         # kPa absolute
    0x0C: (2, "rpm", lambda d: (d[0] * 256 + d[1]) / 4),
    0x0D: (1, "speed", lambda d: d[0]),
    0x0E: (1, "timing", lambda d: d[0] / 2 - 64),             # degrees before TDC
    0x11: (1, "throttle", lambda d: d[0] * 100 / 255),
    0x2F: (1, "fuel", lambda d: d[0] * 100 / 255),
    0x33: (1, "baro", lambda d: d[0]),
    0x3C: (2, "catalyst", lambda d: (d[0] * 256 + d[1]) / 10 - 40),
    0x49: (1, "pedal", lambda d: d[0] * 100 / 255),
}
FAST = [0x0C, 0x0D, 0x04, 0x0B, 0x0E, 0x11]
SLOW = [0x05, 0x3C, 0x49, 0x2F, 0x06, 0x07]


def post(body, timeout=10):
    r = urllib.request.Request(HUD + "/api/diag", data=json.dumps(body).encode(),
                               headers={"Content-Type": "application/json"})
    return json.loads(urllib.request.urlopen(r, timeout=timeout).read())


def ecm_raw(hexreq, timeout_ms=80):
    """One request to the ECM, raw answer bytes or None."""
    a = post({"req": 0x7E0, "rsp": 0x7E8, "data": hexreq, "timeout": timeout_ms})
    h = a.get("rsp")
    return bytes.fromhex(h) if h else None


def parse_mode01(rsp, asked):
    """41 pid data pid data ... -> {name: value}. Stops at the first unknown PID."""
    vals = {}
    if not rsp or rsp[0] != 0x41:
        return vals
    i = 1
    while i < len(rsp):
        pid = rsp[i]
        if pid not in PIDS or pid not in asked:
            break
        n, name, dec = PIDS[pid]
        d = rsp[i + 1:i + 1 + n]
        if len(d) < n:
            break
        vals[name] = round(dec(d), 2)
        i += 1 + n
    return vals


multi_ok = None


def read_pids(pids):
    """Six PIDs in one request when the ECM allows it, else one by one."""
    global multi_ok
    if multi_ok is not False:
        vals = parse_mode01(ecm_raw("01" + "".join(f"{p:02X}" for p in pids)), pids)
        if len(vals) == len(pids):
            multi_ok = True
            return vals
        if multi_ok is None:
            multi_ok = False
            print("ECM does not answer several PIDs in one request: one by one (slower)")
    vals = {}
    for p in pids:
        vals.update(parse_mode01(ecm_raw(f"01{p:02X}"), [p]))
    return vals


GEAR_BYTE = 13                  # E011 byte 13: ECU gear, 0 = none


def gear_main():
    """rpm + speed and E011 back to back, as fast as the HUD answers (~10/s)."""
    end = time.time() + minutes * 60
    n, t_rate, n_rate = 0, time.time(), 0
    with open(out, "a") as f:
        print("writing", os.path.abspath(out))
        while time.time() < end:
            try:
                t0 = time.time()
                rec = {"t": round(t0, 3), "k": "g"}
                rec.update(read_pids([0x0C, 0x0D]))
                rsp = ecm_raw("22E011")
                ok = rsp and len(rsp) > 3 + GEAR_BYTE and rsp[0] == 0x62
                rec["e011"] = rsp[3 + GEAR_BYTE] if ok else None
                rec["ms"] = round((time.time() - t0) * 1000)
                f.write(json.dumps(rec) + "\n")
                f.flush()
                n += 1
                n_rate += 1
                if time.time() - t_rate >= 10:
                    print(time.strftime("%H:%M:%S"), f"{n_rate / (time.time() - t_rate):.1f}/s",
                          f"rpm {rec.get('rpm', '-')} km/h {rec.get('speed', '-')} E011 {rec['e011']}",
                          flush=True)
                    t_rate, n_rate = time.time(), 0
            except Exception as e:      # HUD out of reach for a moment: keep going
                print(time.strftime("%H:%M:%S"), "error:", e, flush=True)
                time.sleep(1)
    print("done:", n, "samples")


def main():
    if GEAR_MODE:
        return gear_main()
    end = time.time() + minutes * 60
    next_s = next_b = next_w = 0.0
    n = 0
    t_rate, n_rate = time.time(), 0
    with open(out, "a") as f:
        print("writing", os.path.abspath(out))
        while time.time() < end:
            try:
                now = time.time()
                fast = {"t": round(now, 3), "k": "f"}
                fast.update(read_pids(FAST))
                f.write(json.dumps(fast) + "\n")
                n += 1
                n_rate += 1
                if now >= next_s:
                    next_s = now + 1.0
                    rec = {"t": round(time.time(), 3), "k": "s"}
                    rec.update(read_pids(SLOW))
                    f.write(json.dumps(rec) + "\n")
                if now >= next_b:
                    next_b = now + 3.0
                    d = post({"req": 0x7E0, "rsp": 0x7E8, "dids": [0xE091, 0xE011], "timeout": 80})["data"]
                    f.write(json.dumps({"t": round(time.time(), 3), "k": "b", "ecm": d}) + "\n")
                if now >= next_w:
                    next_w = now + 30.0
                    d = post({"req": 0x7E0, "rsp": 0x7E8, "dids": ECM_DIDS, "timeout": 60}, timeout=30)["data"]
                    f.write(json.dumps({"t": round(time.time(), 3), "k": "w", "ecm": d}) + "\n")
                f.flush()
                if time.time() - t_rate >= 30:
                    rate = n_rate / (time.time() - t_rate)
                    print(time.strftime("%H:%M:%S"), f"{n} fast samples, {rate:.1f}/s,",
                          f"rpm {fast.get('rpm', '-')} map {fast.get('map', '-')} timing {fast.get('timing', '-')}", flush=True)
                    t_rate, n_rate = time.time(), 0
            except Exception as e:      # HUD out of reach for a moment: keep going
                print(time.strftime("%H:%M:%S"), "error:", e, flush=True)
                time.sleep(1)
    print("done:", n, "fast samples")


if __name__ == "__main__":
    main()
