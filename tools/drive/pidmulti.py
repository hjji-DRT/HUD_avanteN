"""Does the ECM answer several mode 01 PIDs in one request? (step 1 of the PID-combining test)

Run on the laptop, parked with the engine running, HUD on the same hotspot:
    python3 tools/drive/pidmulti.py [repeats]
Read-only: mode 01 requests to the ECM (0x7E0/0x7E8) through the HUD's /api/diag.
Writes logs/pidmulti_<date>.json and prints one line per request set.

For each set it reports:
  ok        every asked PID came back with a value (any order)
  partial   only some PIDs came back (often: only the first)
  refused   negative answer 7F 01 xx
  silent    no answer
and the median time of one HTTP round trip. That time includes Wi-Fi delay (tens of ms),
so it only shows big differences. A fair speed comparison needs a measurement inside
the firmware (step 2), made only if the combined sets come back "ok".
"""
import json, os, statistics, sys, time, urllib.request

HUD = os.environ.get("HUD", "http://hud.local")   # or HUD=http://<IP the hotspot gave the HUD>
HERE = os.path.dirname(os.path.abspath(__file__))
REPEATS = int(sys.argv[1]) if len(sys.argv) > 1 else 5
OUT = os.path.join(HERE, "..", "..", "logs", time.strftime("pidmulti_%Y%m%d_%H%M.json"))

# PID -> (data bytes, name, decode). 0x87: byte 0 = which values are present, 1-2 = MAP A in 1/32 kPa.
PIDS = {
    0x04: (1, "load", lambda d: d[0] * 100 / 255),
    0x0B: (1, "map", lambda d: d[0]),
    0x0C: (2, "rpm", lambda d: (d[0] * 256 + d[1]) / 4),
    0x0D: (1, "speed", lambda d: d[0]),
    0x0E: (1, "timing", lambda d: d[0] / 2 - 64),
    0x11: (1, "throttle", lambda d: d[0] * 100 / 255),
    0x87: (5, "map87", lambda d: (d[1] * 256 + d[2]) / 32 if d[0] & 1 else None),
}

# The sets the HUD would use, plus singles to compare with.
SETS = [
    [0x0C], [0x0D], [0x87], [0x0B],
    [0x0C, 0x0D],
    [0x0C, 0x87],
    [0x0C, 0x0D, 0x87],          # gauge page with PID 87
    [0x0C, 0x0D, 0x0B],          # gauge page with PID 0B
    [0x0C, 0x0D, 0x04, 0x0B, 0x0E, 0x11],   # six, as fastcap.py
]


def post(body, timeout=10):
    r = urllib.request.Request(HUD + "/api/diag", data=json.dumps(body).encode(),
                               headers={"Content-Type": "application/json"})
    return json.loads(urllib.request.urlopen(r, timeout=timeout).read())


def parse(rsp, asked):
    """41 pid data pid data ... -> ({name: value}, status). PIDs may come in any order."""
    if not rsp:
        return {}, "silent"
    if rsp[0] == 0x7F:
        return {}, f"refused (7F {' '.join(f'{b:02X}' for b in rsp[1:3])})"
    if rsp[0] != 0x41:
        return {}, f"odd answer {rsp[:4].hex()}"
    vals, i = {}, 1
    while i < len(rsp):
        pid = rsp[i]
        if pid not in PIDS or pid not in asked:
            break                       # padding or something we did not ask: stop here
        n, name, dec = PIDS[pid]
        d = rsp[i + 1:i + 1 + n]
        if len(d) < n:
            break
        v = dec(d)
        vals[name] = round(v, 2) if v is not None else None
        i += 1 + n
    got = sum(1 for p in asked if PIDS[p][1] in vals)
    if got == len(asked):
        return vals, "ok"
    return vals, f"partial {got}/{len(asked)}" if got else "no usable values"


def run_set(pids):
    req = "01" + "".join(f"{p:02X}" for p in pids)
    times, answers, statuses, last = [], [], [], {}
    for _ in range(REPEATS):
        t0 = time.time()
        try:
            a = post({"req": 0x7E0, "rsp": 0x7E8, "data": req, "timeout": 200})
            rsp = bytes.fromhex(a["rsp"]) if a.get("rsp") else None
        except Exception as e:
            rsp = None
            statuses.append(f"error {e}")
            continue
        times.append((time.time() - t0) * 1000)
        vals, st = parse(rsp, pids)
        statuses.append(st)
        answers.append(rsp.hex() if rsp else None)
        last = vals or last
        time.sleep(0.05)
    status = max(set(statuses), key=statuses.count) if statuses else "error"
    return {"req": req, "status": status, "all_status": statuses, "answers": answers,
            "ms_median": round(statistics.median(times)) if times else None, "values": last}


def main():
    info = post({"req": 0x7E0, "rsp": 0x7E8, "data": "010C", "timeout": 200})
    if not info.get("rsp"):
        sys.exit("ECM does not answer 01 0C: engine running? HUD in OBD mode?")
    results = []
    print(f"{'request':<18} {'status':<22} {'ms':>5}  values")
    for pids in SETS:
        r = run_set(pids)
        results.append(r)
        print(f"{r['req']:<18} {r['status']:<22} {r['ms_median'] or '-':>5}  {r['values']}", flush=True)
    os.makedirs(os.path.dirname(OUT), exist_ok=True)
    with open(OUT, "w") as f:
        json.dump({"time": time.strftime("%Y-%m-%d %H:%M:%S"), "repeats": REPEATS, "results": results}, f, indent=1)
    print("saved", os.path.abspath(OUT))
    combined = [r for r in results if len(r["req"]) > 4]
    if all(r["status"] == "ok" for r in combined):
        print("All combined requests answered in full: step 2 (firmware timing test) is worth doing.")
    else:
        print("Some combined requests were not answered in full: keep one PID per request.")


if __name__ == "__main__":
    main()
