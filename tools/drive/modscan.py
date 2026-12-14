"""Find which modules answer on the OBD port and what data blocks they have. Parked only.

Run on the laptop (same phone hotspot as the HUD), car parked, ignition on (engine may run):
    python3 tools/drive/modscan.py            # steps 1-3
    python3 tools/drive/modscan.py --sniff    # also step 4 (HUD restarts twice)

1. Version (DID F100, Hyundai "long description") from every known module address.
   Addresses from comma.ai opendbc (car/hyundai/values.py, fingerprints.py, CN7 entries).
2. DID scan of the modules that answered (not the ECM: its E0xx blocks are known):
   0100-01FF, B000-B3FF, C000-C1FF, E000-E0FF. About 1-2 minutes per module.
3. Writes logs/modscan_<date>.json, and main/raw_items.h can then take the new blocks.
4. --sniff: puts the HUD in SNIFF (listen only) for 30 s to see whether the gateway passes
   C-CAN broadcast frames (0x316, 0x492 ...) to the OBD port, then back to OBD mode.

Read-only: service 22 only (the HUD's /api/diag refuses anything else). Stops if the car moves.
"""
import json, os, sys, time, urllib.request

HUD = os.environ.get("HUD", "http://hud.local")   # or HUD=http://<IP the hotspot gave the HUD>
HERE = os.path.dirname(os.path.abspath(__file__))
OUT = os.path.join(HERE, "..", "..", "logs", time.strftime("modscan_%Y%m%d_%H%M.json"))

MODULES = [  # request id, name (answer id = request + 8)
    (0x7E0, "engine ECM"), (0x7E1, "transmission"), (0x7D0, "front radar (SCC)"),
    (0x7D1, "ESC / ABS"), (0x7D2, "airbag"), (0x7D4, "steering MDPS"),
    (0x7C4, "front camera (LKA)"), (0x7C6, "cluster"), (0x7A0, "BCM"), (0x7A6, "body 7A6"),
    (0x7B1, "parking assist"), (0x7B3, "air conditioning"), (0x7B7, "corner radar"),
    (0x730, "ADAS driving"),
]
RANGES = [(0x0100, 0x01FF), (0xB000, 0xB3FF), (0xC000, 0xC1FF), (0xE000, 0xE0FF)]
KNOWN = {0x7E0}             # ECM blocks are already known (tools/drive/e0_dids.json)


def post(path, body, timeout=10):
    r = urllib.request.Request(HUD + path, data=json.dumps(body).encode(),
                               headers={"Content-Type": "application/json"})
    return json.loads(urllib.request.urlopen(r, timeout=timeout).read())


def get(path, timeout=5):
    return urllib.request.urlopen(HUD + path, timeout=timeout).read()


def parked():
    try:
        s = json.loads(get("/api/live"))
        return s.get("speed", 0) in (0, -1)
    except Exception:
        return True     # cannot tell: the scans are read-only, go on


def version(req):
    a = post("/api/diag", {"req": req, "rsp": req + 8, "data": "22F100", "timeout": 120})
    h = a.get("rsp")
    if not h:
        return None if a.get("n", -1) <= 0 else "negative " + str(a.get("n"))
    b = bytes.fromhex(h)
    if b[0] == 0x62:
        t = b[5:] if b[3:5] == b"\xf1\x00" else b[3:]
        return "".join(c if 32 <= ord(c) < 127 else " " for c in t.decode("latin-1")).strip()
    return "negative %02X" % b[2] if b[0] == 0x7F and len(b) > 2 else h


def sniff(seconds=30):
    print("\n4. SNIFF for %d s (HUD restarts)" % seconds)
    post("/api/config", {"mode": 2})
    time.sleep(12)
    ids, since, end = {}, 0, time.time() + seconds
    try:
        while time.time() < end:
            r = urllib.request.urlopen(HUD + "/api/log?since=%d" % since, timeout=5)
            since = int(r.headers.get("X-Next", since))
            for line in r.read().decode("utf-8", "replace").splitlines():
                p = line.split("can: ")
                if len(p) > 1:
                    cid = p[1].split()[0]
                    ids[cid] = ids.get(cid, 0) + 1
            time.sleep(0.3)
    finally:
        post("/api/config", {"mode": 0})
        print("   back to OBD mode (HUD restarts)")
    print("   %d different frame ids:" % len(ids), " ".join(sorted(ids)))
    return ids


def main():
    res = {"time": time.strftime("%Y-%m-%d %H:%M:%S"), "versions": {}, "dids": {}}
    print("1. Module versions (F100)")
    for req, name in MODULES:
        try:
            v = version(req)
        except Exception as e:
            v = "error " + str(e)
        res["versions"]["%03X" % req] = {"name": name, "f100": v}
        print("   %03X %-20s %s" % (req, name, v if v else "no answer"))

    targets = [req for req, _ in MODULES if req not in KNOWN and res["versions"]["%03X" % req]["f100"]]
    print("\n2. DID scan of", " ".join("%03X" % t for t in targets) or "nothing")
    for req in targets:
        found = {}
        for a, b in RANGES:
            if not parked():
                print("   the car is moving: scan stopped")
                break
            r = post("/api/diag", {"req": req, "rsp": req + 8, "from": a, "to": b, "timeout": 50},
                     timeout=180)
            for e in r.get("found", []):
                found["%04X" % e["did"]] = e["data"]
            print("   %03X %04X-%04X: %d blocks (negative %d, silent %d)" %
                  (req, a, b, len(r.get("found", [])), r.get("negative", 0), r.get("silent", 0)))
        res["dids"]["%03X" % req] = found
        json.dump(res, open(OUT, "w"), indent=1)

    if "--sniff" in sys.argv:
        res["sniff"] = sniff()
    json.dump(res, open(OUT, "w"), indent=1)
    print("\nsaved", os.path.abspath(OUT))


if __name__ == "__main__":
    main()
