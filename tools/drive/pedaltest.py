"""Find the clutch switch and the gear lever (neutral) signal on D-CAN. Parked test.

Run on the laptop, in the driver's seat, HUD on the same hotspot:
    python3 tools/drive/pedaltest.py
Engine running (the clutch switch is surest then), parking brake on, on level ground.
The script tells you what to do; press Enter once you hold the pedal or lever in place.
It then reads every known block a few times while you hold it.

Part 1, clutch:  lever in N, clutch UP / DOWN, three times each.
Part 2, lever:   clutch held DOWN all the time, lever N / 1st / N / 2nd ..., so only
                 the lever position changes.

Read-only (service 22 through /api/diag). Stops if the car moves.
Writes logs/pedaltest_<date>.json and prints the bytes and bits that follow the
pedal or the lever: the same value in every sample of one position, a different value
in the other position(s).
"""
import json, os, sys, time, urllib.request

HUD = os.environ.get("HUD", "http://hud.local")   # or HUD=http://<IP the hotspot gave the HUD>
HERE = os.path.dirname(os.path.abspath(__file__))
OUT = os.path.join(HERE, "..", "..", "logs", time.strftime("pedaltest_%Y%m%d_%H%M.json"))
SAMPLES = 3                     # full reads per held position

MODULES = [                     # (req, rsp, name, DIDs)
    (0x7E0, 0x7E8, "ECM", json.load(open(os.path.join(HERE, "e0_dids.json")))),
    (0x7A0, 0x7A8, "BCM", list(range(0xB001, 0xB014)) + [0xBA07, 0xBF01, 0xBF02]),
    (0x7A6, 0x7AE, "BODY", [0xB301, 0xB302, 0xB303]),
    (0x7C6, 0x7CE, "CLU", list(range(0xB001, 0xB009))),
]

CLUTCH = [("UP", "Lever in N. Clutch pedal UP (foot off)."),
          ("DOWN", "Lever in N. Clutch pedal fully DOWN and hold.")] * 3
LEVER = [("N", "Clutch DOWN and hold. Lever in N."),
         ("1", "Clutch DOWN and hold. Lever in 1st."),
         ("N", "Clutch DOWN and hold. Lever in N."),
         ("2", "Clutch DOWN and hold. Lever in 2nd."),
         ("N", "Clutch DOWN and hold. Lever in N."),
         ("1", "Clutch DOWN and hold. Lever in 1st."),
         ("N", "Clutch DOWN and hold. Lever in N."),
         ("2", "Clutch DOWN and hold. Lever in 2nd."),
         ("N", "Clutch DOWN and hold. Lever back in N. Then release the clutch.")]


def post(body, timeout=30):
    r = urllib.request.Request(HUD + "/api/diag", data=json.dumps(body).encode(),
                               headers={"Content-Type": "application/json"})
    return json.loads(urllib.request.urlopen(r, timeout=timeout).read())


def live():
    return json.loads(urllib.request.urlopen(HUD + "/api/live", timeout=5).read())


def read_all():
    """{"ECM:E011": bytes or None, ...}"""
    out = {}
    for req, rsp, name, dids in MODULES:
        d = post({"req": req, "rsp": rsp, "dids": dids, "timeout": 60})["data"]
        for k, v in d.items():
            out[f"{name}:{k}"] = v
    return out


def check_parked():
    s = live().get("speed")
    if s not in (None, 0) and s > 0:
        sys.exit(f"car is moving ({s} km/h): stopped")


def run_part(steps):
    samples = []                # (label, {block: hex})
    for label, text in steps:
        input(f"\n>>> {text}\n    Press Enter when in place ...")
        check_parked()
        for k in range(SAMPLES):
            samples.append((label, read_all()))
            print(f"    [{label}] sample {k + 1}/{SAMPLES}", flush=True)
    return samples


def analyse(samples):
    """Bytes/bits whose value is the same in every sample of one label and differs
    between labels. Returns a list of (block, byte, mask or None, {label: value})."""
    labels = sorted({l for l, _ in samples})
    blocks = sorted({b for _, s in samples for b in s})
    hits = []
    for b in blocks:
        rows = [(l, bytes.fromhex(s[b])) for l, s in samples if s.get(b)]
        if len(rows) < len(samples):
            continue                            # block missing in some samples
        n = min(len(r) for _, r in rows)
        for i in range(n):
            per = {l: {r[i] for ll, r in rows if ll == l} for l in labels}
            if all(len(v) == 1 for v in per.values()):
                vals = {l: next(iter(v)) for l, v in per.items()}
                if len(set(vals.values())) == len(labels):
                    hits.append((b, i, None, vals))     # whole byte tells every label apart
                    continue
            for bit in range(8):
                m = 1 << bit
                pb = {l: {(r[i] & m) != 0 for ll, r in rows if ll == l} for l in labels}
                if all(len(v) == 1 for v in pb.values()) and len({next(iter(v)) for v in pb.values()}) > 1:
                    hits.append((b, i, m, {l: int(next(iter(v))) for l, v in pb.items()}))
    return hits


def report(title, hits):
    print(f"\n== {title}: {len(hits)} candidates")
    for b, i, m, vals in hits[:40]:
        what = f"byte {i:3d}" + (f" bit 0x{m:02X}" if m else "     (whole)")
        v = "  ".join(f"{l}={x if m else f'0x{x:02X}'}" for l, x in vals.items())
        print(f"  {b:<10} {what}   {v}")
    if len(hits) > 40:
        print(f"  ... {len(hits) - 40} more in the saved file")


def main():
    info = post({"req": 0x7E0, "rsp": 0x7E8, "data": "010C", "timeout": 200})
    if not info.get("rsp"):
        sys.exit("ECM does not answer: ignition on? HUD in OBD mode?")
    check_parked()
    print("Parking brake on, engine running. About 5 minutes. Ctrl-C stops at any time.")
    print("Each held position takes a few seconds to read; keep holding until the next prompt.")
    clutch = run_part(CLUTCH)
    lever = run_part(LEVER)
    hc, hl = analyse(clutch), analyse(lever)
    report("clutch (lever in N)", hc)
    report("lever (clutch down)", hl)
    os.makedirs(os.path.dirname(OUT), exist_ok=True)
    with open(OUT, "w") as f:
        json.dump({"time": time.strftime("%Y-%m-%d %H:%M:%S"),
                   "clutch": clutch, "lever": lever,
                   "clutch_hits": [[b, i, m, v] for b, i, m, v in hc],
                   "lever_hits": [[b, i, m, v] for b, i, m, v in hl]}, f)
    print("\nsaved", os.path.abspath(OUT))


if __name__ == "__main__":
    main()
