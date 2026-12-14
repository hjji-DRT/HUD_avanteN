"""Record ECM data blocks while driving, to find the gear position and oil temperature.

Run on the laptop (joined to the same phone hotspot as the HUD):
    python3 tools/drive/drivecap.py [minutes]
Writes logs/drive_<date>.jsonl, one line per snapshot (about every 2 s).
Read-only: uses the HUD's /api/diag (service 0x22 only).
"""
import json, os, sys, time, urllib.request

HUD = os.environ.get("HUD", "http://hud.local")   # or HUD=http://<IP the hotspot gave the HUD>
HERE = os.path.dirname(os.path.abspath(__file__))
ECM_DIDS = json.load(open(os.path.join(HERE, "e0_dids.json")))
CLUSTER = [0xB001, 0xB008]          # 0x7C6: the cluster shows the gear above 10 km/h
minutes = float(sys.argv[1]) if len(sys.argv) > 1 else 40
out = os.path.join(HERE, "..", "..", "logs", time.strftime("drive_%Y%m%d_%H%M.jsonl"))


def post(body):
    r = urllib.request.Request(HUD + "/api/diag", data=json.dumps(body).encode(),
                               headers={"Content-Type": "application/json"})
    return json.loads(urllib.request.urlopen(r, timeout=20).read())


def live():
    return json.loads(urllib.request.urlopen(HUD + "/api/live", timeout=5).read())


end = time.time() + minutes * 60
n = 0
with open(out, "a") as f:
    print("writing", os.path.abspath(out))
    while time.time() < end:
        try:
            a = live()
            rec = {"t": time.time()}
            rec["ecm"] = post({"req": 0x7E0, "rsp": 0x7E8, "dids": ECM_DIDS, "timeout": 60})["data"]
            rec["clu"] = post({"req": 0x7C6, "rsp": 0x7CE, "dids": CLUSTER, "timeout": 60})["data"]
            b = live()
            rec["rpm"] = (a.get("rpm"), b.get("rpm"))
            rec["spd"] = (a.get("speed"), b.get("speed"))
            rec["ext"] = b.get("ext")
            rec["map"] = (a.get("map"), b.get("map"))
            rec["baro"] = b.get("baro")
            rec["gear"] = (b.get("gear"), b.get("in_gear"))
            f.write(json.dumps(rec) + "\n")
            f.flush()
            n += 1
            if n % 10 == 0:
                print(time.strftime("%H:%M:%S"), n, "rpm", b.get("rpm"), "km/h", b.get("speed"), flush=True)
        except Exception as e:
            f.write(json.dumps({"t": time.time(), "err": str(e)}) + "\n")
            f.flush()
            time.sleep(2)
print("done,", n, "snapshots")
