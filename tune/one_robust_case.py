"""견고성 시험 한 종류를 섭동별로 나눠 벌점·충돌 위치를 보는 진단 도구.

사용:  .venv/Scripts/python.exe tune/one_robust_case.py <tune.json> [germany_sdelay|ssafy_pdelay]
"""
import json
import os
import sys
import tempfile

WS = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, os.path.join(WS, "offline_test"))
sys.path.insert(0, os.path.join(WS, "tune"))
os.chdir(WS)
import run_race  # noqa: E402
import robust  # noqa: E402

over = json.load(open(sys.argv[1], encoding="utf-8")) if os.path.exists(sys.argv[1]) else json.loads(sys.argv[1])
case = sys.argv[2] if len(sys.argv) > 2 else "germany_sdelay"
name, kw, phys = [c for c in robust.CASES if c[0] == case][0]
for gm, sd in robust.PERT:
    ph = dict(phys)
    ph["mu"] = ph.get("mu", 10.0) * gm
    logp = os.path.join(tempfile.gettempdir(), "orc_%s_%.2f_%.2f.jsonl" % (case, gm, sd))
    if os.path.exists(logp):
        os.remove(logp)
    res = run_race.run(cfg_over=over or None, phys=ph, start_delay=sd, log=logp, **kw)
    c = res["Car1"]
    ev = []
    try:
        rows = [json.loads(l) for l in open(logp, encoding="utf-8")]
        last = -99.0
        for x in rows:
            nr = x.get("n_raw", x["n"])
            pen = abs(nr) > x.get("hl", 99) and abs(x["v"]) > 40
            if (pen or x.get("col")) and x["t"] - last > 2.0:
                last = x["t"]
                ev.append("%s s%.0f v%.0f n%+.1f psi%+.0f" % ("col" if x.get("col") else "pen", x["s"], x["v"], nr, x["psi"]))
    except Exception as e:  # noqa: BLE001
        ev.append(str(e))
    print("mu x%.2f start %.2f" % (gm, sd), {k: c.get(k) for k in ("finish", "collisions", "penalty_frames")}, ev[:4])
