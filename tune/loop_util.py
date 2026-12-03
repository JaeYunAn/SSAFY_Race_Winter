# -*- coding: utf-8 -*-
"""자동 개선 반복 보조: trials.jsonl 집계와 채택 판정.

  loop_util.py summary <label>            : 그 label 의 맵별 기록·충돌·벌점·리셋
  loop_util.py judge <label> [dev|val]    : state.json 기준과 비교해 채택 기준 판정 (dev = 10·31, val = 61)
  loop_util.py baseline <label> [maps..]  : 그 label 의 기록을 state.json 기준으로 (흔들림 규칙 적용)
  loop_util.py stop                       : STOP 파일 있으면 STOP 출력
"""
import json
import os
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
TRIALS = os.path.join(HERE, "results", "trials.jsonl")
STATE = os.path.join(HERE, "state.json")


def trials(label):
    out = []
    if os.path.exists(TRIALS):
        with open(TRIALS, encoding="utf-8") as f:
            for line in f:
                try:
                    r = json.loads(line)
                except Exception:
                    continue
                if r.get("label") == label:
                    out.append(r)
    return out


def sim_failed(r):
    """시뮬레이터 쪽 실패 (봇이 한 번도 달리지 못함: 실행 실패 또는 주행 로그 없음). 차의 완주 실패가 아니라 빠진 측정으로 봄
    (2026-12-02: 이런 기록을 '완주 실패' 로 세고 사고 평균의 분모에도 넣던 것을 고침. 3번 연속이면 멈추는 규칙은 따로 있음)"""
    return r.get("error") == "sim_fail" or (not r.get("finished") and not r.get("log"))


def agg(rs):
    by = {}
    for r in rs:
        if sim_failed(r):
            continue
        key = r["map"] + ("b" if r.get("battle") else "")
        by.setdefault(key, []).append(r)
    res = {}
    for m, lst in by.items():
        times = [r.get("time") for r in lst]
        ok = all(r.get("finished") and r.get("time") for r in lst)
        n = len(lst)
        res[m] = {
            "n": n, "times": times, "all_finished": ok,
            "mean": round(sum(t for t in times if t) / max(1, len([t for t in times if t])), 3) if any(times) else None,
            "col": round(sum((r.get("col_events") or 0) for r in lst) / n, 2),
            "crash": round(sum((r.get("reverse_events") or 0) for r in lst) / n, 2),
            "pen": round(sum((r.get("penalty_frames") or 0) for r in lst) / n, 2),
            "reset": round(sum((r.get("reset_events") or 0) for r in lst) / n, 2),
            "errors": sum((r.get("brain_errors") or 0) for r in lst),
            "fails": [r.get("error") for r in lst if r.get("error")],
        }
        if m.endswith("b"):
            res[m]["won"] = [bool(r.get("time") and (not r.get("opp_time_official") or r["time"] < r["opp_time_official"]))
                             for r in lst]
            res[m]["opp_times"] = [r.get("opp_time_official") for r in lst]
    return res


def load_state():
    with open(STATE, encoding="utf-8") as f:
        return json.load(f)


def save_state(s):
    with open(STATE, "w", encoding="utf-8") as f:
        json.dump(s, f, ensure_ascii=False, indent=1)


def noise_rules(base):
    """흔들림: 10·31 = 최대−최소 (최소 평균의 0.5%), 61·161 = 10·31 상대 흔들림 중 큰 값 × 기록 (최소 1%)."""
    rel = []
    for m in ("10", "31"):
        b = base.get(m)
        if b and b.get("mean"):
            ts = [t for t in b["times"] if t]
            rng = max(ts) - min(ts) if len(ts) > 1 else 0.0
            b["noise"] = round(max(rng, 0.005 * b["mean"]), 3)
            rel.append(b["noise"] / b["mean"])
    for m in ("61", "161", "61b"):
        b = base.get(m)
        if b and b.get("mean"):
            b["noise"] = round(b["mean"] * max(max(rel) if rel else 0.0, 0.01), 3)
    return base


def judge(label, kind):
    """kind: dev (10·31 일반 변경) / <맵,맵> (영향 받는 맵만, 사용자 확인 2026-12-03) / val (61 검증) / safe:<맵> (안전 변경).
    val: 시간은 흔들림 안, 충돌+후진 평균이 기준보다 주행당 0.5 넘게 늘지 않을 것 (벌점·리셋은 늘면 안 됨).
    safe: 시간은 흔들림 안, 6번 이상 측정, 충돌+후진이 기준의 절반 이하 (빨라지지 않아도 됨)."""
    s = load_state()
    base = s["baseline"]
    new = agg(trials(label))
    safe = kind.startswith("safe:")
    if kind == "dev":
        maps = ["10", "31"]
    elif kind == "val":
        maps = ["61"]
    elif safe:
        maps = kind[5:].split(",")
    else:
        maps = kind.split(",")
    ok = True
    reasons = []
    deltas, noises = [], []
    for m in maps:
        b, n = base.get(m), new.get(m)
        if not n:
            ok = False
            reasons.append("{}: no trials".format(m))
            continue
        if not n["all_finished"]:
            ok = False
            reasons.append("{}: not finished {}".format(m, n["fails"]))
            continue
        d = n["mean"] - b["mean"]
        deltas.append(d)
        noises.append(b["noise"])
        if d > b["noise"]:
            ok = False
            reasons.append("{}: slower {:+.2f} > noise {:.2f}".format(m, d, b["noise"]))
        if kind == "val" or safe:
            cc_n = n["col"] + n["crash"]
            cc_b = b.get("col", 0) + b.get("crash", 0)
            if safe:
                if n["n"] < 6:
                    ok = False
                    reasons.append("{}: safe 는 6번 이상 필요 ({})".format(m, n["n"]))
                if cc_n > 0.5 * cc_b + 1e-9:
                    ok = False
                    reasons.append("{}: 충돌+후진 {:.2f} > 기준 절반 {:.2f}".format(m, cc_n, 0.5 * cc_b))
            elif cc_n > cc_b + 0.5 + 1e-9:
                ok = False
                reasons.append("{}: 충돌+후진 {:.2f} > 기준 {:.2f} + 0.5".format(m, cc_n, cc_b))
            keys = ("pen", "reset")
        else:
            keys = ("col", "crash", "pen", "reset")
        for k in keys:
            if n[k] > b.get(k, 0) + 1e-9:
                ok = False
                reasons.append("{}: {} {} > base {}".format(m, k, n[k], b.get(k, 0)))
        if n["errors"]:
            ok = False
            reasons.append("{}: brain errors {}".format(m, n["errors"]))
    if kind not in ("val",) and not safe and deltas and len(deltas) == len(maps):
        avg_d = sum(deltas) / len(deltas)
        avg_n = sum(noises) / len(noises)
        if avg_d > -avg_n:
            ok = False
            reasons.append("avg delta {:+.3f} not <= -{:.3f}".format(avg_d, avg_n))
        else:
            reasons.append("avg delta {:+.3f} <= -{:.3f}".format(avg_d, avg_n))
    print(json.dumps({"label": label, "kind": kind, "pass": ok, "reasons": reasons,
                      "new": {m: {k: new[m][k] for k in ("times", "mean", "col", "crash", "pen", "reset")} for m in new},
                      "base": {m: {k: base[m].get(k) for k in ("mean", "noise", "col", "crash", "pen", "reset")}
                               for m in maps if m in base}}, ensure_ascii=False))


def set_baseline(label, maps):
    s = load_state()
    new = agg(trials(label))
    for m in (maps or list(new)):
        if m in new:
            s["baseline"][m] = new[m]
    noise_rules(s["baseline"])
    save_state(s)
    print(json.dumps(s["baseline"], ensure_ascii=False))


def main():
    cmd = sys.argv[1] if len(sys.argv) > 1 else "summary"
    if cmd == "stop":
        if os.path.exists(os.path.join(HERE, "STOP")) or os.path.exists(os.path.join(HERE, "STOP.txt")):
            print("STOP")
        else:
            print("go")
    elif cmd == "summary":
        print(json.dumps(agg(trials(sys.argv[2])), ensure_ascii=False))
    elif cmd == "judge":
        judge(sys.argv[2], sys.argv[3] if len(sys.argv) > 3 else "dev")
    elif cmd == "baseline":
        set_baseline(sys.argv[2], sys.argv[3:])


if __name__ == "__main__":
    main()
