# -*- coding: utf-8 -*-
"""가장 빨랐던 랩에서 실제로 달린 선 (고스트 선) 을 트랙 정보로 만든다 (2026-12-03 맵별 트랙 정보).

사용:  .venv/Scripts/python.exe tune/ghost_line.py <트랙> <로그.jsonl>:<랩> [...] [--smooth 15] [--write]
  - 로그를 TrackMatcher 에 다시 흘려 트랙 위치 (구간 번호 off + 지난 경유점 수) 를 맞추고,
    그 랩의 프레임마다 트랙 거리 x = 구간 × 10 + (10 − 남은 거리) 와 옆 위치 n (런타임 기준선 기준) 을 모음
  - 5 m 칸으로 평균 → 빈 칸은 보간 → smooth m 이동 평균 (닫힌 트랙은 한 바퀴 이어서)
  - 여러 로그를 주면 칸마다 평균 (같은 설정의 빠른 랩끼리)
  - --write: tune/tracks.json 의 그 트랙 'line' 을 이 선으로 바꾸고 'line_src' 에 출처를 적음 (전역 최소 곡률 선은 'line_mc' 로 보관)
실제 차가 그 속도로 따라간 선이라 조향 지연 차가 따라갈 수 있음이 증명된 선. 장애물 정보는 쓰지 않음.
"""
import json
import math
import os
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
WS = os.path.dirname(HERE)
sys.path.insert(0, WS)
import my_car as mc  # noqa: E402


def driven(path, lap, track):
    rows = [json.loads(l) for l in open(path, encoding="utf-8") if l.strip()]
    c = mc.Config()
    c.map_profiles = True
    d = mc.TRACK_DATA[track]
    m = mc.TrackMatcher(c, d["hl"])
    wp = 0
    base = 0.0
    prev_th = None
    pts = []
    off = None
    lap_len = d["N"] * 10.0
    s0 = None
    for r in rows:
        w = r.get("wpd")
        if not w or len(w) < 9:
            continue
        if r.get("tp"):
            return None
        kp = int(w[0] or 0)
        th = [float(a) for a in (w[8] or [])]
        if kp and prev_th:
            if 1 <= kp <= len(prev_th):
                base += prev_th[kp - 1]
            elif kp < 0 and -kp <= len(th):
                base -= th[-kp - 1]
            wp += kp
        prev_th = th
        m.update(wp, base * mc.DEG, [a * mc.DEG for a in th], False)
        if m.track == track and off is None:
            off = m.off
        if off is None:
            continue
        x = (off + wp) * 10.0 + (10.0 - float(w[1]))
        if s0 is None:
            s0 = x
        # 랩 번호: 트랙 거리로 (닫힌 트랙)
        k = int(math.floor(x / lap_len))
        if k == lap - 1 or not d["closed"]:
            pts.append((x - k * lap_len if d["closed"] else x, float(r["n"]), float(r["v"])))
    return pts, off


def main():
    args = sys.argv[1:]
    smooth = 15.0
    if "--smooth" in args:
        i = args.index("--smooth")
        smooth = float(args[i + 1])
        del args[i:i + 2]
    write = "--write" in args
    if write:
        args.remove("--write")
    track = args[0]
    d = mc.TRACK_DATA[track]
    m = int(len(d["line"]))
    sums = [0.0] * m
    cnts = [0] * m
    for spec in args[1:]:
        path, lap = spec.rsplit(":", 1)
        res = driven(path, int(lap), track)
        if res is None:
            print(path, "리셋 있음, 건너뜀")
            continue
        pts, off = res
        print("%s 랩 %s: 트랙 위치 off %s, 점 %d" % (os.path.basename(path), lap, off, len(pts)))
        for x, n, v in pts:
            i = int(round(x / 5.0)) % m if d["closed"] else int(round(x / 5.0))
            if 0 <= i < m:
                sums[i] += n
                cnts[i] += 1
    line = [sums[i] / cnts[i] if cnts[i] else None for i in range(m)]
    known = [i for i in range(m) if line[i] is not None]
    if not known:
        print("점 없음")
        return
    # 빈 칸 보간
    for i in range(m):
        if line[i] is None:
            prev = max([k for k in known if k < i] or [known[-1] - m])
            nxt = min([k for k in known if k > i] or [known[0] + m])
            a = line[prev % m]
            b = line[nxt % m]
            f = (i - prev) / float(nxt - prev)
            line[i] = a + (b - a) * f
    # 이동 평균
    h = max(0, int(round(smooth / 5.0 / 2)))
    sm = []
    for i in range(m):
        acc = []
        for k in range(-h, h + 1):
            j = i + k
            if d["closed"]:
                acc.append(line[j % m])
            elif 0 <= j < m:
                acc.append(line[j])
        sm.append(sum(acc) / len(acc))
    print("빈 칸 %d / %d, 선 범위 %.1f ~ %.1f" % (sum(1 for c in cnts if not c), m, min(sm), max(sm)))
    if write:
        tj = os.path.join(HERE, "tracks.json")
        tr = json.load(open(tj, encoding="utf-8"))
        if "line_mc" not in tr[track]:
            tr[track]["line_mc"] = tr[track]["line"]
        tr[track]["line"] = [round(x, 2) for x in sm]
        tr[track]["line_src"] = [os.path.basename(s) for s in args[1:]]
        json.dump(tr, open(tj, "w", encoding="utf-8"), ensure_ascii=False)
        print("tracks.json 의", track, "line 을 고스트 선으로 바꿈")


if __name__ == "__main__":
    main()
