# -*- coding: utf-8 -*-
"""실제 주행 로그를 TrackMatcher 에 다시 흘려 트랙 알아보기를 시험한다.

사용:  .venv/Scripts/python.exe tune/replay_match.py <로그.jsonl> [...]
  - 로그의 wpd (경유점 통과 수, 앞 구간 각도 4개) 로 어댑터의 wp_count·course_base 를 다시 만들어 넣음
    (실제 주행에서는 앞 구간 각도가 20개라 이 시험이 더 불리함)
  - 출력: 처음 알아본 시각·거리·트랙·위치, 끝까지 유지했는지, 놓은 횟수, 알아본 뒤 오차 최대
"""
import json
import math
import os
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
WS = os.path.dirname(HERE)
sys.path.insert(0, WS)
import my_car as mc  # noqa: E402


def replay(path, cfg_over=None):
    c = mc.Config()
    c.map_profiles = True
    for k, v in (cfg_over or {}).items():
        setattr(c, k, v)
    rows = [json.loads(l) for l in open(path, encoding="utf-8") if l.strip()]
    hl = next((r.get("hl") for r in rows if r.get("hl")), 9.25)
    m = mc.TrackMatcher(c, hl)
    wp = 0
    base = 0.0
    prev_th = None
    first = None
    locks = 0
    loses = 0
    keys = set()
    emax = 0.0
    was = None
    for r in rows:
        w = r.get("wpd")
        if not w or len(w) < 9:
            continue
        kp = int(w[0] or 0)
        th = [float(a) for a in (w[8] or [])]
        if kp and prev_th:
            if 1 <= kp <= len(prev_th):
                base += prev_th[kp - 1]
            elif kp < 0 and -kp <= len(th):
                base -= th[-kp - 1]
            wp += kp
        prev_th = th
        m.update(wp, base * mc.DEG, [a * mc.DEG for a in th], bool(r.get("tp")))
        if m.track is not None:
            if was is None:
                locks += 1
                keys.add((m.track, m.off))
                if first is None:
                    first = (r["t"], r["s"], m.track, m.off)
            if m.rms is not None:
                emax = max(emax, m.rms)
        elif was is not None:
            loses += 1
        was = m.track
    return dict(hl=hl, cands=[x[0] for x in m.cands], first=first, end=(m.track, m.off), locks=locks, loses=loses,
                keys=sorted(keys), emax=round(emax, 2))


if __name__ == "__main__":
    for f in sys.argv[1:]:
        r = replay(f)
        print(os.path.basename(f), r)
