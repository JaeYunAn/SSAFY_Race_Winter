# -*- coding: utf-8 -*-
"""실제 주행 로그에서 트랙 서명(경유점 구간별 진행 방향)을 복원하는 도구.

사용:  .venv/Scripts/python.exe tune/track_sig.py <로그.jsonl> [...]
  - 로그의 wpd (경유점 통과 수, 앞 구간 상대 각도 th[:4]) 로 구간 j 의 방향 H[j] (출발 구간 = 0, 도) 를 복원
    (구간 j 에서 본 th[k] = H[j+1+k] − H[j], 여러 프레임·여러 k 를 평균)
  - 출력: 도로 반폭 hl, 구간 수, 한 바퀴 구간 수 (두 바퀴 이상이면 방향 열의 주기), H 앞부분
  - --save <파일.json>: 복원한 H 와 hl 을 저장 (my_car.py 에 넣을 맵 서명을 만들 때)
장애물·다른 차 정보는 쓰지 않음 (트랙 모양만).
"""
import json
import math
import sys


def load(path):
    rows = []
    for line in open(path, encoding="utf-8"):
        if line.strip():
            try:
                rows.append(json.loads(line))
            except ValueError:
                pass
    return rows


def headings(rows):
    """구간 번호 j (출발 구간 0) 마다 관측한 (j+1+k, th[k]) 모음 → 최소제곱으로 H 복원."""
    j = 0
    obs = {}          # (a, b) -> list of (H[b] - H[a]) 관측
    hl = None
    started = False
    for r in rows:
        w = r.get("wpd")
        if not w or not isinstance(w, list) or len(w) < 9:
            continue
        if r.get("tp"):
            return None, hl            # 순간이동 (리셋) 이 있으면 구간 번호를 믿을 수 없음
        hl = r.get("hl", hl)
        kp = int(w[0] or 0)
        if kp:
            j += kp
            started = True
        th = w[8] if isinstance(w[8], list) else []
        # 경유점 목록 넘어감 (2026-12-04): 출발 ≠ 결승 코스는 결승 약 30 m 앞부터 다음 경유점 거리가 2000 m 넘게 뛰고
        #  그 칸부터 각도가 출발 지점 엉터리 값 → 거리가 60 m 넘게 뛰는 경유점 k 로 가는 구간 (각도 k−1) 부터 버림 (my_car wp_gap_max 와 같은 규칙)
        ds = w[6] if len(w) > 6 and isinstance(w[6], list) else []
        cut = len(th)
        if ds and ds[0] > 300.0:
            cut = 0
        for k in range(1, len(ds)):
            if ds[k] - ds[k - 1] > 60.0:
                cut = min(cut, k - 1)
                break
        th = th[:cut]
        if not started and j == 0:
            # 출발 엉터리 구간 (61·70·71: 첫 경유점 전까지 각도가 엉터리) → 첫 경유점을 지난 뒤부터 씀
            pass
        if not started:
            continue
        for k, a in enumerate(th[:4]):
            obs.setdefault((j, j + 1 + k), []).append(float(a))
    if not obs:
        return None, hl
    import numpy as np
    first = min(a for a, _ in obs)
    n = max(b for _, b in obs) + 1 - first
    # 최소제곱: H[b] − H[a] = 관측 평균 (가중 = √관측 수), H[first] = 0
    rows_a, rhs, wts = [], [], []
    for (a, b), v in obs.items():
        rows_a.append((a - first, b - first))
        rhs.append(sum(v) / len(v))
        wts.append(math.sqrt(len(v)))
    A = np.zeros((len(rows_a) + 1, n))
    y = np.zeros(len(rows_a) + 1)
    for i, ((a, b), d, w) in enumerate(zip(rows_a, rhs, wts)):
        A[i, a] = -w
        A[i, b] = w
        y[i] = w * d
    A[-1, 0] = 100.0
    H = np.linalg.lstsq(A, y, rcond=None)[0]
    return [float(h) for h in H], hl


def period(H, min_p=60):
    """방향 열의 한 바퀴 구간 수: H[i+p] − H[i] 가 (±360 의 배수로) 일정한 p."""
    best = None
    n = len(H)
    for p in range(min_p, n // 2 + 1):
        diffs = [H[i + p] - H[i] for i in range(n - p)]
        m = sum(diffs) / len(diffs)
        sd = math.sqrt(sum((x - m) ** 2 for x in diffs) / len(diffs))
        if best is None or sd < best[0]:
            best = (sd, p, m)
    return best


def main():
    args = sys.argv[1:]
    save = None
    if "--save" in args:
        i = args.index("--save")
        save = args[i + 1]
        del args[i:i + 2]
    for path in args:
        H, hl = headings(load(path))
        if H is None:
            print(path, "복원 실패 (리셋 또는 wpd 없음)")
            continue
        per = period(H) if len(H) >= 120 else None
        print("%s  hl=%s  구간 %d  주기 %s  H[:12]=%s" % (
            path.split("\\")[-1], hl, len(H),
            ("%d (어긋남 %.2f°, 한 바퀴 %.1f°)" % (per[1], per[0], per[2])) if per else "-",
            [round(h, 1) for h in H[:12]]))
        if save:
            json.dump({"hl": hl, "H": [round(h, 2) for h in H], "period": per[1] if per else None},
                      open(save, "w", encoding="utf-8"))


if __name__ == "__main__":
    main()
