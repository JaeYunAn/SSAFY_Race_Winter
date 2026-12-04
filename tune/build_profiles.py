# -*- coding: utf-8 -*-
"""맵별 트랙 정보 만들기 (2026-12-03, 사용자 결정: 맵별 트랙 정보는 허용, 장애물 정보는 넣지 않음).

사용:  .venv/Scripts/python.exe tune/build_profiles.py [--check] [--out tune/tracks.json] [--only 트랙,...] [--same]
  - --same (--only 와 함께): 그 트랙을 지난번 tracks.json 에 적힌 같은 로그로 다시 만듦 (만드는 방법만 고쳤을 때)
  - 트랙 (같은 모양의 맵은 하나로): basic (10), speed (30·31), ssafy (60·61·70·71), germany (160·161)
  - 이 PC 의 실제 주행 로그 (logs/drive_map<번호>_*.jsonl, 최근 것 여러 개) 의 wpd (경유점 통과 수·앞 구간 각도) 로
    구간 방향 열 H (도, 10 m 경유점 구간마다) 를 복원해 평균 (tune/track_sig.py 와 같은 방법)
  - 닫힌 트랙 (2랩 경주: basic·speed) 은 한 바퀴만 남기고 한 바퀴 회전 각 (≈ ±360°) 을 같이 저장
  - 전역 최소 곡률 선 n* (5 m 간격): 런타임 기준선 (경유점 방향을 앞뒤 구간 평균으로 두고 구간 안에서 선형) 과 같은 곡률로
    한 바퀴 전체를 사영 과이완으로 풂. 통로는 그 맵에서 쓰는 끝 여유 (basic 은 장애물 없는 길 모드)
  - --check: 복원한 H 로 만든 기준선 곡률을 로그의 kr0 와 비교
장애물·다른 차·숨은 장애물 정보는 읽지도 쓰지도 않음.
"""
import glob
import json
import math
import os
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
WS = os.path.dirname(HERE)
sys.path.insert(0, HERE)
sys.path.insert(0, WS)
import track_sig  # noqa: E402

L = 10.0
DEG = math.pi / 180.0
TRACKS = {
    "basic": {"maps": ["10"], "closed": True},
    "speed": {"maps": ["31", "30"], "closed": True},
    "ssafy": {"maps": ["61", "60", "71", "70"], "closed": False},
    "germany": {"maps": ["161", "160"], "closed": False},
}


def logs_for(maps, k=6):
    fs = []
    for m in maps:
        fs += glob.glob(os.path.join(WS, "logs", "drive_map%s_*.jsonl" % m))
    fs.sort(key=os.path.getmtime, reverse=True)
    return fs[:k]


def align(ref, H, max_shift=4):
    """H 를 ref 에 맞추는 구간 이동 (출발 구간 수가 주행마다 1 쯤 다를 수 있음)."""
    best = None
    for sh in range(-max_shift, max_shift + 1):
        pairs = [(ref[i], H[i + sh]) for i in range(len(ref)) if 0 <= i + sh < len(H)]
        if len(pairs) < 50:
            continue
        d0 = pairs[0][1] - pairs[0][0]
        err = sum((h - r - d0) ** 2 for r, h in pairs) / len(pairs)
        if best is None or err < best[0]:
            best = (err, sh, d0)
    return best


def build_H(name, info, files=None):
    Hs = []
    for f in (files or logs_for(info["maps"])):
        H, hl = track_sig.headings(track_sig.load(f))
        if H is None or len(H) < 60:
            continue
        Hs.append((f, H, hl))
    if not Hs:
        return None
    ref = Hs[0][1]
    hls = set(h for _, _, h in Hs)
    acc = [[] for _ in ref]
    for f, H, hl in Hs:
        a = align(ref, H)
        if a is None or a[0] > 4.0:
            print("  %s: 맞추기 실패 (%s)" % (os.path.basename(f), a))
            continue
        _, sh, d0 = a
        for i in range(len(ref)):
            if 0 <= i + sh < len(H):
                acc[i].append(H[i + sh] - d0)
    n_ok = min(len(a) for a in acc[:len(ref) - 10]) if len(ref) > 10 else 0
    H = [sum(a) / len(a) if a else float("nan") for a in acc]
    # 끝부분 (관측이 적은 곳) 은 잘라냄
    while H and (math.isnan(H[-1]) or len(acc[len(H) - 1]) < max(1, n_ok // 2)):
        H.pop()
    out = {"hl": sorted(hls)[0] if len(hls) == 1 else sorted(hls), "logs": [os.path.basename(f) for f, _, _ in Hs]}
    if info["closed"]:
        per = track_sig.period(H)
        N = per[1]
        out["N"] = N
        out["turn"] = round(per[2], 2)
        out["H"] = H[:N]
    else:
        out["N"] = len(H)
        out["turn"] = None
        out["H"] = H
    return out


def seg_curv(H, closed, turn):
    """구간 j 의 기준선 곡률 (rad/m): 경유점 방향 W[j] = (H[j−1] + H[j])/2, 구간 안에서 선형."""
    N = len(H)

    def h(j):
        if closed:
            q, r = divmod(j, N)
            return H[r] + q * turn
        return H[max(0, min(N - 1, j))]
    return [0.5 * (h(j + 1) - h(j - 1)) * DEG / L for j in range(N)]


def global_line(kappa, closed, Bs, ds=5.0, omega=1.9, iters=30000, slope_w=0.0):
    """구간 곡률 열 (10 m) → 5 m 간격 전역 최소 곡률 선 n* (사영 과이완).
    slope_w > 0 이면 옆 기울기² (n_{i+1} − n_i)² 비용을 더함 (조향 지연 차가 따라가기 쉬운 덜 급한 옆 이동)."""
    sub = int(round(L / ds))
    kk = []
    for kj in kappa:
        kk += [kj * ds * ds] * sub
    m = len(kk)
    n = [0.0] * m
    for _ in range(iters):
        for i in range(m):
            if not closed and (i < 2 or i > m - 3):
                continue
            im1, im2, ip1, ip2 = (i - 1) % m, (i - 2) % m, (i + 1) % m, (i + 2) % m
            num = -(kk[im1] - 2 * n[im1] + n[im2]) + 2 * (kk[i] + n[ip1] + n[im1]) - (kk[ip1] + n[ip2] - 2 * n[ip1])
            den = 6.0
            if slope_w > 0.0:
                num += slope_w * (n[im1] + n[ip1])
                den += 2.0 * slope_w
            x = n[i] + omega * (num / den - n[i])
            n[i] = max(-Bs, min(Bs, x))
    return n


def main():
    args = sys.argv[1:]
    out_path = os.path.join(HERE, "tracks.json")
    if "--out" in args:
        out_path = args[args.index("--out") + 1]
    slope_w = float(args[args.index("--slope") + 1]) if "--slope" in args else 0.0
    bs_scale = float(args[args.index("--bs") + 1]) if "--bs" in args else 1.0
    import my_car as mc
    c = mc.Config()
    res = {}
    only = args[args.index("--only") + 1].split(",") if "--only" in args else None
    if only and os.path.exists(out_path):
        res = json.load(open(out_path, encoding="utf-8"))      # 나머지 트랙은 그대로 두고 고친 트랙만 바꿈
    for name, info in TRACKS.items():
        if only and name not in only:
            continue
        files = None
        if "--same" in args and name in res and res[name].get("logs"):
            # 지난번과 같은 로그로 다시 만듦 (만드는 방법만 고쳤을 때 다른 로그 때문에 바뀌는 것을 막음)
            files = [os.path.join(WS, "logs", f) for f in res[name]["logs"]]
        d = build_H(name, info, files)
        if d is None:
            print(name, "로그 없음")
            continue
        hl = d["hl"] if not isinstance(d["hl"], list) else d["hl"][0]
        half = hl
        B = max(0.5, half - 0.5 * c.car_width - c.edge_margin)
        if name == "basic":
            es = c.clear_over.get("edge_soft", c.edge_soft) if c.clear_over else c.edge_soft
        else:
            es = c.edge_soft_frac * max(half - 1.25, 1.0) if c.edge_soft_frac > 0 else c.edge_soft
        kap = seg_curv(d["H"], info["closed"], d["turn"] or 0.0)
        line = global_line(kap, info["closed"], (B - es) * bs_scale, slope_w=slope_w)
        d["Bs"] = round((B - es) * bs_scale, 2)
        d["slope_w"] = slope_w
        d["line"] = [round(x, 2) for x in line]
        d["H"] = [round(x, 2) for x in d["H"]]
        res[name] = d
        print("%-8s hl=%s 구간 %d 회전 %s 통로 ±%.2f  로그 %d개  선 범위 %.1f ~ %.1f" % (
            name, d["hl"], d["N"], d["turn"], B - es, len(d["logs"]), min(line), max(line)))
    json.dump(res, open(out_path, "w", encoding="utf-8"), ensure_ascii=False)
    print("저장:", out_path)
    if "--check" in args:
        for name, info in TRACKS.items():
            if name not in res:
                continue
            f = logs_for(info["maps"], 1)[0]
            rows = [r for r in track_sig.load(f) if r.get("wpd")]
            kap = seg_curv(res[name]["H"], info["closed"], res[name]["turn"] or 0.0)
            # 로그의 kr0 (구간 안 평균) 과 비교: 로그 구간 번호 j 는 출발부터 센 수 → H 시작과 맞춤
            j = 0
            sums = {}
            for r in rows:
                j += int(r["wpd"][0] or 0)
                sums.setdefault(j, []).append(r["kr0"])
            errs = []
            best = None
            for sh in range(-4, 5):
                e = []
                for jj, v in sums.items():
                    k = jj - 1 + sh
                    if 2 <= k < len(kap) - 2 and jj > 2:
                        e.append((sum(v) / len(v) - kap[k]) ** 2)
                if e and (best is None or sum(e) / len(e) < best[0]):
                    best = (sum(e) / len(e), sh)
            print("%-8s kr0 와 곡률 차 RMS %.5f /m (이동 %d)" % (name, math.sqrt(best[0]), best[1]))


if __name__ == "__main__":
    main()
