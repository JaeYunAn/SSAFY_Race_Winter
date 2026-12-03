# -*- coding: utf-8 -*-
"""경로 계획(레이싱 라인) 품질을 실제 로그의 도로 모양으로 오프라인 재현하는 도구.

사용:  .venv/Scripts/python.exe tune/line_sim.py <로그.jsonl> ['<Config 덮어쓰기 json>' ...] [--mu 18] [--vpass]
  - 로그의 s·kr0(기준선 곡률)로 도로 중심선을 다시 만들고, 차가 계획 선을 그대로 따라간다고 보고 PathPlanner 를 0.1초마다 돌림
  - 결과: 도로 폭 사용 범위, 경로 곡률/도로 곡률 비, 코너별 최저 한계 속도, 간단한 속도 계획으로 낸 구간 시간,
    고속(40 m/s 넘음) 지점의 선 진행 방향 최대(도, 조향 지연 차가 넘치기 쉬운 정도)
  - --vpass: 1차 결과의 속도로 계획 지점 시각(t_list)을 다시 만들어 한 번 더 돌림 (속도에 따라 바뀌는 설정을 볼 때)
  - 장애물·조향 지연·미끄러짐은 없음 → '선 자체가 얼마나 빠른가'만 봄. 실제 판단은 run_trial.py
"""
import json
import math
import os
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
WS = os.path.dirname(HERE)
sys.path.insert(0, WS)
sys.path.insert(0, os.path.join(WS, "DrivingInterface"))


def load_road(path):
    rows = [json.loads(l) for l in open(path, encoding="utf-8")]
    pts = []
    last = -1.0
    for x in rows:
        if x.get("stale") or x.get("state") != "DRIVE" or x.get("tp"):
            continue
        s = x["s"]
        if s > last + 0.5:
            pts.append((s, x["kr0"]))
            last = s
    return pts


def main():
    args = [a for a in sys.argv[1:]]
    mu = 18.0
    if "--mu" in args:
        i = args.index("--mu")
        mu = float(args[i + 1])
        del args[i:i + 2]
    vpass = "--vpass" in args
    if vpass:
        args.remove("--vpass")
    if "--global" in args:
        args.remove("--global")
    ref_mode = "--ref" in args
    if ref_mode:
        args.remove("--ref")
    log = args[0]
    overs = [{}] + [json.loads(a) for a in args[1:]]
    import my_car as mc
    pts = load_road(log)
    S = [p[0] for p in pts]
    K = [p[1] for p in pts]
    # heading by integration
    TH = [0.0]
    for i in range(1, len(S)):
        TH.append(TH[-1] + 0.5 * (K[i] + K[i - 1]) * (S[i] - S[i - 1]))

    def th_at(s):
        return mc.lerp_list(S, TH, s)

    def k_at(s):
        return mc.lerp_list(S, K, s)

    s_start, s_end = S[0] + 50.0, S[-1] - 260.0
    print("road %.0f..%.0f m (sim %.0f..%.0f), mu %.1f%s" % (S[0], S[-1], s_start, s_end, mu, ", vpass" if vpass else ""))
    print("{:<52}{:>7}{:>7}{:>7}{:>7}{:>9}{:>8}{:>7}".format("덮어쓰기", "n최소", "n최대", "k비", "코너v", "시간(s)", "고속ψ", "ms"))
    import time as _t

    def run(c, vprof, gline=None):
        half = 9.25
        planner = mc.PathPlanner(c)
        s0 = s_start
        n, psi = 0.0, 0.0
        v = 40.0
        log_k, log_n, log_s, log_psi = [], [], [], []
        tc = 0.0
        steps = 0
        while s0 < s_end:
            if vprof is None:
                t_list = [k * c.plan_ds / v for k in range(c.plan_stations + 1)]
            else:
                t_list = [0.0]
                for k in range(1, c.plan_stations + 1):
                    vk = max(5.0, mc.lerp_list(vprof[0], vprof[1], s0 + (k - 0.5) * c.plan_ds))
                    t_list.append(t_list[-1] + c.plan_ds / vk)
            kd = [0.0]
            kt = [0.0]
            d = 10.0
            while d <= 260.0:
                kd.append(d)
                kt.append(th_at(s0 + d) - th_at(s0))
                d += 10.0
            fr = mc.Frame(v=v, n=n, psi=psi, obstacles=[], opponents=[], collided=False, half=half,
                          knot_d=kd, knot_th=kt, kr0=k_at(s0), s=s0)
            geo = mc.RoadGeometry(kd, kt)
            t0 = _t.perf_counter()
            ref = None
            if gline is not None:
                ref = [mc.lerp_list(gline[0], gline[1], s0 + k * c.plan_ds) for k in range(c.plan_stations + 1)]
            plan = planner.plan(fr, geo, s0, t_list, True, ref)
            tc += _t.perf_counter() - t0
            steps += 1
            vstep = v if vprof is None else max(5.0, mc.lerp_list(vprof[0], vprof[1], s0))
            ds = vstep * 0.1
            n_new = mc.lerp_list(plan.d, plan.n, ds)
            n2 = mc.lerp_list(plan.d, plan.n, ds + 1.0)
            psi = math.atan(n2 - n_new)
            kp = mc.lerp_list(plan.d, plan.kappa, ds)
            n = n_new
            s0 += ds
            log_s.append(s0)
            log_k.append(kp)
            log_n.append(n)
            log_psi.append(psi)
        # speed profile on the driven line (forward/backward pass): drive 4 m/s², brake 13 m/s², limit sqrt(mu/|k|), cap 70 m/s
        lim = [min(70.0, math.sqrt(mu / max(abs(kk), c.kappa_floor * abs(k_at(s)), 1e-6))) for s, kk in zip(log_s, log_k)]
        vv = list(lim)
        for i in range(1, len(vv)):
            dsi = log_s[i] - log_s[i - 1]
            vv[i] = min(vv[i], math.sqrt(vv[i - 1] ** 2 + 2 * 4.0 * dsi))
        for i in range(len(vv) - 2, -1, -1):
            dsi = log_s[i + 1] - log_s[i]
            vv[i] = min(vv[i], math.sqrt(vv[i + 1] ** 2 + 2 * 13.0 * dsi))
        T = sum((log_s[i] - log_s[i - 1]) / max(0.5 * (vv[i] + vv[i - 1]), 1.0) for i in range(1, len(vv)))
        # path/road curvature ratio in corners (|kr| > 0.008)
        num = den = 0.0
        for s, kp in zip(log_s, log_k):
            kr = abs(k_at(s))
            if kr > 0.008:
                num += abs(kp)
                den += kr
        # corner min speeds (local minima of vv below 55 m/s)
        mins = [vv[i] for i in range(1, len(vv) - 1) if vv[i] <= vv[i - 1] and vv[i] <= vv[i + 1] and vv[i] < 55]
        hps = max([abs(p) for p, vx in zip(log_psi, vv) if vx > 40.0] or [0.0])
        return dict(nmin=min(log_n), nmax=max(log_n), kratio=num / max(den, 1e-9),
                    vc=3.6 * sum(mins) / max(len(mins), 1), T=T, hpsi=math.degrees(hps),
                    ms=1000 * tc / max(steps, 1), prof=(log_s, vv))

    def speed_eval(c, log_s, log_k, log_n):
        lim = [min(70.0, math.sqrt(mu / max(abs(kk), c.kappa_floor * abs(k_at(s)), 1e-6))) for s, kk in zip(log_s, log_k)]
        vv = list(lim)
        for i in range(1, len(vv)):
            vv[i] = min(vv[i], math.sqrt(vv[i - 1] ** 2 + 2 * 4.0 * (log_s[i] - log_s[i - 1])))
        for i in range(len(vv) - 2, -1, -1):
            vv[i] = min(vv[i], math.sqrt(vv[i + 1] ** 2 + 2 * 13.0 * (log_s[i + 1] - log_s[i])))
        T = sum((log_s[i] - log_s[i - 1]) / max(0.5 * (vv[i] + vv[i - 1]), 1.0) for i in range(1, len(vv)))
        num = den = 0.0
        for s, kp in zip(log_s, log_k):
            kr = abs(k_at(s))
            if kr > 0.008:
                num += abs(kp)
                den += kr
        mins = [vv[i] for i in range(1, len(vv) - 1) if vv[i] <= vv[i - 1] and vv[i] <= vv[i + 1] and vv[i] < 55]
        return dict(nmin=min(log_n), nmax=max(log_n), kratio=num / max(den, 1e-9),
                    vc=3.6 * sum(mins) / max(len(mins), 1), T=T)

    def run_global(c, omega=1.9, iters=20000, ds=2.5):
        # 전역 최소 곡률 선 (2026-12-03 맵별 트랙 정보 검토): 차 앞 150 m 만 보는 대신 구간 전체를 한 번에 풂 (같은 통로·같은 목적)
        half = 9.25
        B = max(0.5, half - 0.5 * c.car_width - c.edge_margin)
        es = c.edge_soft if c.edge_soft_frac <= 0.0 else c.edge_soft_frac * max(half - 1.25, 1.0)
        Bs = B - es
        a0, a1 = s_start - 100.0, s_end + 100.0
        m = int((a1 - a0) / ds) + 1
        ss = [a0 + i * ds for i in range(m)]
        kk = [k_at(s) * ds * ds for s in ss]
        n = [0.0] * m
        for _ in range(iters):
            for i in range(1, m - 1):
                num = 0.0
                den = 0.0
                if i >= 2:
                    num += -(kk[i - 1] - 2 * n[i - 1] + n[i - 2])
                    den += 1.0
                num += 2 * (kk[i] + n[i + 1] + n[i - 1])
                den += 4.0
                if i <= m - 3:
                    num += -(kk[i + 1] + n[i + 2] - 2 * n[i + 1])
                    den += 1.0
                x = n[i] + omega * (num / den - n[i])
                n[i] = max(-Bs, min(Bs, x))
        kap = [0.0] * m
        for i in range(1, m - 1):
            kap[i] = k_at(ss[i]) + (n[i + 1] - 2 * n[i] + n[i - 1]) / (ds * ds)
            if c.metric_kappa:
                a_ = max(0.3, min(3.0, 1.0 - n[i] * k_at(ss[i])))
                kap[i] = k_at(ss[i]) / a_ + (kap[i] - k_at(ss[i])) / (a_ * a_)
        log_s = [s for s in ss if s_start <= s <= s_end]
        log_n = [mc.lerp_list(ss, n, s) for s in log_s]
        log_k = [mc.lerp_list(ss, kap, s) for s in log_s]
        r = speed_eval(c, log_s, log_k, log_n)
        r["line"] = (ss, n)
        return r

    for over in overs:
        c = mc.Config()
        for k, v in over.items():
            setattr(c, k, v)
        if "--global" in sys.argv:
            r = run_global(c)
            print("{:<52}{:>7.1f}{:>7.1f}{:>7.2f}{:>7.0f}{:>9.2f}{:>8}{:>7}".format(
                "전역 " + json.dumps(over)[:46], r["nmin"], r["nmax"], r["kratio"], r["vc"], r["T"], "-", "-"))
            continue
        gl = run_global(c)["line"] if (ref_mode and c.ref_w > 0.0) else None
        r = run(c, None, gl)
        if vpass:
            r = run(c, r["prof"], gl)
        print("{:<52}{:>7.1f}{:>7.1f}{:>7.2f}{:>7.0f}{:>9.2f}{:>8.1f}{:>7.1f}".format(
            json.dumps(over)[:51], r["nmin"], r["nmax"], r["kratio"], r["vc"], r["T"], r["hpsi"], r["ms"]))


if __name__ == "__main__":
    main()
