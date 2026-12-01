"""가짜 차의 진짜 곡률과 측정 곡률 두 가지(기존 kmeas / 절대 방향 kmc)를 비교하는 진단 도구.

사용:  .venv/Scripts/python.exe tune/kmeas_truth.py [트랙] [랩]
  - 측정 곡률은 기본 설정(기존 방식으로 주행)에서 함께 계산된 두 값을 봄. 경유점 통과 프레임은 따로 집계
"""
import math
import os
import sys

WS = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, os.path.join(WS, "offline_test"))
os.chdir(WS)
import fakesim  # noqa: E402
import run_race  # noqa: E402

CARS = []
_init = fakesim.Car.__init__


def car_init(self, *a, **k):
    _init(self, *a, **k)
    CARS.append(self)


fakesim.Car.__init__ = car_init
REC = []
orig_load = run_race.load_module


def load(nm, path):
    m = orig_load(nm, path)
    if nm == "my_car":
        st = m.RaceBrain.step
        prev = {}

        def step(self, raw):
            out = st(self, raw)
            car = CARS[0] if CARS else None
            if car is not None:
                y = car.yaw
                if "y" in prev and car.v > 8.0:
                    dy = (y - prev["y"] + math.pi) % (2 * math.pi) - math.pi
                    ds = max(car.v * 0.1, 1e-3)
                    kp = getattr(self.adapter, "dbg", None)
                    REC.append((dy / ds, self.kappa_meas, self.kmc, kp[0] if kp else 0, car.v))
                prev["y"] = y
            return out
        m.RaceBrain.step = step
    return m


run_race.load_module = load
track = sys.argv[1] if len(sys.argv) > 1 else "basic"
laps = int(sys.argv[2]) if len(sys.argv) > 2 else 1
run_race.run(track_name=track, laps=laps)


def stats(rows, lag):
    # 측정값은 필터 때문에 늦음 → lag 프레임 앞의 진짜 곡률과 비교
    e_old, e_new = [], []
    for i in range(lag, len(rows)):
        truth = rows[i - lag][0]
        e_old.append(abs(rows[i][1] - truth))
        e_new.append(abs(rows[i][2] - truth))
    if not e_old:
        return None
    e_old.sort()
    e_new.sort()
    n = len(e_old)
    return n, round(sum(e_old) / n, 5), round(sum(e_new) / n, 5), round(e_old[int(n * 0.95)], 4), round(e_new[int(n * 0.95)], 4)


print(track, "frames", len(REC))
for lag in (0, 1):
    print(" lag", lag, "all (n, mean|old-true|, mean|new-true|, p95 old, p95 new):", stats(REC, lag))
    idx = [i for i, r in enumerate(REC) if r[3] != 0]
    near = []
    for i in idx:
        for j in (i, i + 1, i + 2):
            if j < len(REC) and j - lag >= 0:
                near.append((abs(REC[j][1] - REC[j - lag][0]), abs(REC[j][2] - REC[j - lag][0])))
    if near:
        print("   pass frames +0..2: n", len(near), "mean old", round(sum(a for a, _ in near) / len(near), 5),
              "mean new", round(sum(b for _, b in near) / len(near), 5))
