# -*- coding: utf-8 -*-
"""tune/tracks.json (tune/build_profiles.py 결과) 을 my_car.py 의 TRACK_DATA 구역에 넣는다.

사용:  .venv/Scripts/python.exe tune/embed_tracks.py
  - my_car.py 의 '# >>> TRACK_DATA' ~ '# <<< TRACK_DATA' 사이를 바꿈 (없으면 EMBEDDED_MEMORY 아래에 새로 넣음)
  - H: 경유점 구간 진행 방향 (0.1° 정수), line: 기준선 (5 m 간격, 1 cm 정수), N: 구간 수, turn: 한 바퀴 회전 (닫힌 트랙)
  - 트랙 모양 정보만. 장애물 정보는 넣지 않음
"""
import json
import os

HERE = os.path.dirname(os.path.abspath(__file__))
WS = os.path.dirname(HERE)
SRC = os.path.join(WS, "my_car.py")
BEGIN = "# >>> TRACK_DATA"
END = "# <<< TRACK_DATA"


def fmt_list(xs, per=40, indent="        "):
    lines = []
    for i in range(0, len(xs), per):
        lines.append(indent + ",".join(str(x) for x in xs[i:i + per]) + ",")
    return "\n".join(lines)


def main():
    import sys
    src = sys.argv[1] if len(sys.argv) > 1 else os.path.join(HERE, "tracks.json")
    tr = json.load(open(src, encoding="utf-8"))
    out = [BEGIN + " (tune/build_profiles.py → tune/embed_tracks.py 로 만듦. 손으로 고치지 않음)",
           "# 맵별 트랙 정보 (2026-12-03 사용자 결정: 트랙 모양 정보는 허용, 장애물 정보는 넣지 않음).",
           "#  같은 모양의 맵은 하나: basic (10), speed (30·31), ssafy (60·61·70·71), germany (160·161).",
           "#  달리는 트랙은 TrackMatcher 가 센서 (도로 반폭·경유점 구간 방향) 로 알아봄. 서버에서는 맵 번호·파일을 쓰지 않음",
           "TRACK_DATA = {"]
    for name, d in tr.items():
        hl = d["hl"] if not isinstance(d["hl"], list) else d["hl"][0]
        H = [int(round(h * 10)) for h in d["H"]]
        line = [int(round(x * 100)) for x in d["line"]]          # 1 cm 정수 (0.1 m 정수는 6.25 m 간격에서 곡률 잡음 약 0.0026)
        out.append('    "%s": {"hl": %s, "closed": %s, "N": %d, "turn": %s, "H": [' % (
            name, hl, "True" if d.get("turn") is not None else "False", d["N"],
            ("%.2f" % d["turn"]) if d.get("turn") is not None else "0.0"))
        out.append(fmt_list(H))
        out.append('    ], "line": [')
        out.append(fmt_list(line))
        out.append("    ]},")
    out.append("}")
    out.append(END)
    block = "\n".join(out)
    t = open(SRC, encoding="utf-8").read()
    if BEGIN in t:
        a = t.index(BEGIN)
        b = t.index(END) + len(END)
        t = t[:a] + block + t[b:]
    else:
        anchor = "EMBEDDED_MEMORY = None\n"
        assert t.count(anchor) == 1
        t = t.replace(anchor, anchor + "\n" + block + "\n")
    open(SRC, "w", encoding="utf-8", newline="\n").write(t)
    print("ok", {k: (v["N"], len(v["line"])) for k, v in tr.items()})


if __name__ == "__main__":
    main()
