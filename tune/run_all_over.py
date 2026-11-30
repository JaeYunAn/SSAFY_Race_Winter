"""offline_test/run_all.py 를 Config 덮어쓰기(json 파일)와 함께 돌림.

사용:  .venv/Scripts/python.exe tune/run_all_over.py tune/exp/<후보>.json
  - 25개 시험 모두 Car1 에 덮어쓰기를 넣음 (같은 AI 배틀의 상대 차와 메모리 이어 달리기 3개는 기본값 그대로)
"""
import json
import os
import sys

WS = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, os.path.join(WS, "offline_test"))
os.chdir(WS)
import run_all  # noqa: E402

if __name__ == "__main__":
    over = json.load(open(sys.argv[1], encoding="utf-8"))
    run_all.CASES = [(n, dict(kw, cfg_over=over)) for n, kw in run_all.CASES]
    run_all.main()
