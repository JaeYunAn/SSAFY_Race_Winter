# =====================================================================
#  my_car.py — 싸피레이스(SSAFY RACE) 제출용 주행 AI
#
#  race_brain.py 의 기능을 대회 템플릿(DrivingClient) 한 파일 안에 그대로 옮긴 버전입니다.
#  제출 규칙: my_car.py 한 파일만 제출 / import·생성자·control_driving 수정 가능 /
#            사용자 함수·클래스 추가 가능 / 부모 클래스 값은 self.half_road_limit 만 사용
#
#  데이터 흐름 (위에서 아래로)
#   1. SsafyAdapter   : 대회 센서 → 내부 단위. 경유점(10 m 간격 고정점) 구조를 그대로 해석
#                       - 경유점 통과 감지, 앞뒤 경유점 사이의 '매끈한 기준선' 복원
#                       - 경유점을 지날 때 moving_angle·to_middle 이 튀는 현상 제거
#                       - 트랙 위치(m) 직접 계산, 바퀴 길이(랩 길이) 자동 감지
#   2. RoadGeometry   : 기준선 좌표·곡률
#   3. PathPlanner    : 2차 격자 DP(장애물 위상 결정) + 최소 곡률 평활화(레이싱 라인)
#                       움직이는 상대 차는 '내가 그 지점에 도착할 시각'의 위치로 예측해 회피
#   4. SpeedPlanner   : 마찰원 기반 전진·후진 패스 속도 프로파일 (가장 늦은 브레이킹)
#   5. Controllers    : 순수 추종 + 곡률 서보(적분) 조향, 피드포워드+P 가감속
#   6. Estimators     : 조향 이득(곡률형/요레이트형 자동 판별, 출발 직후 미세 위빙),
#                       횡 그립(AIMD, 국소/전체 구분), 브레이크 이득, 풀브레이크 감속 모델, 가속·저항
#   7. GripMap        : 트랙 위치(10 m 구간)별 그립 배율, 위험 구간 기억
#   8. Strategy       : 플랜 A/B(최고 랩 대비), 전력/관리, 침착 모드, 완만한 전환
#   9. Recovery       : 충돌 후진 탈출(돌아 나갈 거리 확보), 역주행 U턴, 출발 신호 전 대기,
#                       API가 알려 주지 않은 장애물에 부딪히면 그 자리를 기억해 다음부터 피함
#  10. Memory / Log   : 학습값 저장(파일 또는 코드 안 EMBEDDED_MEMORY), 프레임 로그(선택)
#
#  0.1초 제어 대응: 조향 지연 후보 5개 중 실제와 가장 잘 맞는 지연을 골라 학습,
#                  명령이 실제로 듣는 시점의 위치·방향을 예측해서 조향, 출발 직후 조향 부호 점검
#
#  쓰는 법
#   - 로컬 연습: run_bot.bat 으로 실행하면 SSAFY_LOCAL=1 이 켜져서 맵별로 자동 저장
#       memory_map<맵번호>.json : 그립·브레이크·조향 특성 + 그 맵의 최고 랩·고스트·위험 구간
#       memory_car.json         : 가장 최근 학습값 (처음 달리는 맵에서는 차 특성만 가져다 씀)
#       logs/drive_map<맵번호>_날짜_시간.jsonl : 주행 로그
#   - 제출: 이 파일 그대로 제출하면 서버에서는 저장 기능이 자동으로 꺼짐
#       → memory_map<맵번호>.json 내용을 아래 EMBEDDED_MEMORY 에 붙여 넣으면 서버에서도 그 차 특성으로 출발
#         (서버 맵을 코드가 알 수 없으므로 랩 길이·고스트·구간 그립 같은 맵 기록은 쓰지 않음)
#
#  센서 해석의 근거: 대회 템플릿 DrivingInterface/drive_controller.py 의 계산 코드
#   - to_middle      : 현재 두 경유점을 잇는 직선까지의 수직 거리 (+오른쪽)
#   - moving_angle   : 0.1초 동안 실제로 움직인 방향 vs 현재 경유점 구간 방향 (+오른쪽)
#   - track_forward_angles[k] : 다음 경유점부터 k번째 구간 방향 (현재 구간 기준, 정수 도)
#   - distance_to_way_points  : 앞 경유점 20개까지의 직선 거리
#   - 벌점: |to_middle| > half_road_limit 이고 40 km/h 초과면 브레이크 0.9 강제
#   - 1초간 속도가 똑같으면 시뮬레이터 reset, 30초 정지하면 경기 종료
# =====================================================================
from DrivingInterface.drive_controller import DrivingController

import bisect
import json
import math
import os
import time
from dataclasses import dataclass, field
from typing import Any, Dict, List, Optional, Sequence, Tuple

DEG = math.pi / 180.0
BIG = 1e6

# 연습 주행에서 저장한 학습값(memory_map<맵번호>.json 내용)을 여기에 붙여 넣으면 서버에서도 차 특성
# (조향 반응·가속·제동·그립)을 그 값으로 시작합니다. 맵 기록(랩 길이·고스트·구간 그립)은 쓰지 않습니다.
# 예) EMBEDDED_MEMORY = {"a_lat": 11.2, "a_brake": 10.1, ...}   (없으면 None)
EMBEDDED_MEMORY = None



def clamp(x: float, lo: float, hi: float) -> float:
    return lo if x < lo else hi if x > hi else x


def lerp_list(xs: Sequence[float], ys: Sequence[float], x: float) -> float:
    """정렬된 xs에서 선형 보간 (범위 밖은 끝값)."""
    if x <= xs[0]:
        return ys[0]
    if x >= xs[-1]:
        return ys[-1]
    lo, hi = 0, len(xs) - 1
    while hi - lo > 1:
        mid = (lo + hi) // 2
        if xs[mid] <= x:
            lo = mid
        else:
            hi = mid
    t = (x - xs[lo]) / (xs[hi] - xs[lo])
    return ys[lo] + (ys[hi] - ys[lo]) * t



# =====================================================================
# 설정
# =====================================================================
@dataclass
class Config:
    dt: float = 0.1                     # 대회 제어 주기 0.1초
    dt_from_clock: bool = True          # 실제 시계로 프레임 간격을 잼 (처리가 늦어 주기가 늘어도 정확)
    half_road_width: float = 9.25       # 실행 시 self.half_road_limit(도로 절반 + 1.25)로 덮어씀
    car_length: float = 4.6
    car_width: float = 2.5              # 대회 API가 쓰는 차 폭(절반 1.25 m)
    obstacle_length: float = 2.0        # 장애물은 모든 맵에서 2 m × 2 m
    obstacle_width: float = 2.0
    edge_margin: float = 0.5            # 차 중심이 도로 끝선 안쪽으로 남길 여유(m). 벌점 경계는 끝선 +1.25 m
    edge_soft: float = 0.5              # 평활화 통로를 도로 끝에서 이만큼 더 안쪽으로 (DP 가 끝 쪽 틈을 고른 지점은 예외). 0 이면 끔. 2026-11-30 사이클 61 채택
    edge_soft_frac: float = 0.0909      # >0 이면 edge_soft 대신 '도로 반폭 × 이 값' 을 끝 여유로 씀 (넓은 길은 넓게, 좁은 길은 좁게). 0 이면 끔 2026-12-01 사이클 114 채택
    edge_soft_strict: bool = True       # True 면 edge_soft 의 'DP 가 끝 칸을 골랐으면 허용' 예외를 장애물 막힘이 있는 지점에만. 사이클 61 채택
    soft_return: float = 0.0            # >0 이면 차가 부드러운 끝 여유선 밖에 있을 때 통로를 차 위치에서 이 거리(m)에 걸쳐 여유선으로 되돌림. 0 이면 끔
    edge_pred: float = 0.0              # >0 이면 차가 도로 끝 쪽으로 움직일 때 '조향 지연·그립으로 더 밀릴 거리' × 이 값만큼 가까운 지점의 끝 여유를 늘림. 0 이면 끔
    edge_pred_lag: float = 0.5          # 그때 쓰는 조향 지연(초)
    edge_pred_alat: float = 12.0        # 그때 쓰는 옆 가속(m/s²)
    edge_pred_max: float = 3.0          # 늘리는 여유의 상한(m)
    gap_center: float = 0.0             # >0 이면 장애물 막힘이 있는 지점의 평활화 통로를 그 틈 가운데 쪽으로 이 비율만큼 좁힘 (0.5 = 가운데 절반). 0 이면 끔
    gap_center_tight_k: float = 0.0     # >0 이면 gap_center 를 '그 지점과 바로 앞 gap_center_back m 안의 도로 곡률 최대가 이 값을 넘는' 막힘 지점에만 씀 (급커브 직후 장애물). 0 이면 모든 막힘 지점
    gap_center_back: float = 25.0
    edge_gap_min: float = 0.0           # >0 이면 장애물 막힘이 있는 지점이라도 끝 여유를 둔 뒤 틈이 이만큼(m) 남으면 끝 여유를 지킴. 0 이면 끔
    edge_v: float = 0.0                 # 계획 속도가 edge_v0(m/s) 를 넘으면 1 m/s 당 이만큼(m) 도로 끝 여유를 더함 (최대 edge_v_max). 0 이면 끔
    edge_v0: float = 30.0
    edge_v_max: float = 2.0
    angle_step: float = 10.0           # 경유점 간격 (m)
    max_speed_kmh: float = 250.0

    # 경로 계획
    plan_ds: float = 6.25
    plan_stations: int = 24             # 6.25 m × 24 = 150 m
    lanes: int = 11
    profile_length: float = 200.0
    kappa_floor: float = 0.6            # 레이싱 라인이 줄일 수 있는 곡률의 한계 (속도 계획은 보수적으로). 2026-11-29 사이클 55 채택 0.85 → 0.6
    w_curv: float = 4.0e3               # 곡률² 비용
    w_slope: float = 0.8                # 옆으로 움직이는 비용
    w_cons: float = 0.15                # 지난 계획과 다르면 드는 비용 (좌우 흔들림 방지)
    plan_hyst: float = 0.0              # 장애물·다른 차가 없을 때 지난번에 고른 칸에서 벗어나는 비용 (칸 뒤집힘 방지). 0 이면 끔
    anchor_block_m: float = 1.0e9       # 계획 시작점 고정(plan_anchor)을 막는 장애물·다른 차 거리(m). 이보다 먼 것은 무시 (기본 = 계획 거리 안 모두)
    #  2026-11-25 0.3 으로 실제 주행: Map 161 칸 뒤집힘 7.0 → 8.4%, 조향 흔들림 0.088 → 0.092 로 효과 없고 Map 61 은 8.4초 느려져 끔
    plan_anchor: bool = True            # 장애물·다른 차가 없을 때 새 계획을 차의 자세 대신 지난 계획 위에서 시작 (직선 흔들림 방지)
    w_edge: float = 3.0
    w_side: float = 0.0                 # 장애물을 지난 프레임 계획과 반대쪽으로 피하는 칸의 비용 (피할 방향 뒤집힘 방지). 0 이면 끔
    w_near: float = 6.0                # 장애물 근처 비용 (문호준 2단계 위험 비용)
    w_line: float = 0.0                # 장애물이 보일 때, 장애물 없는 최소 곡률 선에서 벗어나는 칸의 비용 (최소한의 움직임으로 피하기). 0 이면 끔
    drift_w: float = 0.0                # >0 이면 차가 조향 지연 동안 흘러갈 거리가 장애물 가까운 쪽 경계를 넘을 때 반대쪽 틈 칸에 이 가중 × 넘는 양² 비용. 0 이면 끔
    drift_tau: float = 0.5              # 그때 쓰는 조향 지연 (초)
    drift_alat: float = 8.0             # 흐름을 멈추는 데 쓰는 옆 가속 (m/s²)
    w_toward: float = 20.0             # 장애물 옆을 장애물 쪽으로 움직이며 지나는 칸 이동의 비용 (필요 여유 = 옆 속도 × toward_tau). 0 이면 끔. 사이클 55 채택
    toward_tau: float = 0.25           # 그때 쓰는 조향 지연(초). 사이클 55 채택 (0.5 는 고속에서 칸 이동을 과장)
    toward_vcap: float = 1.0e9         # 그때 옆 속도 계산에 쓰는 차 속도 상한(m/s) (기본 끝없음)
    lat_buffer: float = 0.8             # 0.1초 제어라 추종 오차를 감안해 옆 여유를 넉넉히
    long_buffer: float = 2.0
    smooth_omega: float = 1.0           # 최소 곡률 평활화의 과이완 계수 (1.0 = 예전 가우스-자이델, 1.5~1.9 면 같은 반복 수로 훨씬 더 수렴)
    smooth_jerk_w: float = 0.0          # >0 이면 평활화 목적에 곡률 변화² (이웃 지점 곡률 차이²) 비용을 이 가중으로 더함 (조향 지연 차가 따라가기 쉬운 선). 0 이면 끔
    smooth_slope_w: float = 0.0         # >0 이면 평활화 목적에 고속 지점의 옆 기울기² 비용을 더함: 가중 = 이 값 × (계획 속도 − smooth_slope_v0)² / 100. 0 이면 끔
    smooth_slope_v0: float = 30.0       # 옆 기울기 비용을 쓰기 시작하는 계획 속도 (m/s)
    smooth_iters: int = 60              # 2026-11-30 사이클 61 채택 30 → 60 (레이싱 라인 수렴, 계산 시간 주기 안)

    # 초기 추정값 (일부러 보수적으로, 달리면서 실측으로 바뀜)
    a_lat_init: float = 9.0
    a_brake_init: float = 8.0
    # 학습값 상한 (2026-11-25 Map 31·61·161 실측): 옆 그립 학습값이 13.5 를 넘으면서 벽·장애물 충돌이 시작됐고
    #  (Map 10 깨끗한 주행 11.4), 브레이크 1당 감속은 Map 10 실측 13~15. 불러온 값과 학습 중 값 모두 이 안으로 묶음
    a_lat_max: float = 14.0
    a_brake_max: float = 18.0
    a_drive_init: float = 6.0
    drag_init: float = 0.001
    grip_v_hi: float = 0.0              # >0 이면 코너 한계 속도가 이 값(m/s) 을 넘는 지점은 그립을 grip_hi_ratio 배로 (빠를수록 조향 지연 넘침이 커서). 0 이면 끔
    grip_hi_ratio: float = 1.0
    steer_lock_frac: float = 0.0        # >0 이면 속도 계획에 조향 한계: v ≤ (이 값 × 학습한 회전형 조향 상수 c_yaw) / 경로 곡률. 0 이면 끔
    integ_sat_frac: float = 0.0         # >0 이면 측정 옆 가속(|실제 곡률|·v²) 이 계획 그립(a_lat × 구간 그립 × 그립 배율) 의 이 비율을 넘는 동안 조향 적분을 멈춤. 0 이면 끔
    gain_interp: bool = False           # True 면 조향 반응을 20 km/h 칸 가운데 사이에서 선형 보간 (False = 예전: 칸 값 그대로, 칸 경계에서 계단)
    steer_gain_init: float = 0.2        # 조향 1당 곡률(1/m). 바퀴 최대 각 약 40~45° 기준 추정
    steer_lag_match: float = 0.15       # 조향→측정 곡률 지연 추정(초)
    a_cmd_smooth: float = 0.5           # 가감속 명령 거르기 (1=안 거름)
    # 출발 모드 (2026-11-26 Map 61·70·71 실측으로 넣음): 출발 지점에서 첫 경유점을 지나기 전, API 가 '다음 길이 150° 꺾임'처럼
    #  엉터리 도로 정보를 주면(다른 맵은 0~2°) 첫 경유점을 지날 때까지 조향 0 으로 곧게 출발. launch_max_t 초가 지나면 원래대로
    launch_mode: bool = True
    launch_glitch_deg: float = 60.0
    along_gain: float = 1.0             # 다음 경유점까지 남은 거리를 측정값(직선 투영)으로 보정하는 비율 (1 = 매 프레임 측정값 그대로)
    along_jump: float = 1.0e9           # 측정값이 예측과 이보다(m) 크게 어긋날 때만 along_gain 으로 천천히 보정 (기본 = 늘 측정값)
    along_obs_meas: bool = False        # True 면 장애물·다른 차 옆 위치를 옮길 때는 측정한 남은 거리를 씀 (이어 붙인 값은 차 자신의 기준선에만)
    launch_max_t: float = 8.0
    ff_preview: float = 0.15            # 조향 곡률 미리보기 시간(초): 이만큼 앞의 계획 곡률을 피드포워드로 씀
    frame_frac: float = 0.45            # 커브 안쪽으로는 이 비율 × 반지름까지만 계획 (좌표가 성립하는 범위). 0 이면 끔 2026-12-01 사이클 114 채택
    brake_comb_scale: float = 0.85      # 후진 패스 마찰원(제동과 옆 그립을 함께 쓸 때)의 크기 배율. 1 이면 예전 (순수 코너링·직선 제동은 그대로) 2026-12-01 사이클 114 채택
    plan_slope_u: float = 0.0           # >0 이면 계획선 옆 기울기를 이 값(m/s) / 차 속도 안으로 자름 (차 앞 plan_slope_k0 지점부터). 0 이면 끔
    plan_slope_k0: int = 2
    lat_u_max: float = 2.5              # >0 이면 계획선의 옆 속도(속도 × 옆 기울기)가 이 값(m/s)을 넘지 않게 속도 계획에 상한. 0 이면 끔 2026-12-01 사이클 114 채택
    lat_u_vmin: float = 35.0            # 그 상한이 이 속도(m/s) 아래로는 내려가지 않음 (코너의 정상적인 옆 이동은 두고 고속 차선 변경만) 2026-12-01 사이클 114 채택
    lat_u_skip: float = 12.5            # 그 상한을 차 앞 이 거리(m) 안에는 걸지 않음 (차 자세 몫은 빼고 계획 자체의 옆 이동만)
    tight_k: float = 0.03               # 이 곡률(1/m, 반지름 33 m) 넘는 급커브 지점은 속도 계획 그립을 tight_scale 배
    tight_scale: float = 1.0            # (1 = 예전)
    kmeas_course: bool = True           # True 면 측정 곡률을 절대 진행 방향(moving_angle + 지나온 경유점 꺾임 누적)의 변화율로 계산 2026-12-01 사이클 114 채택
    metric_kappa: bool = False          # True 면 계획 경로 곡률을 옆 위치의 기하 배율까지 넣어 계산 (커브 안쪽은 실제 반지름이 작음)
    ld_gain: float = 0.32               # 조향 목표점 거리 = ld_gain × 속도(m/s) + 5 m (6 ~ ld_max)
    ld_max: float = 32.0
    ld_hi: float = 0.0                  # >0 이면 ld_hi_v(m/s) 넘는 속도에서 1 m/s 당 이만큼(m) 목표점을 더 멀리 (고속 추종 과잉 줄이기). 0 이면 끔
    ld_hi_v: float = 30.0
    straight_psi_on: float = 3.0        # 직선 모드를 켜는 진행 방향 오차(도) (예전 4.5) 2026-12-02 사이클 131 채택
    straight_psi_off: float = 4.0       # 켜진 뒤 끄는 진행 방향 오차(도) (예전 6.0) 2026-12-02 사이클 131 채택
    straight_integ_cut: float = 0.3     # 직선 모드에서 조향 적분을 멈추는 비율 (0.8 = 예전, 작을수록 노면이 미는 힘을 더 보정) 2026-12-02 사이클 131 채택
    straight_mode: bool = True         # 직선 모드: 곧은 길에서는 먼 점(straight_look_t 초 앞)을 겨누고 천천히만 고침. 끄려면 False
    straight_look_t: float = 2.0
    straight_ld_max: float = 120.0
    steer_smith: float = 0.4            # 조향 지연 보상 창 최대(초): 이 시간 안에 보낸 목표 곡률은 '아직 안 돈 몫'으로 예측에 더함. 0 이면 끔 2026-12-02 사이클 131 채택
    smith_offset: float = 0.1           # 창 길이 = 학습한 조향 지연 − smith_offset (측정 지연 몫) 2026-12-02 사이클 131 채택
    lag_max_cand: float = 0.5           # 학습하는 조향 지연 후보의 최댓값(초). 0.5 넘으면 그 값을 후보에 더함 (기본 = 예전 후보)
    speed_lag: float = 0.25             # 스로틀·브레이크가 실제로 듣기까지 걸리는 시간(초). 2026-11-25 Map 10 실측 0.22~0.33
    gap_comp: bool = True               # 브레이크 뒤 구동 공백 보상 (제동 끝 무렵 목표를 학습값만큼 올림). 끄려면 False
    gap_max: float = 4.0                # 구동 공백 보상 학습값 최대 (m/s). 실측 평균 약 3.3
    brake_ellipse: bool = True          # 제동 방향 그립을 따로 학습해 속도 계획의 마찰원을 앞뒤로 긴 타원으로. 끄려면 False
    bcap_plan_floor: bool = False       # True 면 속도 계획에 쓰는 제동 방향 그립만 옆 그립(a_lat) 아래로 안 내림 (학습값은 그대로). 장애물 없는 길 모드용
    plan_psi_blend: float = 0.0         # >0 이면 계획 출발 방향을 차 진행 방향과 지난 계획 방향을 이 비율로 섞음 (위치는 차 그대로). 0 이면 끔
    bcap_floor: bool = False            # True 면 제동 방향 그립(brake_cap)을 옆 그립(a_lat) 아래로 내리지 않음 (계획 감속은 페달 한계 a_brake 가 정함)
    bcap_full_lb: bool = False          # True 면 풀브레이크 감속은 제동 방향 그립의 하한으로만 씀 (명령만큼 감속이 안 나올 때만 내림)
    brake_cap_margin: float = 1.03      # 계획에는 실제로 낸 최대 제동보다 이만큼만 더 씀 (조금씩 늘려 감)
    sysid_weave: bool = True            # 출발 직후 미세 위빙으로 조향 특성 파악 (메모리 있으면 생략)
    sysid_amp: float = 0.05
    sysid_freq: float = 0.6
    reverse_brake: bool = False         # True: 강한 제동 때 throttle −1(후진 기어)도 같이 사용 (7기 팀 관찰)
    slide_release: bool = False         # 제동 중 차가 명령보다 더 돌면(오버스티어) 브레이크를 풂
    slide_k: float = 0.012              # 미끄러짐 판단 곡률 차 (1/m)
    slide_brake: float = 0.2            # 미끄러질 때 남기는 제동
    brake_fric: bool = False            # True 면 고속에서 목표 곡률이 쓰는 옆 그립만큼 브레이크를 마찰원 안으로 줄임 (최소 brake_fric_min)
    brake_fric_min: float = 0.3
    brake_fric_v: float = 25.0          # 이 속도(m/s, 90 km/h) 넘을 때만
    brake_deadband: float = 0.0        # 이 값보다 약한 제동은 (장애물·다른 차 100 m 안에 없을 때) 밟지 않음. 0 이면 끔
    deadband_throttle: float = 1.0      # 약한 제동 대신 낼 스로틀
    deadband_clear_only: bool = False   # True 면 이번 주행에서 장애물·다른 차를 한 번도 못 봤을 때만 약한 제동 없애기
    deadband_over: float = 99.0         # 지금 속도가 계획 속도보다 이만큼(m/s) 넘게 빠르면 약한 제동도 밟음
    deadband_dv: float = 0.0          # 앞 2초 안 계획 최저 속도가 지금보다 이만큼(m/s) 넘게 낮으면 약한 제동도 밟음. 0 이면 이 조건 없음

    # 전략
    # 슈마허 + 알베르토 플랜 A/B 속도 배율 (학습한 그립에 곱함). 0.92/0.96 → 0.96/1.00 (2026-11-25)
    #  근거: Map 10 두 랩 동안 미끄러짐 0회, 코너 탈출 옆 가속 10.6 m/s² 까지 깨끗, 풀브레이크+옆 가속 합 약 13 m/s².
    #  a_lat 자체가 '깨끗하게 써 본 값의 5% 위'까지만 오르는 보수적 학습이라 배율까지 낮게 잡을 필요는 적음.
    #  미끄러지면 해밀턴 그립 지도·AIMD 가 그 자리/전체를 깎음
    factor_plan_a: float = 0.96
    factor_plan_b: float = 1.00
    factor_manage: float = 0.88
    factor_calm: float = 0.82
    factor_rate: float = 0.08           # 세나: 배율이 1초에 바뀔 수 있는 최대치
    race_with_others: bool = True
    practice_mode: bool = True
    bin_len: float = 10.0               # 그립 지도·고스트 구간 길이 (m)

    # 메모리·로그 (서버 제출 때는 둘 다 None 권장: 파일 쓰기가 막혀 있을 수 있음)
    memory_path: Optional[str] = None           # 이 맵의 학습값 (차 특성 + 랩 길이·고스트·구간 그립·숨은 장애물)
    memory_shared_path: Optional[str] = None    # 맵과 상관없이 쓸 차 특성(조향·가속·제동·그립)만 읽는 파일
    log_path: Optional[str] = None
    verbose: bool = True                # 랩이 끝날 때 한 줄 요약 출력

    # 실험 스위치 (자동 개선 반복용. 로컬에서 SSAFY_TUNE=<json> 으로 덮어씀. 기본값 = 지금까지의 동작)
    grip_scale: float = 1.30            # 속도 계획에 쓰는 그립(mu)·조향 곡률 상한에 곱하는 배율 (2026-11-28 채택, 1.0 → 1.30)
    learn_grip: bool = True             # False: 옆 그립·제동·구간 그립 학습을 멈추고 불러온 값 그대로 씀
    # 장애물·상대 차 근처 구간에만 쓰는 그립 배율 (None = 어디서나 grip_scale).
    #  2026-11-28 사이클 1: grip_scale 1.30 은 10·31 에서 크게 빨라졌지만 장애물 많은 61 에서 회피 중 충돌 3 → 9건
    #  → 근처만 1.0 으로: 10 −6.75, 31 −8.87, 61 −0.13초, 61 충돌 3 → 2, 벌점 19 → 11.5 (채택)
    grip_scale_near: Optional[float] = 1.0
    grip_scale_clear: Optional[float] = None  # 이번 주행에서 장애물·다른 차를 한 번도 못 봤을 때의 그립 배율 (None = grip_scale)
    grip_scale_near_wide: Optional[float] = None  # 계획선이 장애물 옆을 near_wide_clear m 넘게 떨어져 지나면 쓰는 근처 그립 (None = grip_scale_near 하나만)
    near_wide_clear: float = 4.5
    near_tight_k: float = 0.0           # >0 이면 도로 곡률이 이 값을 넘는 급커브 지점에서는 근처 그립을 1.0 보다 올리지 않음. 0 이면 끔
    grip_scale_near_lo: Optional[float] = None  # 차 속도가 near_v_lo 이하일 때의 장애물 근처 그립 배율 (None = grip_scale_near 하나만)
    near_v_lo: float = 25.0             # (m/s) 90 km/h
    near_v_hi: float = 33.0             # (m/s) 119 km/h, 이 위로는 grip_scale_near
    # 장애물·다른 차를 한 번도 못 봤을 때 쓰는 Config 값들 (보이면 원래 값으로). None 이면 끔.
    #  2026-12-01 사이클 114 채택: 평활화 120·끝 여유 1.5 (도로 폭 비례 끔)·그립 1.4·자세 곡률 건너뛰기 12.5, 옆 속도 상한은 끔
    #  2026-12-02 사이클 131 채택: 끝 여유 1.5 → 2.0 (Map 10 결승선 왼쪽의 센서에 안 보이는 구조물에 −6.2 이하에서 2번 충돌)
    #  2026-12-02 사이클 152 채택: 평활화 과이완 1.8 (선이 수렴해 코너 곡률을 더 줄임) + 피드포워드 0.35초 앞 곡률 (조향 지연 0.5초에 맞춤)
    #   + kappa_floor 0.4 (수렴한 선의 곡률을 속도 계획이 믿음) + 조향 반응 칸 보간 + 타이어 포화 중 적분 멈춤 0.9. Map 10 75.38 → 70.49
    clear_over: Optional[Dict[str, Any]] = field(default_factory=lambda: {
        "lat_u_max": 0.0, "smooth_iters": 120, "edge_soft_frac": 0.0, "edge_soft": 2.0, "grip_scale": 1.4, "kappa_skip": 12.5,
        "smooth_omega": 1.8, "ff_preview": 0.35, "kappa_floor": 0.4, "gain_interp": True, "integ_sat_frac": 0.9})
    klim_base: bool = False             # True 면 조향 곡률 상한에 장애물 근처 그립 배율 대신 기본 그립 배율(grip_scale)을 씀
    klim_ff: float = 1.4                # 조향 곡률 상한을 계획 경로 곡률의 이 배수보다 낮추지 않음. 0 이면 끔. 사이클 55 채택
    esc_psi: float = 0.35               # 장애물에 막혀 후진할 때 빈 쪽으로 머리를 이만큼(rad) 돌려 둠. 0 이면 끔 (예전: 똑바로 후진). 사이클 55 채택
    esc_dist: float = 5.0               # 그 장애물이 이만큼(m) 넘게 떨어지고 머리가 돌아가면 후진 끝
    grip_near_pre: float = 40.0         # 장애물 앞 이 거리부터 (m)
    near_pre_speed_only: bool = False   # True 면 grip_near_pre_t 로 늘린 구간은 속도 계획(mu)에만 쓰고 조향 곡률 상한(gs0)은 원래 구간으로
    grip_near_pre_t: float = 0.0        # >0 이면 장애물 앞 근처 그립 구간을 '차 속도 × 이 시간(초)' 까지 늘림 (grip_near_pre 보다 짧게는 안 함). 0 이면 끔
    grip_near_post: float = 15.0        # 장애물 뒤 이 거리까지 (m)
    obs_brake_scale: float = 1.0        # 장애물 앞 obs_brake_pre m 부터의 계획 감속 배율 (1 = 예전). 작을수록 일찍·약하게 감속
    obs_brake_pre: float = 100.0
    kappa_skip: float = 0.0             # 속도 계획에서 차 앞 이 거리(m) 안은 '지금 자세를 바로잡는 곡률' 대신 그 뒤 경로 곡률·도로 곡률을 씀. 0 이면 끔
    kappa_skip_psi: float = 10.0        # kappa_skip 을 쓰는 진행 방향 오차 상한(도). 10 = 예전 (2026-12-02 Map 10 코너에서 −16 ~ −22° 라 안 걸림)
    kappa_skip_add: float = 0.0         # 그때 자세 곡률을 그 뒤 경로 곡률보다 이만큼(1/m)까지는 그대로 씀 (0 = 모두 건너뜀)
    obs_soft: float = 0.5               # 평활화 통로를 장애물·다른 차 막힘 경계에서 이만큼(m) 더 떨어뜨림 (격자 DP 가 고른 칸까지만). 0 이면 끔. 사이클 55 채택
    bump_avoid: bool = True            # 센서에 없는 것에 부딪히면 그 자리를 지나갈 때까지만 비켜 감 (다음 바퀴에는 안 씀)
    bump_hold_t: float = 20.0           # 비켜 갈 자리를 유지하는 최대 시간 (초)
    grip_near_range: float = 999.0     # 이 거리(m)보다 먼 장애물은 근처 그립 구간에 쓰지 않음 (센서 범위 끝 깜빡임 방지)
    use_alberto: bool = True            # 알베르토: 출발 직후 조향 위빙 (sysid_weave)
    use_verstappen: bool = True         # 베르스타펜: 제동 학습 + 타원 마찰원 트레일 브레이킹. False 면 제동값 고정·원 마찰원
    use_hamilton: bool = True           # 해밀턴: 10 m 구간별 그립 지도. False 면 모든 구간 1.0
    use_schumacher: bool = True         # 슈마허 + 알베르토: 최고 랩보다 느리면 플랜 B. False 면 늘 플랜 A
    use_senna: bool = True              # 세나: 속도 배율 천천히 변경. False 면 바로 바꿈
    use_vettel_manage: bool = True      # 베텔: 배틀에서 크게 앞서면 관리 주행
    use_calm: bool = True               # 베텔 + 문호준: 사고 뒤 침착 모드
    use_moon: bool = True               # 문호준: 장애물 근처 2단계 위험 비용 (False 면 w_near 0)


# =====================================================================
# 1. 센서 변환 (대회 API 전용)
# =====================================================================
@dataclass
class Frame:
    v: float                                  # m/s (후진이면 음수)
    n: float                                  # 매끈한 기준선 기준 옆 위치 (m, +오른쪽)
    psi: float                                # 기준선 대비 진행 방향 (rad, +오른쪽)
    obstacles: List[Tuple[float, float]]      # (거리 m, n m)
    opponents: List[Tuple[float, float, float]]  # (거리 m, n m, 속도 m/s)
    collided: bool
    half: float                               # 벌점 경계 (도로 절반 + 1.25)
    knot_d: List[float] = field(default_factory=list)   # 기준선 꼭짓점 거리 (내 옆 = 0)
    knot_th: List[float] = field(default_factory=list)  # 꼭짓점 방향 (rad, 내 위치 기준선 방향 = 0)
    kr0: float = 0.0                          # 내 위치 기준선 곡률
    kr_next: float = 0.0                      # 다음 구간 곡률
    s: float = 0.0                            # 출발점부터 기준선을 따라 온 거리 (m)
    moving_forward: bool = True
    progress_api: Optional[float] = None      # API lap_progress (%)
    n_raw: float = 0.0                        # API to_middle 그대로
    teleport: bool = False                    # 리셋 등으로 위치가 갑자기 바뀜
    lap_len_found: Optional[float] = None     # 이번 프레임에 랩 길이를 알아냈으면 그 값
    launch_glitch: bool = False               # 첫 경유점 전인데 도로 정보가 엉터리 (출발 지점의 경유점 배치 문제)
    course: float = 0.0                       # 절대 진행 방향 (rad): moving_angle + 지나온 경유점 구간 꺾임 누적 (기준선과 무관)
    time: Optional[float] = None


def _get(raw: Any, name: str, default: Any = None) -> Any:
    if isinstance(raw, dict):
        return raw.get(name, default)
    return getattr(raw, name, default)


def _field(item: Any, name: str, idx: int, default: float = 0.0) -> float:
    if isinstance(item, dict):
        return float(item.get(name, default))
    if isinstance(item, (list, tuple)):
        return float(item[idx]) if len(item) > idx else default
    return float(getattr(item, name, default))


class SsafyAdapter:
    """대회 센서를 내부 표현으로 바꿈.

    경유점은 트랙 중앙선 위 약 10 m 간격의 '고정된' 점이고, 모든 센서는 내 차가 있는
    구간(앞뒤 두 경유점을 잇는 직선)을 기준으로 계산된다. 그래서 경유점을 지날 때마다
    기준 직선이 바뀌면서 moving_angle·to_middle·도로 각도가 한꺼번에 튄다.
    여기서는 꼭짓점(경유점)의 방향을 앞뒤 구간 방향의 평균으로 두고 그 사이를 선형으로 잇는
    '매끈한 기준선'을 만들어, 경유점을 지나도 값이 이어지게 한다."""

    def __init__(self, cfg: Config):
        self.cfg = cfg
        self.L = cfg.angle_step
        self.prev_along: Optional[float] = None
        self.prev_th: Optional[List[float]] = None
        self.prev_dist: List[float] = []
        self.prev_seg_rel = 0.0          # 바로 전 구간의 방향 (현재 구간 기준, rad)
        self.wp_count = 0                # 출발 뒤 지난 경유점 수 (뒤로 지나면 감소)
        self.u0: Optional[float] = None  # 출발 순간 구간 안 위치
        self.seq: List[int] = []         # 경유점마다 꺾인 각도(도) 기록 → 랩 길이 감지
        self.lap_wp: Optional[int] = None
        self.s_per_prog: Optional[float] = None
        self.resyncs = 0
        self.passes = 0
        self.start_win: Optional[List[int]] = None
        self.start_win_wp = 0
        self.cum_turn = 0
        self.course_base = 0.0           # 지금 경유점 구간의 절대 방향 (출발 구간 = 0, rad)

    # ---- 구간 기준 직선 대비 매끈한 기준선의 옆 위치 ----
    @staticmethod
    def _bulge(a0: float, a1: float, u: float, L: float) -> float:
        """구간 시작 방향 a0, 끝 방향 a1 (구간 직선 기준, rad)일 때 u 지점의 기준선 옆 위치."""
        return a0 * u + (a1 - a0) * u * u / (2.0 * L)

    def parse(self, raw: Any, dt: float, prev_throttle: float, half_limit: float) -> Frame:
        c, L = self.cfg, self.L
        fwd = bool(_get(raw, "moving_forward", True))
        v = float(_get(raw, "speed", 0.0) or 0.0) / 3.6
        if v > 0.0 and not fwd and prev_throttle < -0.05:
            v = -v                                       # 후진 기어로 뒤로 가는 중
        tm = float(_get(raw, "to_middle", 0.0) or 0.0)
        ma = float(_get(raw, "moving_angle", 0.0) or 0.0) * DEG
        ang = list(_get(raw, "track_forward_angles", []) or [])
        if not ang:
            ang = [0.0] * 20
        while len(ang) < 20:
            ang.append(ang[-1])
        th = [float(a) * DEG for a in ang[:20]]
        dist = list(_get(raw, "distance_to_way_points", []) or [])
        prog = _get(raw, "lap_progress", None)
        prog = float(prog) if prog is not None else None

        # ---- 다음 경유점까지 남은 기준선 거리 (along) 와 경유점 통과 감지 ----
        # 경유점 20개까지의 거리 목록을 지난 프레임과 비교: 한 칸 지났으면 새 목록[k] ≈ 옛 목록[k+1] − 이동거리.
        # 먼 경유점일수록 이 관계가 정확해서, 충돌·후진으로 속도 추정이 틀려도 통과 여부를 확실히 가려냄.
        a_mag = math.sqrt(max(dist[0] ** 2 - tm * tm, 0.0)) if dist else 0.5 * L
        teleport = False
        k_pass = 0
        along_m: Optional[float] = None          # 측정한 남은 거리 (API 경유점 구간 기준, 장애물 옆 위치 옮길 때 씀)
        if self.prev_along is None or not dist or not self.prev_dist:
            along = a_mag
        else:
            po_d = self.prev_dist
            best = None
            for h in (0, 1, -1, 2):
                ds_ = []
                for k in range(2, 17):
                    j = k + h
                    if 0 <= j < len(po_d) and k < len(dist):
                        ds_.append(po_d[j] - dist[k])
                if len(ds_) < 5:
                    continue
                mean = sum(ds_) / len(ds_)
                sd = math.sqrt(sum((x - mean) ** 2 for x in ds_) / len(ds_))
                score = sd + 0.5 * abs(mean - v * dt) + 0.2 * abs(h)
                if best is None or score < best[0]:
                    best = (score, h, mean)
            if best is None:
                along = a_mag
            else:
                score, k_pass, moved = best
                pred = self.prev_along - moved + k_pass * L
                a_meas = a_mag if abs(a_mag - pred) <= abs(-a_mag - pred) else -a_mag
                along_m = a_meas
                # 급커브 기준선 이어 붙이기 (2026-11-29 Map 61): 경유점 한 칸에 25~52° 꺾이는 커브에서 차가 안쪽을 자르면 API 가
                #  다음 경유점으로 일찍 넘어가는데(남은 거리 6.2 m 인데 다음 칸), 남은 거리를 직선 투영(a_mag)으로 바로 다시 잡으면
                #  구간 안 위치가 튀어 누적 거리가 7~13 m, 기준선 방향이 약 38° 한 번에 바뀜 (61 한 바퀴 16번, 그 순간 조향 −1 → +1)
                #  → 남은 거리는 '지난 값 − 이동 거리'로 이어 가고 측정값으로는 along_gain 만큼만 보정 (1 = 예전)
                #  예측(이동 거리 = 경유점 직선거리 줄어든 양)은 커브에서 실제보다 작아 평소에도 1.5 m 쯤 어긋남 → 어긋남이 along_jump m 안이면
                #  측정값 그대로, 그보다 3 m 더 크면 along_gain 배로만 보정, 그 사이는 섞음 (급커브 11 m 튐만 천천히)
                d_m = a_meas - pred
                if abs(d_m) > c.along_jump:
                    w_m = clamp((abs(d_m) - c.along_jump) / 3.0, 0.0, 1.0)
                    along = pred + (1.0 - w_m * (1.0 - c.along_gain)) * d_m
                else:
                    along = a_meas
                if score > 6.0:
                    teleport = True
        if teleport:
            # 리셋 등으로 순간이동: API 진행률로 대략 위치를 다시 잡음
            self.resyncs += 1
            along = a_mag
            self.prev_seg_rel = 0.0
            if self.s_per_prog and prog is not None:
                s_target = self.s_per_prog * prog
                self.wp_count = int(round((s_target + (self.u0 or 0.0) - (L - along)) / L))
        elif k_pass != 0 and self.prev_th is not None:
            po = self.prev_th
            # 절대 진행 방향용: 새 구간 방향 = 옛 구간 기준 po[k_pass−1] (뒤로 지나면 새 th 기준으로 되돌림)
            if 1 <= k_pass <= len(po):
                self.course_base += po[k_pass - 1]
            elif k_pass < 0 and -k_pass <= len(th):
                self.course_base -= th[-k_pass - 1]
            if k_pass >= 1:
                turns = [po[0]] if k_pass == 1 else [po[0], po[1] - po[0]]
                # 출발 지점 엉터리 각도(2026-11-26 Map 61·70·71: ±150°)는 0 으로: 실제 도로는 10 m 에 60° 넘게 꺾이지 않음.
                #  그대로 두면 첫 경유점을 지난 뒤에도 '방금 지난 구간 방향'으로 남아 다음 구간 기준선이 휘고,
                #  랩 길이 감지용 꺾임 합도 360° 에서 150° 어긋나 랩 길이를 못 찾음
                lim = c.launch_glitch_deg * DEG
                self.zeroed = [round(tr / DEG) for tr in turns if abs(tr) > lim]   # 로그용
                turns = [tr if abs(tr) <= lim else 0.0 for tr in turns]
                for tr in turns:
                    self.seq.append(int(round(tr / DEG)))
                self.prev_seg_rel = -turns[-1]
                self.passes += k_pass
            else:                                       # 뒤로 경유점을 넘어감 (후진)
                for _ in range(-k_pass):
                    if self.seq:
                        self.seq.pop()
                self.prev_seg_rel = 0.0
            self.wp_count += k_pass
        self.prev_along = along
        self.prev_th = th
        self.prev_dist = list(dist)
        # 로그용 진단 (2026-11-29 Map 61 결승 앞 급커브): [통과 칸, 남은 거리, a_mag, 이전 구간 방향°, 다음 구간 방향°, 지운 꺾임°]
        self.dbg = [k_pass, round(along, 2), round(a_mag, 2), round(self.prev_seg_rel / DEG, 1),
                    round(th[0] / DEG, 1), getattr(self, "zeroed", []),
                    [round(x, 2) for x in dist[:5]], round(tm, 2), [round(a / DEG, 1) for a in th[:4]]]
        self.zeroed = []

        # ---- 매끈한 기준선 ----
        u = L - along                                  # 현재 구간 시작점(뒤 경유점)부터 온 거리
        if self.u0 is None:
            self.u0 = u
        Vp = 0.5 * self.prev_seg_rel                   # 뒤 경유점 방향
        V = [0.5 * th[0]] + [0.5 * (th[k - 1] + th[k]) for k in range(1, 20)]   # 앞 경유점들 방향
        f = clamp(u / L, -0.6, 1.6)
        h_c = Vp + (V[0] - Vp) * f                     # 내 위치의 기준선 방향
        n = tm - self._bulge(Vp, V[0], u, L)
        u_mid = u - 0.5 * max(v, 0.0) * dt             # moving_angle 은 지난 0.1초 평균 방향 → 그 중간 지점 기준
        h_mid = Vp + (V[0] - Vp) * clamp(u_mid / L, -0.6, 1.6)
        psi = ma - h_mid
        kr0 = (V[0] - Vp) / L
        kr_next = (V[1] - V[0]) / L

        knot_d = [0.0]
        knot_th = [0.0]
        for k in range(20):
            dk = along + L * k
            if dk > 0.5:
                knot_d.append(dk)
                knot_th.append(V[k] - h_c)
        knot_d.append(along + L * 20)
        knot_th.append(th[19] - h_c)

        # 장애물·다른 차 옆 위치를 기준선으로 옮길 때의 남은 거리 (2026-11-30): 남은 거리를 이어 붙이는 동안(along_gain) 측정값과
        #  어긋나면 커브 안 장애물의 경유점 구간이 잘못 잡혀 옆 위치가 틀어짐 (61 s≈1947·2116 새 사고, 이어 붙이기 켠 4번 중 3번)
        #  → along_obs_meas 면 장애물 쪽은 측정값(API 경유점 구간)으로
        al_o = along_m if (c.along_obs_meas and along_m is not None) else along
        u_o = L - al_o

        def lat_offset(d: float) -> float:
            if d < al_o:
                return self._bulge(Vp, V[0], clamp(u_o + d, -L, 2 * L), L)
            k = min(int((d - al_o) // L), 19)
            uu = d - al_o - k * L
            a0 = V[k] - th[k]
            a1 = (V[k + 1] if k + 1 < 20 else th[k]) - th[k]
            return self._bulge(a0, a1, uu, L)

        obstacles = []
        for o in _get(raw, "track_forward_obstacles", []) or []:
            d = _field(o, "dist", 0)
            m = _field(o, "to_middle", 1)
            obstacles.append((d, m - lat_offset(d)))
        opponents = []
        for o in _get(raw, "opponent_cars_info", []) or []:
            d = _field(o, "dist", 1)
            m = _field(o, "to_middle", 2)
            sp = _field(o, "speed", 3) / 3.6
            if d > -u_o:
                m -= lat_offset(d)
            opponents.append((d, m, sp))

        s = self.wp_count * L + u - self.u0
        if prog is not None and prog > 2.0 and s > 50.0 and not teleport:
            r = s / prog
            self.s_per_prog = r if self.s_per_prog is None else self.s_per_prog + 0.05 * (r - self.s_per_prog)

        # 출발 지점 도로 정보 이상: 첫 경유점을 지나기 전에 다음 구간이 launch_glitch_deg 넘게 꺾였다고 나옴
        #  (2026-11-26 Map 61·70·71 은 출발 때마다 150°, 다른 맵은 0~2°). 이때는 to_middle·moving_angle 도 엉터리
        #  (배틀에서는 to_middle 부호까지 뒤집힘 +3.35 → −3.97)
        launch_glitch = self.passes == 0 and abs(th[0]) > c.launch_glitch_deg * DEG
        if self.start_win is None and not launch_glitch:
            # 랩 길이 감지용 '출발 때 본 앞 20구간 각도'. 출발 지점 정보가 엉터리면(모든 값이 엉터리 구간 기준 누적 각도)
            #  첫 경유점을 지난 뒤에 잡고, 그만큼(start_win_wp 칸)을 랩 길이 계산에서 뺌
            self.start_win = [int(round(a)) for a in ang[:20]]
            self.start_win_wp = self.wp_count
        if k_pass >= 1:
            self.cum_turn += sum(self.seq[-k_pass:]) if len(self.seq) >= k_pass else 0
        lap_found = None
        if k_pass >= 1 and self.lap_wp is None and not teleport:
            lap_found = self._detect_lap([int(round(a)) for a in ang[:20]])

        return Frame(v=v, n=n, psi=psi, obstacles=obstacles, opponents=opponents, course=ma + self.course_base,
                     collided=bool(_get(raw, "collided", False)), half=half_limit,
                     knot_d=knot_d, knot_th=knot_th, kr0=kr0, kr_next=kr_next, s=s,
                     moving_forward=fwd, progress_api=prog, n_raw=tm, teleport=teleport, launch_glitch=launch_glitch,
                     lap_len_found=lap_found)

    def _detect_lap(self, win: List[int]) -> Optional[float]:
        """한 바퀴 길이 감지.
        ① 지금 보이는 앞 20구간 각도가 출발할 때 본 것과 같고(±1도), 지금까지 꺾인 각도 합이 ±360도면
           바로 지금이 출발선 (출발선을 지나는 순간에 알아냄)
        ② ①이 불가능한 경우(출발 앞이 긴 직선 등) 꺾인 각도 기록에서 출발 직후와 같은 모양이 다시 나오면 한 바퀴"""
        sw = self.start_win or []
        if (self.wp_count >= 25 and sw and sum(abs(x) for x in sw) >= 15
                and abs(abs(self.cum_turn) - 360) < 25 and all(abs(a - b) <= 1 for a, b in zip(win, sw))):
            self.lap_wp = self.wp_count - self.start_win_wp
            return self.lap_wp * self.L
        seq = self.seq
        n = len(seq)
        for m in (30, 60, 90):
            W = n - m
            if W < 25:
                continue
            ref = seq[0:m]
            if sum(abs(x) for x in ref) < 20:
                continue
            if all(abs(a - b) <= 1 for a, b in zip(seq[W:n], ref)) and abs(abs(sum(seq[0:W])) - 360) < 25:
                self.lap_wp = W
                return W * self.L
        return None


class AlphaBeta:
    """잡음 섞인 값과 그 변화율을 함께 추정. 프레임 간격이 달라도 같은 시간 상수(tau)로 동작."""

    def __init__(self, tau: float):
        self.tau = tau
        self.x: Optional[float] = None
        self.r = 0.0

    def update(self, z: float, dt: float) -> Tuple[float, float]:
        if self.x is None:
            self.x = z
            return z, 0.0
        a = 1.0 - math.exp(-dt / self.tau)
        b = a * a / (2.0 - a)
        xp = self.x + self.r * dt
        res = z - xp
        self.x = xp + a * res
        self.r += b * res / dt
        return self.x, self.r

    def reset(self, z: float) -> None:
        self.x, self.r = z, 0.0



# =====================================================================
# 2. 도로 형상
# =====================================================================
class RoadGeometry:
    """꼭짓점(거리, 방향) 목록으로 기준선 좌표를 복원. x=앞, y=오른쪽, 내 옆 기준선 점이 원점.
    꼭짓점 사이 방향은 선형으로 바뀐다고 본다 (구간마다 곡률 일정)."""

    def __init__(self, ds: List[float], th: List[float]):
        self.ds = list(ds)
        self.th = list(th)
        self.cx = [0.0]
        self.cy = [0.0]
        for i in range(1, len(self.ds)):
            seg = self.ds[i] - self.ds[i - 1]
            mid = 0.5 * (self.th[i - 1] + self.th[i])
            self.cx.append(self.cx[-1] + seg * math.cos(mid))
            self.cy.append(self.cy[-1] + seg * math.sin(mid))
        self.length = self.ds[-1]

    def heading(self, d: float) -> float:
        if d >= self.length:          # 끝 너머는 마지막 방향으로 곧게
            return self.th[-1]
        return lerp_list(self.ds, self.th, max(d, 0.0))

    def curvature(self, d0: float, d1: float) -> float:
        if d1 - d0 < 1e-6:
            return 0.0
        return (self.heading(d1) - self.heading(d0)) / (d1 - d0)

    def point(self, d: float) -> Tuple[float, float]:
        if d >= self.length:
            h = self.th[-1]
            r = d - self.length
            return self.cx[-1] + r * math.cos(h), self.cy[-1] + r * math.sin(h)
        d = max(d, 0.0)
        i = max(0, min(bisect.bisect_right(self.ds, d) - 1, len(self.ds) - 2))
        r = d - self.ds[i]
        mid = 0.5 * (self.th[i] + self.heading(d))
        return self.cx[i] + r * math.cos(mid), self.cy[i] + r * math.sin(mid)

    def path_point(self, d: float, n: float) -> Tuple[float, float]:
        x, y = self.point(d)
        h = self.heading(d)
        return x - n * math.sin(h), y + n * math.cos(h)


# =====================================================================
# 3. 경로 계획: 2차 격자 DP + 최소 곡률 평활화
# =====================================================================
@dataclass
class Plan:
    d: List[float]
    n: List[float]
    kappa: List[float]        # 경로 곡률 (station 0..K)
    blocked: List[bool]       # 그 지점에 빠져나갈 틈이 없음
    lo: List[float]
    hi: List[float]


class PathPlanner:
    def __init__(self, cfg: Config):
        self.cfg = cfg
        self.prev_abs: List[Tuple[float, float]] = []   # (누적거리, n) 지난 계획
        self.prev_dp_abs: List[Tuple[float, float]] = []   # (누적거리, n) 지난번 격자 DP 가 고른 칸
        self.kr_hist: List[Tuple[float, float]] = []       # (누적거리, |기준선 곡률|) 방금 지나온 도로 모양 (gap_center_tight_k 용, 최근 gap_center_back m)
        self.anchor_w = 0.0                                  # 계획 시작점을 지난 계획 쪽으로 옮긴 비율 (로그용)
        self.free_abs: List[Tuple[float, float]] = []      # (누적거리, n) 장애물 없는 최소 곡률 선 (w_line 용, 매 프레임 다시 다듬음)
        M = cfg.lanes
        self.M = M

    def _blocks(self, fr: Frame, d_list: List[float], t_list: List[float]) -> List[List[Tuple[float, float]]]:
        """각 지점에서 막힌 옆 구간 목록."""
        c = self.cfg
        out: List[List[Tuple[float, float]]] = [[] for _ in d_list]
        half_len_obs = 0.5 * (c.car_length + c.obstacle_length) + c.long_buffer
        half_w_obs = 0.5 * (c.car_width + c.obstacle_width) + c.lat_buffer
        half_len_obs += 0.5 * c.plan_ds          # 지점 사이(6.25 m)로 빠져나가는 틈이 없게 반 칸 더 막음
        for dist, m in fr.obstacles:
            for k, d in enumerate(d_list):
                if abs(d - dist) < half_len_obs:
                    out[k].append((m - half_w_obs, m + half_w_obs))
        half_len_car = c.car_length + c.long_buffer
        half_w_car = c.car_width + c.lat_buffer
        for dist, m, vo in fr.opponents:
            if dist < -c.car_length:
                continue                       # 뒤차는 피하지 않음
            for k, d in enumerate(d_list):
                pos = dist + vo * t_list[k]    # 내가 d에 도착할 때 상대 위치 예측
                if abs(d - pos) < half_len_car:
                    out[k].append((m - half_w_car, m + half_w_car))
        return out

    def _free_line(self, n0: float, n_m1: float, kr: List[float], B: float, travel: float,
                   d_list: List[float], prev_n: List[float]) -> List[float]:
        """장애물 없는 최소 곡률 선 (도로 끝 통로 안, 시작은 계획과 같은 차 자세). 지난 프레임 선에서 이어 다듬어 빨리 수렴."""
        c = self.cfg
        ds = c.plan_ds
        K = len(d_list) - 1
        es = getattr(self, "es_now", c.edge_soft)
        Bs = B - es if es > 0.0 else B
        if self.free_abs:
            fa_d = [p[0] for p in self.free_abs]
            fa_n = [p[1] for p in self.free_abs]
            init = [lerp_list(fa_d, fa_n, travel + d) for d in d_list]
        else:
            init = list(prev_n)
        ext = [n_m1, n0] + [clamp(x, -Bs, Bs) for x in init[1:]]
        kk = [kr[k] * ds * ds for k in range(K + 1)]
        for _ in range(c.smooth_iters):
            for k in range(1, K + 1):
                i = k + 1
                num = -(kk[k - 1] - 2 * ext[i - 1] + ext[i - 2])
                den = 1.0
                if k <= K - 1:
                    num += 2 * (kk[k] + ext[i + 1] + ext[i - 1])
                    den += 4.0
                if k <= K - 2:
                    num += -(kk[k + 1] + ext[i + 2] - 2 * ext[i + 1])
                    den += 1.0
                ext[i] = clamp(num / den, -Bs, Bs)
        free = ext[1:]
        self.free_abs = [(travel + d, nn) for d, nn in zip(d_list, free)]
        return free

    def plan(self, fr: Frame, geo: RoadGeometry, travel: float, t_list: List[float], anchor_ok: bool = False) -> Plan:
        c = self.cfg
        K, M, ds = c.plan_stations, self.M, c.plan_ds
        B = max(0.5, fr.half - 0.5 * c.car_width - c.edge_margin)
        # 도로 폭에 비례한 끝 여유 (2026-11-30): 61(반폭 11 m) 은 1.0 이 필요 (s≈5712 벽이 도로 끝선 바로 밖), 31(반폭 8 m) 은 1.0 이면 통로가 ±6.5 로 좁아
        #  고속에서 여유선을 자주 넘고 그때 자세 곡률로 목표 속도가 무너짐 (31 s≈1900~1960 사고: 여유 0.5 에서 8번 중 2번, 1.0 에서 8번 중 5번)
        es = c.edge_soft
        if c.edge_soft_frac > 0.0:
            es = c.edge_soft_frac * max(fr.half - 1.25, 1.0)
        self.es_now = es
        lanes = [-B + 2 * B * j / (M - 1) for j in range(M)]
        d_list = [k * ds for k in range(K + 1)]
        kr = [geo.curvature(max(0.0, d - ds / 2), d + ds / 2) for d in d_list]
        blocks = self._blocks(fr, d_list, t_list)
        if c.gap_center_tight_k > 0.0:
            self.kr_hist.append((travel, abs(fr.kr0)))
            while self.kr_hist and (self.kr_hist[0][0] < travel - c.gap_center_back - 1.0 or self.kr_hist[0][0] > travel + 1.0):
                self.kr_hist.pop(0)
        # 끝 쪽으로 가는 차의 밀림 여유 (2026-11-30 Map 31 s≈1900~1960, Map 10 s≈1901): 150~180 km/h 로 끝선(−6.5) 쪽 계획을 따라가며
        #  진행 방향 −6 ~ −10° 로 다가가 계획보다 3 m 더 밀려 벌점선 밖 (조향을 되돌려도 지연 0.5초 동안 40 m/s 로 옆으로 흐름).
        #  옆 속도 u = v·sin(psi) 로 끝 쪽에 다가가면, 멈추는 데 드는 옆 거리 |u|·지연 + u²/(2·옆 가속) 만큼
        #  가까운 지점(그 거리를 가는 동안)의 그쪽 끝 여유를 늘려 계획선이 미리 돌아오게 함. 장애물 틈을 막으면 쓰지 않음
        ep_m, ep_side, ep_d = 0.0, 0.0, -1.0
        if c.edge_pred > 0.0 and fr.v > 15.0 and fr.moving_forward:
            u = fr.v * math.sin(clamp(fr.psi, -0.6, 0.6))
            if abs(u) > 0.3:
                ep_m = min(c.edge_pred_max, c.edge_pred * (abs(u) * c.edge_pred_lag + u * u / (2.0 * c.edge_pred_alat)))
                ep_side = 1.0 if u > 0 else -1.0
                ep_d = fr.v * (c.edge_pred_lag + abs(u) / c.edge_pred_alat) + 10.0

        # 지난 계획 (현재 위치 기준으로 옮김)
        prev_n = []
        for d in d_list:
            if self.prev_abs:
                prev_n.append(lerp_list([p[0] for p in self.prev_abs], [p[1] for p in self.prev_abs], travel + d))
            else:
                prev_n.append(fr.n)

        # 지난번에 고른 칸 (2026-11-25 Map 161 실측으로 넣음): 격자 DP 는 도로 폭을 11칸(칸 간격 1.3~2.1 m)으로 나눠 고르는데,
        #  긴 직선에서 두 칸의 비용이 거의 같으면 차가 두 칸 가운데를 지날 때마다 한 칸씩 뒤집혀 37.5 m 앞 목표가 한 번에 1.3 m 튐
        #  (빠른 직선 프레임의 7%, 0.8초 만에 되돌아가는 왔다 갔다). 그 뒤 1.5초 동안 조향 흔들림 0.113, 나머지 0.071 → 직선 흔들림.
        #  지난 계획(다듬은 선)은 칸 사이에 있어서 '그대로 두기'에 이득이 없었음 → 지난번에 고른 칸 자체에서 벗어나는 비용을 더함.
        #  장애물·다른 차가 계획 거리 안에 있으면 넣지 않음 (비킬 쪽을 바로 바꿔야 함. 넣으면 가짜 차 ssafy 에서 충돌)
        free_road = not any(blocks[k] for k in range(1, K + 1))
        prev_dp: List[Optional[float]] = []
        for d in d_list:
            if self.prev_dp_abs and free_road and c.plan_hyst > 0.0:
                prev_dp.append(lerp_list([p[0] for p in self.prev_dp_abs], [p[1] for p in self.prev_dp_abs], travel + d))
            else:
                prev_dp.append(None)

        # 고속 도로 끝 여유 (2026-11-29 Map 61 벌점): 기준 설정 61 벌점 9~14프레임/주행이 s≈1700 한 자리, 138~157 km/h 에서
        #  계획이 통로 끝(B)에 붙고 차가 그보다 2 m 넘쳐 벌점 경계 밖 (조향 지연 넘침은 속도에 비례)
        #  → 지점별 계획 속도가 edge_v0 를 넘으면 1 m/s 당 edge_v m 씩 끝 여유를 더함 (DP 끝 비용·평활화 통로, 최대 edge_v_max)
        # 급커브 안쪽 좌표 한계 (2026-11-30 Map 61 결승 직전 80° 급커브 두 개, 반지름 약 21 m): 레이싱 라인이 넓은 길(반폭 11) 을 다 써서
        #  차가 커브 안쪽으로 중심선에서 11.5 m 까지 들어감 = 반지름의 절반 넘게. 그러면 '중심선 따라 거리 s / 옆 거리 n' 좌표가 성립하지 않아
        #  (커브 중심 근처) 경유점 구간이 바뀔 때 s 가 13 m·진행 방향이 약 40° 튀고 조향이 흔들려 출구 장애물에 닿음 (기준 설정도 거의 매번)
        #  → 커브 안쪽으로는 frame_frac × 반지름 까지만 (곡률로만 정해짐, 반지름 40 m 넘는 코너엔 영향 없음). 0 이면 끔
        fin: List[Optional[Tuple[float, float]]] = [None] * (K + 1)
        if c.frame_frac > 0.0:
            for k in range(1, K + 1):
                kk_ = max(abs(kr[k]), abs(kr[k - 1]))
                if kk_ > 1e-4:
                    sgn = 1.0 if (kr[k] if abs(kr[k]) >= abs(kr[k - 1]) else kr[k - 1]) > 0 else -1.0
                    fin[k] = (sgn, c.frame_frac / kk_)
        ev = [0.0] * (K + 1)
        if c.edge_v > 0.0:
            for k in range(1, K + 1):
                vk = ds / max(t_list[k] - t_list[k - 1], 1e-3) if k < len(t_list) else max(fr.v, 0.0)
                ev[k] = min(c.edge_v_max, c.edge_v * max(0.0, vk - c.edge_v0))
        # 흐름을 아는 틈 고르기 (2026-12-03 Map 61 출구 장애물·s≈1942, Map 31 느린 주행): 차가 진행 방향 오차로 한쪽으로 흐르는데
        #  계획은 흐르는 쪽에 있는 장애물의 반대편 틈을 골라, 조향 지연 동안 장애물 쪽으로 더 흘러 닿거나 바로 앞에서 급히 비킴.
        #  옆 속도 u = v·sin(psi) 로 지점 k 시각 t 까지 흐를 수 있는 거리 = |u|·min(t, τ) + (t > τ 이면 그 뒤 옆 가속 a 로 멈출 때까지)
        #  → 흐르는 쪽 장애물의 가까운 경계를 넘으면 그 장애물 반대편 틈 칸에 drift_w × 넘는 양² (흐르는 쪽 틈이 막혀 있으면 BIG 이 이김)
        drift_u = 0.0
        if c.drift_w > 0.0 and fr.moving_forward and fr.v > 5.0:
            drift_u = fr.v * math.sin(clamp(fr.psi, -1.0, 1.0))
        # 지점별 비용
        node = [[0.0] * M for _ in range(K + 1)]
        for k in range(1, K + 1):
            pd = prev_dp[k]
            dext = 0.0
            if abs(drift_u) > 0.5 and blocks[k]:
                tk = t_list[k] if k < len(t_list) else d_list[k] / max(fr.v, 1.0)
                au = abs(drift_u)
                dext = au * min(tk, c.drift_tau)
                if tk > c.drift_tau:
                    tr = tk - c.drift_tau
                    tr_stop = au / c.drift_alat
                    if tr < tr_stop:
                        dext += au * tr - 0.5 * c.drift_alat * tr * tr
                    else:
                        dext += au * au / (2.0 * c.drift_alat)
                dext = max(dext, 0.0)
            for j, nj in enumerate(lanes):
                cost = c.w_cons * (nj - prev_n[k]) ** 2
                if pd is not None:
                    cost += c.plan_hyst * (nj - pd) ** 2
                edge = abs(nj) - (B - 1.0 - ev[k])
                if edge > 0:
                    cost += c.w_edge * edge * edge
                if fin[k] is not None and nj * fin[k][0] > fin[k][1]:
                    cost += BIG * 0.01           # 급커브 안쪽 좌표 한계 밖 (아래 frame_frac 설명)
                for lo, hi in blocks[k]:
                    if lo <= nj <= hi:
                        cost += BIG
                    else:
                        gap = lo - nj if nj < lo else nj - hi
                        if gap < 1.5:
                            if c.use_moon:
                                cost += c.w_near * (1.5 - gap) ** 2
                        # 피할 방향 유지 (2026-11-28 Map 31): 116 km/h 에서 계획이 장애물 오른쪽 → 0.2초 뒤 왼쪽으로 뒤집혀
                        #  브레이크 + 반대편으로 건너가다 도로 밖. 지난 프레임 계획이 지나간 쪽의 반대편 칸에 비용 (막히면 BIG 이 이김)
                        if c.w_side > 0.0 and self.prev_abs:
                            if prev_n[k] > hi and nj < lo:
                                cost += c.w_side
                            elif prev_n[k] < lo and nj > hi:
                                cost += c.w_side
                        if dext > 0.0:
                            if drift_u > 0.0 and lo > fr.n and nj < lo:
                                over = fr.n + dext - lo
                                if over > 0.0:
                                    cost += c.drift_w * over * over
                            elif drift_u < 0.0 and hi < fr.n and nj > hi:
                                over = hi - (fr.n - dext)
                                if over > 0.0:
                                    cost += c.drift_w * over * over
                node[k][j] = cost

        # 2차 DP (곡률 = 도로 곡률 + n'')
        inv = c.w_curv / (ds ** 3)
        n0 = fr.n
        n_m1 = fr.n - ds * math.tan(clamp(fr.psi, -1.2, 1.2))
        # 계획 시작점 (2026-11-25 Map 161 실측으로 고침): 예전에는 매 프레임 차의 지금 위치·진행 방향에서 출발해서
        #  차가 오른쪽으로 4° 틀어져 있으면 원래 칸으로 돌아오는 것보다 오른쪽 칸으로 옮기는 쪽이 싸서 계획이 차를 따라감
        #  (직선에서 계획이 튄 경우의 88~92% 가 그 순간 차가 향한 쪽). 그래서 조향이 바로잡지 못하고, 차가 반대로 휘면
        #  계획도 반대로 튀어 흔들림을 키움 → 장애물·다른 차가 없고 차가 지난 계획 가까이(옆 1.5 m, 방향 10° 안) 있으면
        #  지난 계획 위의 점·방향에서 출발 (차를 그 선으로 끌어오는 것은 조향이 함). 멀수록 차의 실제 자세 쪽으로 섞음
        #  코너(차 앞 50 m 안 곡률 반경 250 m 미만)에서는 하지 않음: 조향 지연으로 바깥으로 밀릴 때 실제 자세에서 다시 계획해야
        #  속도 계획이 다시 붙는 데 필요한 곡률을 봄 (코너에서도 하면 조향 지연 가짜 차 basic 벌점 7 → 75)
        # 계획 출발 방향 섞기 (2026-12-01 Map 31 s≈1925~1945): 조향 지연으로 차가 0.5초 넘게 더 돌면 계획이 차의 진행 방향에서 출발해
        #  같은 쪽으로 옮겨 가고(12.5 m 앞 −4.8 → −6.6) 차는 다시 그 계획을 따라 끝선 밖으로 → 출발 위치는 차 그대로 두고
        #  방향만 지난 계획 방향과 plan_psi_blend 비율로 섞어 그 되먹임을 줄임 (차가 지난 계획 2 m·15° 안일 때만)
        if c.plan_psi_blend > 0.0 and self.prev_abs and fr.moving_forward and fr.v > 10.0:
            pa_d0 = [p[0] for p in self.prev_abs]
            pa_n0 = [p[1] for p in self.prev_abs]
            pn_b = lerp_list(pa_d0, pa_n0, travel)
            psi_prev = math.atan((lerp_list(pa_d0, pa_n0, travel + ds) - pn_b) / ds)
            psi_car = clamp(fr.psi, -1.2, 1.2)
            if abs(fr.n - pn_b) < 2.0 and abs(psi_car - psi_prev) < 15.0 * DEG:
                psi_b = (1.0 - c.plan_psi_blend) * psi_car + c.plan_psi_blend * psi_prev
                n_m1 = n0 - ds * math.tan(psi_b)
        self.anchor_w = 0.0
        near_straight = max(abs(x) for x in kr[:9]) < 0.004
        # 장애물이 멀면 시작점 고정 (2026-11-29 Map 31 s 680~740 벽 사고, 31 사고 96번 중 22번): 130 m 앞 장애물 하나 때문에 고정이 꺼져
        #  160 km/h 에서 계획이 밀리는 차를 따라가 20 m 에 2 m 흘러 벽 → anchor_block_m 안에 막힌 구간이 없으면 고정 (기본 끝없음 = 예전)
        if (c.plan_anchor and anchor_ok and near_straight and self.prev_abs
                and not any(blocks[k] for k in range(1, K + 1) if d_list[k] < c.anchor_block_m)):
            pa_d = [p[0] for p in self.prev_abs]
            pa_n = [p[1] for p in self.prev_abs]
            pn0 = lerp_list(pa_d, pa_n, travel)
            slope = (lerp_list(pa_d, pa_n, travel + ds) - pn0) / ds
            dn = abs(fr.n - pn0)
            dpsi = abs(clamp(fr.psi, -1.2, 1.2) - math.atan(slope))
            w = clamp((1.5 - dn) / 1.0, 0.0, 1.0) * clamp((10.0 * DEG - dpsi) / (6.0 * DEG), 0.0, 1.0)
            if w > 0.0:
                n0 = (1.0 - w) * n0 + w * pn0
                n_m1 = (1.0 - w) * n_m1 + w * (pn0 - ds * slope)
            self.anchor_w = w
        # 최소한의 움직임으로 피하기 (2026-11-29 Map 31, 사용자 목표): 격자 DP 는 장애물 왼쪽·오른쪽을 고를 때 '장애물이 없으면 갈 선'을
        #  몰라서, 두 길의 비용이 비슷하면 그 선에서 8 m 벗어나는 쪽을 고르기도 함 (S자 장애물 옆 1.0: 레이싱 라인은 오른쪽인데
        #  왼쪽으로 돌아 끝(−8.6)까지 밀린 뒤 되돌아오다 장애물에 닿음, 6번 중 4번). → 매 프레임 장애물을 뺀 최소 곡률 선을
        #  (지난 프레임 선에서 이어서) 다듬어 두고, 장애물·다른 차가 보이면 칸 비용에 w_line × (그 선과의 거리)² 를 더함.
        #  그 선은 도로 모양과 지금 차 자세로만 만듦 (장애물 위치는 기억하지 않음)
        if c.w_line > 0.0:
            free = self._free_line(n0, n_m1, kr, B, travel, d_list, prev_n)
            if any(blocks[k] for k in range(1, K + 1)):
                for k in range(1, K + 1):
                    fk = free[k]
                    row = node[k]
                    for j, nj in enumerate(lanes):
                        row[j] += c.w_line * (nj - fk) ** 2
        slope = [[c.w_slope * (lanes[b] - lanes[a]) ** 2 / ds for b in range(M)] for a in range(M)]
        # 장애물 쪽으로 움직이며 지나기 비용 (2026-11-29 Map 31): S자 장애물(옆 1.0)을 왼쪽으로 지난 6번 중 5번 충돌.
        #  장애물 옆에서 차가 장애물 쪽으로 옆 속도 약 4 m/s 로 움직이는 중이라 조향 지연 0.5초 동안 약 2 m 더 들어옴
        #  (실제 추종 오차 2.6 m). 오른쪽 통과는 장애물 옆에서 멀어지는 쪽으로 움직여서 6번 모두 무사
        #  → 막힌 구간이 있는 지점으로 가는 칸 이동이 장애물 쪽이면 필요 여유 = 옆 속도 × toward_tau, 모자라면 w_toward × 모자람²
        tw: Dict[int, List[List[float]]] = {}
        tw1 = [0.0] * M
        if c.w_toward > 0.0:
            for k in range(1, K + 1):
                if not blocks[k]:
                    continue
                vk = ds / max(t_list[k] - t_list[k - 1], 1e-3) if k < len(t_list) else max(fr.v, 1.0)
                # 고속에서는 격자 칸 하나(1.5 m) 이동도 옆 속도가 크게 계산되지만 실제 경로는 평활화로 퍼짐
                #  (사이클 35: 133 km/h 에서 장애물 옆 내내 도로 끝 칸에 붙음) → 옆 속도 계산의 차 속도 상한 toward_vcap
                vk = min(vk, c.toward_vcap)
                gain = vk * c.toward_tau / ds

                def tpen(n_from: float, n_to: float) -> float:
                    s = n_to - n_from
                    p = 0.0
                    for blo, bhi in blocks[k]:
                        if n_to < blo and s > 0.0:
                            short = s * gain - (blo - n_to)
                        elif n_to > bhi and s < 0.0:
                            short = -s * gain - (n_to - bhi)
                        else:
                            continue
                        if short > 0.0:
                            p += c.w_toward * short * short
                    return p
                if k == 1:
                    tw1 = [tpen(n0, lanes[b]) for b in range(M)]
                else:
                    tw[k] = [[tpen(lanes[a], lanes[b]) for b in range(M)] for a in range(M)]
        # station 1
        cost1 = []
        for b in range(M):
            kap = kr[0] * ds * ds + lanes[b] - 2 * n0 + n_m1
            cost1.append(node[1][b] + inv * kap * kap + c.w_slope * (lanes[b] - n0) ** 2 / ds + tw1[b])
        # station 2
        dp = [[0.0] * M for _ in range(M)]
        tw2 = tw.get(2)
        for a in range(M):
            for b in range(M):
                kap = kr[1] * ds * ds + lanes[b] - 2 * lanes[a] + n0
                dp[a][b] = cost1[a] + node[2][b] + inv * kap * kap + slope[a][b] + (tw2[a][b] if tw2 else 0.0)
        bps: List[List[List[int]]] = []
        for k in range(3, K + 1):
            krk = kr[k - 1] * ds * ds
            new = [[0.0] * M for _ in range(M)]
            bp = [[0] * M for _ in range(M)]
            nk = node[k]
            twk = tw.get(k)
            for a in range(M):
                la2 = 2 * lanes[a]
                col = [dp[p][a] for p in range(M)]
                for b in range(M):
                    base = krk + lanes[b] - la2
                    best = BIG * 100
                    bi = 0
                    for p in range(M):
                        kap = base + lanes[p]
                        v = col[p] + inv * kap * kap
                        if v < best:
                            best = v
                            bi = p
                    new[a][b] = best + nk[b] + slope[a][b] + (twk[a][b] if twk else 0.0)
                    bp[a][b] = bi
            dp = new
            bps.append(bp)
        # 역추적
        best = BIG * 100
        ba = bb = 0
        for a in range(M):
            for b in range(M):
                if dp[a][b] < best:
                    best, ba, bb = dp[a][b], a, b
        idx = [0] * (K + 1)
        idx[K], idx[K - 1] = bb, ba
        for k in range(K, 2, -1):
            p = bps[k - 3][idx[k - 1]][idx[k]]
            idx[k - 2] = p
        n = [n0] + [lanes[idx[k]] for k in range(1, K + 1)]
        self.prev_dp_abs = [(travel + d, nn) for d, nn in zip(d_list[1:], n[1:])]

        # 통로(막히지 않은 구간) 결정
        lo_l, hi_l, blocked = [], [], []
        for k in range(K + 1):
            lo, hi = -B, B
            is_blocked = False
            # 장애물 쪽 부드러운 여유 (2026-11-29 Map 31·61 통과 기록): 평활화한 선은 막힌 구간 경계(장애물 중심에서 3.05 m)에
            #  딱 붙고, 실제 차는 추종 오차로 0.8~1 m 더 들어와 2.0~2.5 m 로 지남 → 이 간격에서 충돌 18번·통과 22번 (2.5~3.0 m 는 3·60)
            #  → 경계에서 obs_soft 만큼 더 떨어진 곳까지만 쓰되, 격자 DP 가 고른 칸보다 더 좁히지는 않음 (좁은 틈은 그대로 지나감)
            for blo, bhi in blocks[k]:
                if blo <= n[k] <= bhi:
                    is_blocked = True
                elif bhi < n[k]:
                    lo = max(lo, min(bhi + c.obs_soft, n[k]))
                elif blo > n[k]:
                    hi = min(hi, max(blo - c.obs_soft, n[k]))
            if k == 0:
                lo, hi = n0, n0
            elif es > 0.0 or ev[k] > 0.0:
                # 부드러운 도로 끝 여유 (2026-11-28): 평활화한 선은 통로 끝에 붙는데, 조향 지연으로 약 2 m 밀려 벌점이 남
                #  → 끝에서 edge_soft 만큼 더 안쪽까지만 쓰되, 격자 DP 가 그보다 바깥 칸을 골랐으면(그 길밖에 없는 틈) 원래 끝까지 허용
                #  (2026-11-29) 고속 여유 ev[k] 도 같은 방식으로 더함
                Bs = B - max(es, 0.0) - ev[k]
                #  (2026-11-29 Map 61 s≈540) 레이싱 라인도 맨 끝 칸을 자주 골라 예외가 늘 걸림 → edge_soft_strict 면
                #  예외는 그 지점에 장애물·다른 차 막힘이 있을 때만 (좁은 틈은 그대로 지나감)
                free_k = c.edge_soft_strict and not blocks[k]
                # 넓은 틈 (2026-11-30 Map 61 결승 앞 급커브 s≈5713): 장애물 둘(옆 +1.7·+0.1) 왼쪽 틈이 −10 ~ −3.4 로 넓은데도
                #  막힘이 있는 지점이라 예외가 걸려 선이 끝(−10.0)에 붙고 95~100 km/h 에서 0.3 m 더 밀려 벽에 닿음 (4번 모두)
                #  → edge_gap_min 이면 끝 여유를 둔 뒤에도 틈이 그만큼 남을 때는 예외를 쓰지 않음 (정말 좁은 틈만 끝까지)
                gap_lo = c.edge_gap_min > 0.0 and hi - (-Bs) >= c.edge_gap_min
                gap_hi = c.edge_gap_min > 0.0 and Bs - lo >= c.edge_gap_min
                if n[k] >= -Bs or free_k or gap_lo:
                    lo = max(lo, -Bs)
                if n[k] <= Bs or free_k or gap_hi:
                    hi = min(hi, Bs)
            if k > 0 and c.soft_return > 0.0 and es > 0.0 and d_list[k] < c.soft_return:
                # 부드러운 끝 여유선 밖에서 천천히 돌아오기 (2026-11-30 Map 31 s≈1932): 차가 여유선(−6.5) 밖 −7.1 에 있으면 계획이
                #  6 m 안에 −6.5 로 돌아와야 해서 첫 지점 곡률이 커지고 목표 속도가 149 → 77 → 50 km/h 로 무너짐 → 146 km/h 에서 급제동, 벌점선 밖.
                #  여유선은 벽이 아니라 선호 (진짜 한계 B 는 그 밖) → 차가 그 밖이면 그 쪽 통로를 차 위치에서 soft_return m 에 걸쳐 여유선으로 이음
                #  (그 쪽 한계가 여유선 자체일 때만. 장애물 쪽 한계는 그대로)
                Bs_r = B - es - ev[k]
                w_r = d_list[k] / c.soft_return
                if n0 < -Bs_r and abs(lo - (-Bs_r)) < 1e-6:
                    lo = max(-B, n0 + (-Bs_r - n0) * w_r)
                elif n0 > Bs_r and abs(hi - Bs_r) < 1e-6:
                    hi = min(B, n0 + (Bs_r - n0) * w_r)
            if k > 0 and ep_m > 0.0 and d_list[k] <= ep_d:
                Bp = B - max(es, 0.0) - ep_m
                if ep_side > 0 and Bp >= lo + 0.3:
                    hi = min(hi, Bp)
                elif ep_side < 0 and -Bp <= hi - 0.3:
                    lo = max(lo, -Bp)
            gc_ok = True
            if c.gap_center_tight_k > 0.0:
                # 급커브 직후 장애물만 (2026-12-02 Map 61 결승 직전 출구 장애물, 사이클 144·146 61 8번 중 7번 충돌): 급커브 출구에서는
                #  조향 지연 0.5초 때문에 진행 방향 오차가 +20 ~ +36° 남아 계획보다 1~3 m 장애물 쪽으로 들어감. 넓은 곡선(31 코너 0.025) 뒤 장애물은 그대로
                nb_ = int(c.gap_center_back / max(ds, 1e-3))
                kmax_ = max(abs(kr[j_]) for j_ in range(max(0, k - nb_), k + 1))
                if k - nb_ < 0:
                    # 창이 차 위치에서 잘리면 방금 지나온 도로 곡률도 봄 (사이클 147: 급커브를 지나 출구 장애물이 가까워지면 창이 잘려 꺼졌음)
                    s_k = travel + d_list[k]
                    for sa_, ka_ in self.kr_hist:
                        if sa_ >= s_k - c.gap_center_back and ka_ > kmax_:
                            kmax_ = ka_
                gc_ok = kmax_ > c.gap_center_tight_k
            if k > 0 and c.gap_center > 0.0 and gc_ok and blocks[k] and hi > lo:
                # 장애물 틈 가운데로 (2026-12-02 Map 61 s≈5622 등): 최소 곡률 평활화가 선을 막힘 경계(장애물 바로 옆) 에 붙이고 차는 추종 오차로
                #  1~2 m 더 들어가 닿음 → 막힘이 있는 지점의 통로를 틈 가운데 쪽으로 gap_center 비율만큼 좁힘 (넓은 틈일수록 장애물에서 멀리, 좁은 틈은 거의 그대로)
                mid_g = 0.5 * (lo + hi)
                half_g = 0.5 * (hi - lo) * (1.0 - c.gap_center)
                lo, hi = mid_g - half_g, mid_g + half_g
            if k > 0 and fin[k] is not None:
                # 급커브 안쪽 좌표 한계 (위 frame_frac 설명). 격자 DP 가 그 밖을 골랐으면(그 길밖에 없는 틈) 그 칸까지는 허용
                sgn, lim = fin[k]
                if sgn > 0:
                    hi = min(hi, max(lim, n[k]))
                else:
                    lo = max(lo, min(-lim, n[k]))
            lo_l.append(lo)
            hi_l.append(hi)
            blocked.append(is_blocked and k > 0)

        # 최소 곡률 평활화 (Σ(κ_road + n'')² 를 통로 안에서 최소화, 가우스-자이델)
        ext = [n_m1] + n            # ext[i] = n_{i-1}
        kk = [kr[k] * ds * ds for k in range(K + 1)]
        # 고속 옆 기울기 비용 (2026-12-02 Map 10 s≈340~470, 과이완으로 수렴한 선): 순수 최소 곡률 선은 155 km/h 에서 다음 코너 준비로
        #  40 m 안에 도로 폭을 가로지르고(−6.9 → +5.5), 조향 지연 0.5초인 차가 따라가다 넘쳐 반대쪽 도로 밖까지 나감.
        #  또 차 자세가 틀어지면 '지금 방향 그대로 곧게' 가 가장 싸서 선이 차를 되돌리지 않음
        #  → 계획 속도가 smooth_slope_v0 를 넘는 지점은 (n_k − n_{k−1})² 에 (속도 초과분)² 비례 가중을 더함 (느린 코너 정점 쪽은 그대로)
        wsl = [0.0] * (K + 2)
        if c.smooth_slope_w > 0.0:
            for k in range(1, K + 1):
                vk = ds / max(t_list[k] - t_list[k - 1], 1e-3) if k < len(t_list) else max(fr.v, 0.0)
                dv_ = max(0.0, vk - c.smooth_slope_v0)
                wsl[k] = c.smooth_slope_w * dv_ * dv_ / 100.0
        for _ in range(c.smooth_iters):
            for k in range(1, K + 1):
                if blocked[k]:
                    continue
                i = k + 1           # ext 인덱스
                terms_num = 0.0
                terms_den = 0.0
                # c_{k-1} = kk[k-1] + n_k - 2n_{k-1} + n_{k-2}
                a1 = kk[k - 1] - 2 * ext[i - 1] + ext[i - 2]
                terms_num += -a1
                terms_den += 1.0
                if k <= K - 1:
                    # c_k = kk[k] + n_{k+1} - 2n_k + n_{k-1}
                    a2 = kk[k] + ext[i + 1] + ext[i - 1]
                    terms_num += 2 * a2
                    terms_den += 4.0
                if k <= K - 2:
                    a3 = kk[k + 1] + ext[i + 2] - 2 * ext[i + 1]
                    terms_num += -a3
                    terms_den += 1.0
                if c.smooth_jerk_w > 0.0:
                    # 곡률 변화 비용 (2026-12-02 Map 31 s≈960~1010, Map 10 구간 11): 선의 곡률이 몇 지점 사이에 크게 바뀌면 (S자 옆 이동·코너 진입)
                    #  조향 지연 0.5초인 차는 그만큼 늦게 따라가 넘침 (진행 방향 +20° 넘침 → 장애물 바로 앞에서 급히 비킴).
                    #  d_j = c_{j+1} − c_j (c_j = 지점 j 의 곡률 × ds²) 의 제곱합을 더함 → 곡률이 천천히 바뀌는 선
                    wj_ = c.smooth_jerk_w
                    for j_, a_ in ((k - 2, 1.0), (k - 1, -3.0), (k, 3.0), (k + 1, -1.0)):
                        if 0 <= j_ <= K - 2:
                            d_ = (kk[j_ + 1] - kk[j_]) + ext[j_ + 3] - 3.0 * ext[j_ + 2] + 3.0 * ext[j_ + 1] - ext[j_]
                            terms_num += -wj_ * a_ * (d_ - a_ * ext[i])
                            terms_den += wj_ * a_ * a_
                if wsl[k] > 0.0:
                    terms_num += wsl[k] * ext[i - 1]
                    terms_den += wsl[k]
                if k < K and wsl[k + 1] > 0.0:
                    terms_num += wsl[k + 1] * ext[i + 1]
                    terms_den += wsl[k + 1]
                x = terms_num / terms_den
                if c.smooth_omega != 1.0:
                    # 과이완 (2026-12-02 Map 10): 이 문제(4차 미분 꼴) 는 가우스-자이델 수렴이 아주 느려 120번에도 격자 DP 초기값 근처에 머묾
                    #  (코너 경로 곡률/도로 곡률 0.83). 통로 상하한으로 자르는 사영 과이완(PSOR) 이라 해는 같고 수렴만 빠름
                    x = ext[i] + c.smooth_omega * (x - ext[i])
                ext[i] = clamp(x, lo_l[k], hi_l[k])
        # 계획선 기울기 한계 (2026-12-01 Map 61 s≈5520~5548): 128 km/h 에서 계획 뒤쪽이 한 프레임에 −3.8 → −9.2 로 바뀌어 45 m 안에 7.8 m 옮기는 선
        #  (12~25 m 기울기 0.15~0.2 = 옆 속도 약 6 m/s) → 조향 지연 0.5초인 차가 −22° 로 따라가다 끝선 밖 3 m (벌점). 속도 상한으로 막으면 급제동이 겹쳐 더 나쁨
        #  → 평활화한 선을 plan_slope_k0 지점부터 앞으로 훑으며 옆 기울기를 plan_slope_u / 차 속도 안으로 자름 (통로가 더 빠른 이동을 요구하면 통로 우선).
        #  차 앞 지점은 차 자세 몫이라 그대로. 속도 계획은 잘린 선의 곡률을 봄
        if c.plan_slope_u > 0.0 and fr.v > 15.0:
            smax = c.plan_slope_u / fr.v * ds
            for k in range(max(1, c.plan_slope_k0), K + 1):
                if blocked[k]:
                    continue
                i = k + 1
                dn_ = ext[i] - ext[i - 1]
                if abs(dn_) > smax:
                    ext[i] = clamp(ext[i - 1] + (smax if dn_ > 0 else -smax), lo_l[k], hi_l[k])
        n = ext[1:]
        kappa = []
        for k in range(K + 1):
            if k < K:
                kappa.append(kr[k] + (ext[k + 2] - 2 * ext[k + 1] + ext[k]) / (ds * ds))
            else:
                kappa.append(kr[k])
        # 곡률의 기하 배율 (2026-11-30 Map 61 결승 직전 급커브): 위 곡률은 '기준선 곡률 + 옆 위치 2차 미분' 근사라
        #  커브 안쪽에서 실제 반지름이 작아지는 것을 빼먹음. 기준선 위 곡선 P = C(s) + n·N(s) 의 곡률은
        #  (1 − n·kr) = a 라 두면 약 kr/a + n''/a² (옆 기울기 작을 때). 반지름 15 m 커브 안쪽 7 m 면 a = 0.55 → 실제 곡률 1.8배
        #  → 속도 계획이 53 km/h 를 허용, 차는 그 속도로 못 돌아 바깥(출구 장애물 쪽)으로 밀림. 반지름 200 m 커브 7 m 면 3.5% 차이
        if c.metric_kappa:
            for k in range(K + 1):
                a_ = clamp(1.0 - n[k] * kr[k], 0.3, 3.0)
                kappa[k] = kr[k] / a_ + (kappa[k] - kr[k]) / (a_ * a_)
        self.prev_abs = [(travel + d, nn) for d, nn in zip(d_list, n)]
        return Plan(d_list, n, kappa, blocked, lo_l, hi_l)


# =====================================================================
# 4. 속도 계획: 마찰원 + 전진/후진 패스
# =====================================================================
@dataclass
class Profile:
    d: List[float]
    v: List[float]
    t: List[float]
    lim: List[float] = field(default_factory=list)   # 지점별 옆 그립 한계 속도 (제동·가속 패스 전)


class SpeedPlanner:
    def __init__(self, cfg: Config):
        self.cfg = cfg

    def build(self, plan: Plan, geo: RoadGeometry, v0: float, mu: List[float],
              a_brake: float, decel: "DecelModel", a_drive: float, drag: float, vcap: float,
              ax_ratio: float = 1.0, bscale: Optional[List[float]] = None, kskip: float = 0.0,
              yaw_lock: float = 0.0) -> Profile:
        """ax_ratio: 제동 방향 그립 / 옆 그립 (1 = 원 모양 마찰원, 1보다 크면 앞뒤로 긴 타원).
        bscale: 지점별 계획 감속 배율 (장애물 앞에서 일찍·약하게 감속). None 이면 모두 1."""
        c = self.cfg
        ds = c.plan_ds
        N = int(c.profile_length / ds) + 1
        d_list = [k * ds for k in range(N)]
        kap = []
        for k, d in enumerate(d_list):
            road = geo.curvature(max(0.0, d - ds / 2), d + ds / 2)
            if k < len(plan.kappa):
                # 계획 경로 곡률을 쓰되, 도로 곡률의 일정 비율 아래로는 믿지 않음 (재계획 때 곡률이 커지는 문제 방지)
                kap.append(max(abs(plan.kappa[k]), c.kappa_floor * abs(road)))
            else:
                kap.append(abs(road))
        # 차 앞 자세 곡률 건너뛰기 (2026-11-29 Map 31): 계획 경로 첫 지점 곡률은 차의 지금 진행 방향에서 출발해서
        #  5° 틀어져 있으면 '6.25 m 안에 5° 바로잡기'(약 0.014)가 들어감 → 회피 중 흔들림마다 풀브레이크 (31 제동의 22%,
        #  대부분 장애물 앞), 브레이크 밟은 채 꺾다 미끄러져 충돌. 조향 지연 0.5초라 차는 그렇게 바로잡지도 못함
        #  → kappa_skip 안의 지점은 그 바로 뒤 지점의 경로 곡률과 도로 곡률(kappa_floor 배) 중 큰 값
        #  정상 자세(진행 방향 10° 안, 앞으로, 복구 1.5초 뒤, 15 m/s 넘게)일 때만 (kskip 은 step 이 정함): 충돌 뒤 벽을 향한 자세에서도
        #  건너뛰면 다시 벽으로 가속 (가짜 조향 지연 차에서 충돌 수백 번)
        if kskip > 0.0:
            ks = min(len(plan.kappa) - 1, int(math.ceil(kskip / ds - 1e-6)))
            for k in range(min(ks, N)):
                road = geo.curvature(max(0.0, d_list[k] - ds / 2), d_list[k] + ds / 2)
                steady = max(abs(plan.kappa[ks]), c.kappa_floor * abs(road))
                kap[k] = max(steady, min(kap[k], steady + c.kappa_skip_add))
        kap = [max(kap[max(0, k - 1):k + 2]) for k in range(N)]   # 앞뒤 지점 중 큰 곡률 사용
        v = []
        for k in range(N):
            ak = abs(kap[k])
            # 급커브 그립 (2026-11-30 Map 61 결승 직전 80° 급커브 두 개, 반지름 약 21 m): 계획은 그립 17.5 로 69 km/h 를 허용했지만
            #  64 km/h 에서 진행 방향 오차가 −53° 까지 (언더스티어) → 곡률이 tight_k 넘는 지점은 그립을 tight_scale 배 (1 = 예전)
            mu_k = mu[k] * c.tight_scale if (c.tight_scale < 1.0 and ak > c.tight_k) else mu[k]
            vk = vcap if ak < 1e-5 else min(vcap, math.sqrt(mu_k / ak))
            if c.grip_v_hi > 0.0 and c.grip_hi_ratio < 1.0 and vk > c.grip_v_hi and ak >= 1e-5:
                # 속도별 그립 (2026-12-02 Map 10): 그립 1.5 의 벌점은 160~180 km/h S 구간의 옆 넘침 (조향 지연 0.5초 × 속도) 에서 시작.
                #  느린 코너 (최저 119~126 km/h) 는 그립 한계라 더 쓸 수 있음 → 한계 속도가 grip_v_hi 를 넘는 곳만 그립을 grip_hi_ratio 배 (그 아래로는 안 내림)
                vk = max(c.grip_v_hi, min(vk, math.sqrt(mu_k * c.grip_hi_ratio / ak)))
            if yaw_lock > 0.0 and ak > 1e-5:
                # 조향 한계 (2026-12-02 Map 61 s≈1942·s≈5800 급커브 직후 장애물): 안쪽 선의 실제 곡률 (0.09~0.15) 이 조향을 끝까지 꺾어 낼 수 있는
                #  곡률 (실측 40 km/h 약 0.10, 55 km/h 약 0.075 = 최대 회전 속도 약 1.1 rad/s) 을 넘어 차가 바깥으로 흘러 진행 방향 +27 ~ +40° 로 출구 장애물 쪽.
                #  그립 한계는 그 속도를 허용했음 → 최대 회전 속도 / 곡률 로 속도 제한 (저속 급커브에서만 걸리고, 고속에서는 그립 한계가 먼저)
                vk = min(vk, yaw_lock / ak)
            if k < len(plan.blocked) and plan.blocked[k]:
                vk = 0.0
            # 계획 옆 속도 상한 (2026-12-01 Map 31 s≈1880~1960, 가짜 독일 s≈550): 고속에서 옆으로 옮기는 계획을 조향 지연 0.5초인 차가 따라가면
            #  진행 방향이 계획의 약 2배까지 넘쳐 끝선 밖 (176 km/h, 기울기 약 4° = 계획 옆 속도 3.3 m/s). 기준 설정이 안전하게 지나던 110~130 km/h 는
            #  옆 속도 약 2.5 m/s → 계획선 자체의 옆 기울기로 v ≤ lat_u_max / |dn/ds| (차 앞 lat_u_skip m 는 차 자세 몫이라 뺌)
            if c.lat_u_max > 0.0 and d_list[k] >= c.lat_u_skip and 1 <= k < len(plan.n) - 1:
                slope = abs(plan.n[k + 1] - plan.n[k - 1]) / (2.0 * ds)
                if slope > 1e-3:
                    vk = min(vk, max(c.lat_u_vmin, c.lat_u_max / slope))
            v.append(vk)
        v_lim = list(v)
        # 후진 패스: 가장 늦은 브레이킹 지점 (베르스타펜) + 코너 안 브레이크는 마찰원(타원)만큼만
        #  타원: 옆으로 lat 를 쓰고 있으면 제동은 (앞뒤 한계) × √(1 − (lat/옆 한계)²) 까지
        for k in range(N - 2, -1, -1):
            lat = v[k + 1] ** 2 * abs(kap[k])
            # 함께 쓰는 마찰원 (2026-12-01 Map 31 s≈1900~1960, 61 s≈5520~5548, 가짜 독일 s≈560): 차선을 바꾸며(옆 약 12) 세게 제동(약 12.7)하는 계획을
            #  조향 지연 0.5초인 차가 못 따라가 끝선 밖. brake_comb_scale 로 '옆 + 제동' 마찰원만 작게 → 옆으로 움직이기 전에 곧게 제동
            mu_c = mu[k] * c.brake_comb_scale
            ry = lat / max(mu_c, 1e-3)
            # 실측 풀브레이크 감속도와, 옆 그립을 쓰고 남은 마찰원 + (게임이 인정한 만큼의) 저항 중 작은 값
            vb2 = v[k + 1] ** 2
            #  (제동 축은 그대로 mu, 옆 축만 mu_c 인 타원: 곧은 곳 제동은 예전과 같고, 옆을 쓸수록 더 빨리 줄어듦)
            tire = mu[k] * ax_ratio * math.sqrt(1.0 - ry * ry) if ry < 1.0 else 0.0
            ab = min(a_brake, tire) + decel.B * vb2          # 브레이크 이득(부분 제동으로 실측)과 마찰원 중 작은 값
            if decel.n >= 20:                                  # 풀브레이크 실측이 쌓였으면 그 값도 상한으로
                ab = min(ab, 0.97 * (decel.A + decel.B * vb2))
            if bscale is not None:
                ab *= bscale[k]
            ab = max(ab, 0.15 * a_brake)
            lim = math.sqrt(v[k + 1] ** 2 + 2 * ab * ds)
            if lim < v[k]:
                v[k] = lim
        # 전진 패스: 현재 속도에서 낼 수 있는 가속
        v[0] = min(v[0], max(v0, 0.0))
        for k in range(N - 1):
            lat = v[k] ** 2 * abs(kap[k])
            room = mu[k] ** 2 - lat ** 2
            aa = a_drive - drag * v[k] ** 2
            aa = min(aa, math.sqrt(room)) if room > 0 else 0.1
            aa = max(aa, 0.1)
            lim = math.sqrt(v[k] ** 2 + 2 * aa * ds)
            if lim < v[k + 1]:
                v[k + 1] = lim
        t = [0.0]
        for k in range(N - 1):
            t.append(t[-1] + ds / max(0.5 * (v[k] + v[k + 1]), 1.0))
        return Profile(d_list, v, t, v_lim)


# =====================================================================
# 6. 추정기 (조향 이득 / 그립 / 브레이크·가속·저항)
# =====================================================================
class SteerGain:
    """조향 1당 곡률(1/m)을 속도 구간별 최소제곱으로 추정.
    - 조향 명령은 실제 반응 지연(조향 지연+측정 필터)에 맞춰 같은 지연을 준 값과 비교
      → 코너 진입(측정이 늦음)과 탈출(측정이 큼)의 오차가 서로 상쇄됨
    - 데이터가 적은 속도 구간은 '곡률형(g=상수)'과 '요레이트형(g·v=상수)' 중
      잔차가 작은 모델로 채움 (게임이 어떤 조향 방식인지 몰라도 스스로 판별)."""

    def __init__(self, init: float, lam: float = 0.998, interp: bool = False):
        self.interp = interp              # 칸 가운데 사이 선형 보간 (Config.gain_interp)
        self.bins = 16                    # 0~320 km/h, 20 km/h 간격
        self.lam = lam
        self.init = init
        self.sxx = [0.0] * self.bins
        self.sxy = [0.0] * self.bins
        self.cnt = [0] * self.bins
        # 전체 모델용 합 (곡률형 / 요레이트형)
        self.Sxx = 0.0
        self.Sxy_c = 0.0
        self.Syy_c = 0.0
        self.Sxy_y = 0.0
        self.Syy_y = 0.0
        self.samples = 0
        self.prior = 0.05                 # 사전값 무게 (조향² 단위)

    def _bin(self, v: float) -> int:
        return int(clamp(v * 3.6 / 20.0, 0, self.bins - 1))

    @property
    def c_curv(self) -> float:
        return (self.Sxy_c + self.prior * self.init) / (self.Sxx + self.prior)

    @property
    def c_yaw(self) -> float:
        return (self.Sxy_y + self.prior * self.init * 15.0) / (self.Sxx + self.prior)

    def _resid(self, sxy: float, syy: float) -> float:
        if syy <= 1e-12 or self.Sxx <= 1e-9:
            return 1.0
        return max(0.0, syy - sxy * sxy / self.Sxx) / syy

    @property
    def e_curv(self) -> float:
        return self._resid(self.Sxy_c, self.Syy_c)

    @property
    def e_yaw(self) -> float:
        return self._resid(self.Sxy_y, self.Syy_y)

    def model(self, v: float) -> float:
        gc, gy = self.c_curv, self.c_yaw / max(v, 3.0)
        if self.Sxx < 0.01:                     # 데이터가 아주 적으면 두 모델 판별 불가 → 곡률형(사전값 위주)
            return gc
        ec, ey = self.e_curv, self.e_yaw
        if ec < 0.7 * ey:
            return gc
        if ey < 0.7 * ec:
            return gy
        # 두 모델이 비슷하게 맞으면(속도 범위가 좁을 때) 더 '민감한' 쪽을 택함:
        #  이득을 크게 잡으면 덜 꺾는 쪽으로 틀리고(적분기가 보정), 작게 잡으면 과조향→마찰원 포화
        return max(gc, gy)

    def _bin_gain(self, b: int, m: float) -> float:
        # 구간 데이터 무게: 조향² 합 0.05 이상이면 구간 값 위주
        w = clamp(self.sxx[b] / 0.05, 0.0, 1.0)
        g = m
        if self.sxx[b] > 1e-6:
            gb = self.sxy[b] / self.sxx[b]
            gb = clamp(gb, 0.4 * m, 2.5 * m)
            g = w * gb + (1 - w) * m
        return g

    def get(self, v: float) -> float:
        m = self.model(v)
        if self.interp:
            # 칸 가운데((b+0.5)×20 km/h) 사이 선형 보간 (2026-12-02 Map 10 1랩 s≈600~670): 120~140 칸 0.048, 140~160 칸 0.038 이라
            #  140 km/h 를 넘나들 때마다 같은 목표 곡률의 조향 명령이 25% 튀고 지연 보상 예측도 바뀜 → 131~142 km/h 직선에서 진행 방향 +11 → −26° 흔들림
            x = v * 3.6 / 20.0 - 0.5
            b0 = int(math.floor(x))
            f = clamp(x - b0, 0.0, 1.0)
            b0c = int(clamp(b0, 0, self.bins - 1))
            b1c = int(clamp(b0 + 1, 0, self.bins - 1))
            g = (1.0 - f) * self._bin_gain(b0c, m) + f * self._bin_gain(b1c, m)
        else:
            g = self._bin_gain(self._bin(v), m)
        # 증거가 적을 때는 사전값의 30% 아래로 내려가지 않게 (작게 잘못 배우면 과조향 → 위험)
        if self.Sxx < 0.3:
            g = max(g, 0.3 * self.init)
        return g

    KEYS = ("sxx", "sxy", "cnt", "Sxx", "Sxy_c", "Syy_c", "Sxy_y", "Syy_y", "samples")

    def to_dict(self) -> Dict[str, Any]:
        return {k: getattr(self, k) for k in self.KEYS}

    def from_dict(self, d: Dict[str, Any]) -> None:
        for k in self.KEYS:
            if k in d:
                setattr(self, k, d[k])

    def update(self, v: float, steer: float, kappa: float) -> None:
        if abs(steer) < 0.02 or v < 4.0:
            return
        b = self._bin(v)
        l = self.lam
        self.sxx[b] = l * self.sxx[b] + steer * steer
        self.sxy[b] = l * self.sxy[b] + steer * kappa
        self.cnt[b] += 1
        self.Sxx = l * self.Sxx + steer * steer
        self.Sxy_c = l * self.Sxy_c + steer * kappa
        self.Syy_c = l * self.Syy_c + kappa * kappa
        kv = kappa * v
        self.Sxy_y = l * self.Sxy_y + steer * kv
        self.Syy_y = l * self.Syy_y + kv * kv
        self.samples += 1


class DriveModel:
    """가속도 = a_drive·스로틀 − drag·v² 를 최소제곱(지수 망각)으로 함께 추정."""

    def __init__(self, a0: float, d0: float, prior: float = 5.0, lam: float = 0.995):
        self.lam = lam
        # 특징: (스로틀, −v²/1000) → 계수: (a_drive, drag·1000)
        self.sxx = [[prior, 0.0], [0.0, prior]]
        self.sxy = [prior * a0, prior * d0 * 1000.0]
        self.a_drive, self.drag = a0, d0

    def update(self, thr: float, v2: float, acc: float) -> None:
        x1, x2 = thr, -v2 / 1000.0
        l = self.lam
        s = self.sxx
        s[0][0] = l * s[0][0] + x1 * x1
        s[0][1] = l * s[0][1] + x1 * x2
        s[1][0] = s[0][1]
        s[1][1] = l * s[1][1] + x2 * x2
        self.sxy[0] = l * self.sxy[0] + x1 * acc
        self.sxy[1] = l * self.sxy[1] + x2 * acc
        det = s[0][0] * s[1][1] - s[0][1] * s[1][0]
        if abs(det) < 1e-9:
            return
        a = (s[1][1] * self.sxy[0] - s[0][1] * self.sxy[1]) / det
        d = (s[0][0] * self.sxy[1] - s[1][0] * self.sxy[0]) / det / 1000.0
        if 1.0 < a < 30.0 and 0.0 < d < 0.01:
            self.a_drive, self.drag = a, d


class DecelModel:
    """풀브레이크 때 실제로 나오는 '총 감속도' = A + B·v² (최소제곱, 지수 망각).
    - 브레이크 힘이 한계면: A=브레이크 힘, B=공기저항 (고속일수록 더 잘 섬)
    - 타이어 그립이 한계면: A≈그립, B≈0 (속도와 무관)
    게임 물리가 어느 쪽이든 실측으로 맞춰짐. 사전값 B=0 은 '저항 덕을 안 본다'는 보수적 가정."""

    def __init__(self, a0: float, prior: float = 4.0, lam: float = 0.997):
        self.lam = lam
        self.sxx = [[prior, 0.0], [0.0, prior]]
        self.sxy = [prior * a0, 0.0]
        self.A, self.B = a0, 0.0
        self.n = 0

    def update(self, v2: float, dec: float) -> None:
        x1, x2 = 1.0, v2 / 1000.0
        l = self.lam
        s = self.sxx
        s[0][0] = l * s[0][0] + x1 * x1
        s[0][1] = l * s[0][1] + x1 * x2
        s[1][0] = s[0][1]
        s[1][1] = l * s[1][1] + x2 * x2
        self.sxy[0] = l * self.sxy[0] + x1 * dec
        self.sxy[1] = l * self.sxy[1] + x2 * dec
        det = s[0][0] * s[1][1] - s[0][1] * s[1][0]
        self.n += 1
        if abs(det) < 1e-9:
            return
        A = (s[1][1] * self.sxy[0] - s[0][1] * self.sxy[1]) / det
        B = (s[0][0] * self.sxy[1] - s[1][0] * self.sxy[0]) / det / 1000.0
        B = clamp(B, 0.0, 0.01)
        if B == 0.0 or B == 0.01:                 # 경계면 A만 다시 맞춤
            A = (self.sxy[0] - s[0][1] * B * 1000.0) / s[0][0]
        if 2.0 < A < 40.0:
            self.A, self.B = A, B

    def at(self, v: float) -> float:
        return self.A + self.B * v * v

    KEYS = ("sxx", "sxy", "A", "B", "n")

    def to_dict(self) -> Dict[str, Any]:
        return {k: getattr(self, k) for k in self.KEYS}

    def from_dict(self, d: Dict[str, Any]) -> None:
        for k in self.KEYS:
            if k in d:
                setattr(self, k, d[k])



class GripMap:
    """트랙 위치(10 m 구간)별 그립 배율 (해밀턴: 위험 코너 기억 / 문제없으면 조금씩 올림).
    랩 길이를 알면 구간 번호를 한 바퀴 단위로 접어서 다음 랩에도 그대로 씀."""

    def __init__(self, bin_len: float):
        self.bin_len = bin_len
        self.nb: Optional[int] = None
        self.mult: Dict[int, float] = {}
        self.danger: Dict[int, int] = {}
        self.used: Dict[int, float] = {}
        self.enabled = True                 # False: 해밀턴 끔 (모든 구간 1.0)
        self.frozen = False                 # True: 배율을 바꾸지 않음 (그립 학습 멈춤 실험)

    def set_lap(self, lap_len: float) -> None:
        nb = max(1, int(round(lap_len / self.bin_len)))
        self.nb = nb
        m: Dict[int, float] = {}
        for k, v in self.mult.items():
            m[k % nb] = min(m.get(k % nb, 9.0), v)
        self.mult = m
        dg: Dict[int, int] = {}
        for k, v in self.danger.items():
            dg[k % nb] = max(dg.get(k % nb, 0), v)
        self.danger = dg
        us: Dict[int, float] = {}
        for k, v in self.used.items():
            us[k % nb] = max(us.get(k % nb, 0.0), v)
        self.used = us

    def idx(self, s: float) -> int:
        i = int(math.floor(s / self.bin_len))
        return i % self.nb if self.nb else i

    def get(self, s: float) -> float:
        if not self.enabled:
            return 1.0
        return self.mult.get(self.idx(s), 1.0)

    def _around(self, s: float, width: int) -> List[int]:
        b = self.idx(s)
        out = []
        for k in range(-width, width + 1):
            i = b + k
            if self.nb:
                i %= self.nb
            elif i < 0:
                continue
            out.append(i)
        return out

    def cut(self, s: float, ratio: float, width: int, danger_laps: int) -> None:
        if self.frozen or not self.enabled:
            return
        for i in self._around(s, width):
            self.mult[i] = clamp(min(self.mult.get(i, 1.0), ratio), 0.5, 1.2)
            self.danger[i] = max(self.danger.get(i, 0), danger_laps)

    def scale_around(self, s: float, width: int, scale: float) -> None:
        if self.frozen or not self.enabled:
            return
        for i in self._around(s, width):
            self.mult[i] = min(1.0, self.mult.get(i, 1.0) * scale)

    def note_used(self, s: float, frac: float) -> None:
        i = self.idx(s)
        self.used[i] = max(self.used.get(i, 0.0), frac)

    def lap_end(self) -> None:
        if self.frozen or not self.enabled:
            self.used = {}
            return
        for i in set(self.danger) | set(self.used):
            if self.danger.get(i, 0) > 0:
                self.danger[i] -= 1
            elif self.used.get(i, 0.0) > 0.8:
                self.mult[i] = min(1.15, self.mult.get(i, 1.0) * 1.01)
        self.used = {}

    def to_dict(self) -> Dict[str, Any]:
        return {"bin_len": self.bin_len, "nb": self.nb,
                "mult": {str(k): round(v, 4) for k, v in self.mult.items() if abs(v - 1.0) > 1e-4}}

    def from_dict(self, d: Dict[str, Any]) -> None:
        if not d or abs(float(d.get("bin_len", self.bin_len)) - self.bin_len) > 1e-6:
            return
        self.mult = {int(k): float(v) for k, v in d.get("mult", {}).items()}
        if d.get("nb"):
            self.nb = int(d["nb"])


class FrameLogger:
    """프레임마다 한 줄(JSON)로 기록. 로컬 분석용. 실패해도 주행에는 영향 없음."""

    def __init__(self, path: str):
        self.f = None
        try:
            self.f = open(path, "a", encoding="utf-8")
        except Exception:
            self.f = None
        self.n = 0

    def write(self, rec: Dict[str, Any]) -> None:
        if self.f is None:
            return
        try:
            self.f.write(json.dumps(rec, ensure_ascii=False) + "\n")
            self.n += 1
            if self.n % 50 == 0:
                self.f.flush()
        except Exception:
            self.f = None

    def flush(self) -> None:
        if self.f is not None:
            try:
                self.f.flush()
            except Exception:
                pass


# =====================================================================
# 메인 두뇌
# =====================================================================
class RaceBrain:
    DRIVE, REVERSE, SETTLE, UTURN = "DRIVE", "REVERSE", "SETTLE", "UTURN"

    def __init__(self, cfg: Optional[Config] = None, half_limit: Optional[float] = None):
        self.cfg = cfg or Config()
        c = self.cfg
        self.half = half_limit if half_limit else c.half_road_width
        self.adapter = SsafyAdapter(c)
        self.planner = PathPlanner(c)
        self.speed_planner = SpeedPlanner(c)
        self.steer_gain = SteerGain(c.steer_gain_init, interp=c.gain_interp)
        self.grip = GripMap(c.bin_len)
        self.a_lat = c.a_lat_init
        self.a_brake = c.a_brake_init            # 브레이크 1당 타이어 감속도 (부분 브레이크로 추정)
        self.decel = DecelModel(c.a_brake_init + 1.0)   # 풀브레이크 총 감속도 모델
        self.a_drive = c.a_drive_init
        self.drag = c.drag_init
        self.lap_len: Optional[float] = None
        self.ghost: Optional[Dict[int, float]] = None   # 최고 랩의 구간별 통과 시간
        self.best_lap: Optional[float] = None
        self.mem_auto_sign = 1.0
        self.memory_loaded = False
        self.load_memory()
        if self.lap_len:
            self.grip.set_lap(self.lap_len)
        self.grip.enabled = c.use_hamilton
        self.grip.frozen = not c.learn_grip

        # 상태
        self.t = 0.0
        self.t_move = 0.0
        self.started = False
        self.finished = False
        self.travel = 0.0
        self.lap = 0
        self.lap_t = 0.0
        self.prev: Optional[Frame] = None
        self.f_v = AlphaBeta(0.06)
        self.f_psi = AlphaBeta(0.05)
        self.f_n = AlphaBeta(0.05)
        self.f_course = AlphaBeta(0.05)
        self.kmc = 0.0                                           # 절대 진행 방향으로 잰 곡률 (로그·kmeas_course 용)
        self.drive_model = DriveModel(self.a_drive, self.drag)
        self.hist: List[Tuple[float, float, float, float]] = []   # (시간, 속도, 스로틀, 브레이크)
        self.prev_steer = 0.0
        self.prev_throttle = 0.0
        self.prev_brake = 0.0
        self.integ = 0.0
        self.kappa_meas = 0.0
        self.kappa_des = 0.0
        self.kdes_sent: List[Tuple[float, float, float]] = []   # 최근 보낸 목표 곡률 (시각, 곡률, 프레임 간격)
        self.kdes_lagged = 0.0                                   # 학습한 조향 지연만큼 늦춘 목표 곡률 (그립 학습용)
        self.smith_w = 0.0                                       # 조향 지연 보상을 섞는 비율 (0~1)
        self.ld_f: Optional[float] = None                        # 조향 목표점까지 거리 (직선 모드에서 길어짐)
        self.straight_w = 0.0
        self.straight_on = False                                  # 직선 모드가 켜져 있는지 (켜고 끄는 문턱이 다름)
        self.gs0 = c.grip_scale                               # 지금 자리의 그립 배율 (조향 곡률 상한에 씀)
        self.bumps: List[Tuple[float, float, float]] = []      # 충돌 직후 비켜 갈 자리 (누적 주행 거리, 옆 n, 시각) — 지나가면 지움
        self.traffic_seen = False                           # 이번 주행에서 장애물·다른 차를 한 번이라도 봤는지 (센서)
        self._clear_saved: Optional[Dict[str, Any]] = None  # 장애물 없는 길 모드에서 바꿔 둔 Config 원래 값 (None = 아직 안 바꿈, {} = 되돌림)
        self.psi_rate = 0.0
        self.slip_frames = 0
        self.grow_frames = 0
        self.global_slips = 0
        self.best_clean = 0.0
        self.slip_spots: List[Tuple[float, float, float]] = []
        self.steer_filt = 0.0
        self.steer_lagged = 0.0
        self.steer_win: List[float] = []
        self.sg_xx = self.sg_xy = self.sg_yy = 0.0
        self.sg_n = 0
        # 조향 → 측정 곡률 사이 지연은 게임·주기마다 다름 → 후보 여러 개를 같이 추적해 가장 잘 맞는 것을 씀
        self.lag_taus = [0.08, 0.16, 0.25, 0.35, 0.5]
        if c.lag_max_cand > 0.5:
            # 실제 차는 늘 후보 최대 0.5초로 학습됨 (2026-11-29) → 더 긴 후보를 두어 실제 지연을 배울 수 있게 (기본 0.5 = 예전)
            self.lag_taus.append(c.lag_max_cand)
        self.lag_sig = [0.0] * len(self.lag_taus)
        self.lag_sxx = [0.0] * len(self.lag_taus)
        self.lag_sxy = [0.0] * len(self.lag_taus)
        self.lag_syy = 0.0
        self.lag_best = int(clamp(getattr(self, "mem_lag_best", 1), 0, len(self.lag_taus) - 1))   # 메모리에서 이어받음
        self.a_cmd_f = 0.0
        self.acc_sent: List[Tuple[float, float, float]] = []   # 최근에 보낸 가감속 명령 (시각, 기대 가속도, 프레임 간격)
        self.v_pred = 0.0
        self.last_recover_t = -9.0
        # 브레이크 뒤 구동 공백 학습 (gap_dv 는 차 특성이라 메모리에서 이어받음)
        if not hasattr(self, "gap_dv"):
            self.gap_dv = 0.0                  # 놓은 뒤 계획보다 더 떨어지는 속도 (m/s)
        self.brk_v0: Optional[float] = None    # 이번 감속을 시작할 때 속도
        self.brk_last_t = -9.0                 # 마지막으로 브레이크를 밟은 시각
        self.gap_track: Optional[List[float]] = None   # [놓은 시각, 계획 최저 속도, 지금까지 실제 최저 속도]
        self.gap_events = 0
        # 제동 방향 그립 (타원 마찰원 앞뒤 한계, m/s²). 처음엔 옆 그립과 같게 → 지금까지와 같은 원 모양에서 시작
        #  옆 그립보다 낮은 값으로 시작하지 않음 (예전 오판으로 깎인 저장값 10.38 < 옆 그립 11.42 를 바로잡음)
        if not getattr(self, "brake_cap", None) or self.brake_cap < self.a_lat:
            self.brake_cap = self.a_lat
        self.prev_sig: Optional[Tuple[Any, Any, Tuple[Any, ...]]] = None   # 직전 프레임 센서 (멈춤 감지용)
        self.stale_now = False
        self.stale_frames = 0
        self.launch_on = False                                   # 출발 모드 중인지 (로그 lch)
        self.wall_prev: Optional[float] = None
        self.wall_dt = c.dt
        self.auto_sign = self.mem_auto_sign
        self.sign_flips = 0
        self.road_steady = True
        self.last_grow = 0.0
        self.state = self.DRIVE
        self.state_t = 0.0
        self.stuck_t = 0.0
        self.wrong_t = 0.0
        self.fwd_t = 0.0
        self.uturn_dir = 1.0
        self.calm_t = 0.0
        self.factor = c.factor_plan_a
        self.plan_mode = "A"
        self.t_list: List[float] = []
        self.lap_bin_t: Dict[int, float] = {}
        self.lap_clean = True
        self.s_key = 0.0
        self.prev_s_key: Optional[float] = None
        self.s_hist: List[Tuple[float, float]] = []      # (출발 뒤 시간, 트랙 위치) 랩 경계 시각 계산용
        # 기록
        self.laps: List[Dict[str, Any]] = []
        self.crashes = 0
        self.uturns = 0
        self.slips = 0
        self.lap_crashes = 0
        self.corner_log: List[List[float]] = []
        self._corner: Optional[List[float]] = None
        self.debug: Dict[str, Any] = {}
        self.logger = FrameLogger(c.log_path) if c.log_path else None
        self.last_col_t = -9.0
        self.last_save = 0.0

    # ---------------- 메모리 ----------------
    @staticmethod
    def _read_json(p: Optional[str]) -> Optional[Dict[str, Any]]:
        if not p or not os.path.exists(p):
            return None
        try:
            with open(p, encoding="utf-8") as f:
                m = json.load(f)
            return m if isinstance(m, dict) else None
        except Exception:
            return None

    def load_memory(self) -> None:
        """학습값 불러오기.
        - 같은 맵 파일(memory_path)이 있으면: 차 특성 + 그 맵 기록(랩 길이·고스트·구간 그립·숨은 장애물) 모두 사용
        - 없으면 공용 파일(memory_shared_path) → 코드 안 EMBEDDED_MEMORY 순서로 '차 특성만' 사용
          (다른 맵의 랩 길이·고스트를 쓰면 랩 계산과 전략이 틀어지므로 맵 기록은 버림)"""
        m = self._read_json(self.cfg.memory_path)
        same_map = m is not None
        if m is None:
            m = self._read_json(self.cfg.memory_shared_path)
        if m is None and EMBEDDED_MEMORY:
            m = EMBEDDED_MEMORY
        if not m:
            return
        self.memory_loaded = True
        self.a_lat = m.get("a_lat", self.a_lat)
        self.a_brake = m.get("a_brake", self.a_brake)
        if m.get("decel"):
            self.decel.from_dict(m["decel"])
        self.a_drive = m.get("a_drive", self.a_drive)
        self.drag = m.get("drag", self.drag)
        sg = m.get("steer")
        if sg and "Sxx" in sg:
            self.steer_gain.from_dict(sg)
        self.mem_auto_sign = m.get("auto_sign", 1.0)
        self.gap_dv = float(m.get("gap_dv", 0.0))
        if m.get("lag_best") is not None:
            self.mem_lag_best = int(m["lag_best"])          # 학습한 조향 지연 후보 번호 (차 특성)
        if m.get("brake_cap"):
            self.brake_cap = float(m["brake_cap"])
        # 예전 코드가 부풀려 저장한 값(2026-11-25: 옆 그립 22, 브레이크 25)을 그대로 믿지 않음
        self.a_lat = min(self.a_lat, self.cfg.a_lat_max)
        self.a_brake = min(self.a_brake, self.cfg.a_brake_max)
        if getattr(self, "brake_cap", None):
            self.brake_cap = min(self.brake_cap, self.cfg.a_brake_max)
        if not same_map:
            return
        self.lap_len = m.get("lap_len")
        if m.get("ghost"):
            self.ghost = {int(k): float(v) for k, v in m["ghost"].items()}
        self.best_lap = m.get("best_lap")
        if m.get("grip"):
            self.grip.from_dict(m["grip"])

    def memory_dict(self) -> Dict[str, Any]:
        return {
            "a_lat": round(self.a_lat, 4), "a_brake": round(self.a_brake, 4),
            "a_drive": round(self.a_drive, 4), "drag": round(self.drag, 6),
            "lap_len": self.lap_len, "best_lap": self.best_lap,
            "ghost": {str(k): round(v, 3) for k, v in self.ghost.items()} if self.ghost else None,
            "grip": self.grip.to_dict(),
            "steer": self.steer_gain.to_dict(), "decel": self.decel.to_dict(), "auto_sign": self.auto_sign,
            "gap_dv": round(self.gap_dv, 3), "brake_cap": round(self.brake_cap, 3), "lag_best": self.lag_best,
        }

    def save_memory(self, path: Optional[str] = None) -> None:
        p = path or self.cfg.memory_path
        if not p:
            return
        d = self.memory_dict()
        targets = [p]
        if path is None and self.cfg.memory_shared_path and self.cfg.memory_shared_path != p:
            targets.append(self.cfg.memory_shared_path)
        for q in targets:
            try:
                with open(q, "w", encoding="utf-8") as f:
                    json.dump(d, f, ensure_ascii=False)
            except Exception as e:
                print("[MyCar] memory save failed:", e)

    # ---------------- 보조 ----------------
    def _s_ahead(self, d: float) -> float:
        s = self.s_key + d
        return s % self.lap_len if self.lap_len else s

    def _sdist(self, a: float, b: float) -> float:
        d = abs(a - b)
        if self.lap_len:
            d = min(d, self.lap_len - d)
        return d

    def _set_lap_len(self, lap_len: float) -> None:
        """랩 길이를 알아낸 순간: 지나간 1랩을 소급해서 마감하고, 이후는 한 바퀴 단위로 접음."""
        if self.lap_len is not None:
            return
        self.lap_len = lap_len
        self.grip.set_lap(lap_len)
        t_cross = None
        for i in range(1, len(self.s_hist)):
            (t0, s0), (t1, s1) = self.s_hist[i - 1], self.s_hist[i]
            if s0 < lap_len <= s1:
                t_cross = t0 + (t1 - t0) * (lap_len - s0) / max(s1 - s0, 1e-6)
                break
        if t_cross is None or self.lap > 0:
            return
        nb = int(round(lap_len / self.cfg.bin_len))
        cur = {b - nb: t - t_cross for b, t in self.lap_bin_t.items() if b >= nb}
        self.lap_bin_t = {b: t for b, t in self.lap_bin_t.items() if b < nb}
        now_lap_t = self.t_move - t_cross
        self._on_lap_end(lap_time=t_cross)
        self.lap_bin_t = cur
        self.lap_t = now_lap_t
        self.prev_s_key = None

    def _on_lap_end(self, lap_time: Optional[float] = None) -> None:
        c = self.cfg
        lap_time = self.lap_t if lap_time is None else lap_time
        rec = {"lap": self.lap + 1, "time": round(lap_time, 2), "crashes": self.lap_crashes,
               "clean": self.lap_clean, "a_lat": round(self.a_lat, 2), "a_brake": round(self.a_brake, 2),
               "decel_A": round(self.decel.A, 2), "decel_B": round(self.decel.B, 5)}
        self.laps.append(rec)
        if self.lap_len:
            expected = self.lap_len / c.bin_len
        else:
            expected = (max(self.lap_bin_t) + 1) if self.lap_bin_t else 1
        if self.lap_clean and len(self.lap_bin_t) >= 0.9 * expected:
            if self.best_lap is None or lap_time < self.best_lap:
                self.best_lap = lap_time
                self.ghost = dict(self.lap_bin_t)
        if c.practice_mode:
            self.grip.lap_end()
        if c.verbose:
            print("[MyCar] lap {} {:.2f}s crash {} a_lat {:.2f} a_brake {:.2f}".format(
                rec["lap"], lap_time, self.lap_crashes, self.a_lat, self.a_brake))
        self.lap += 1
        self.save_memory()
        self.lap_t = 0.0
        self.lap_bin_t = {}
        self.lap_clean = True
        self.lap_crashes = 0
        self.plan_mode = "A"

    # ---------------- 매 프레임 ----------------
    def step(self, raw: Any) -> Tuple[float, float, float]:
        c = self.cfg
        dt = c.dt
        now = time.monotonic()
        if c.dt_from_clock and self.wall_prev is not None:
            self.wall_dt += 0.2 * (clamp(now - self.wall_prev, 0.02, 0.5) - self.wall_dt)
            dt = self.wall_dt
        self.wall_prev = now
        fr = self.adapter.parse(raw, dt, self.prev_throttle, self.half)
        self.t += dt
        # 시뮬레이터가 멈춘 프레임: 움직이는 중인데 속도·중앙 거리·경유점 거리가 직전과 똑같음
        sig = (_get(raw, "speed", None), _get(raw, "to_middle", None),
               tuple((_get(raw, "distance_to_way_points", None) or [])[:3]))
        self.stale_now = self.prev_sig is not None and sig == self.prev_sig and abs(fr.v) > 1.0
        self.prev_sig = sig

        # --- 출발 신호 전: 가속 페달만 밟고 대기 (학습·복구·계획 모두 쉼) ---
        if not self.started:
            if abs(fr.v) > 1.5:
                self.started = True
            else:
                self.prev = fr
                self.prev_steer, self.prev_throttle, self.prev_brake = 0.0, 1.0, 0.0
                self._log(fr, 0.0, 1.0, 0.0)
                return self._emit(0.0, 1.0, 0.0)

        # --- 시뮬레이터가 멈춘 동안: 마지막 명령을 그대로 내고 학습·조향 적분·랩 시간은 멈춤 ---
        #  2026-11-25 Map 10: 1.1초씩 2번 멈춤. 그동안 '브레이크를 밟았는데 안 줄었다'로 학습해 a_brake 9.29→7.75,
        #  조향 적분이 쌓였다가 풀린 뒤 차가 흔들림. 학습 창(hist)도 비워서 멈춘 프레임이 섞이지 않게 함
        if self.stale_now:
            self.stale_frames += 1
            self.hist = []
            self._log(fr, self.prev_steer, self.prev_throttle, self.prev_brake)
            return self._emit(self.prev_steer, self.prev_throttle, self.prev_brake)

        self.t_move += dt
        self.lap_t += dt
        self.travel += fr.v * dt

        # --- 출발 모드 (2026-11-26 Map 61·70·71·배틀 실측으로 넣음) ---
        #  출발 지점 도로 정보가 엉터리면(첫 경유점 전, 다음 구간이 150° 꺾였다고 나옴) 계획이 그 값을 믿고
        #  [+9.0, −3.6, +1.1] 처럼 크게 꺾어 조향 +0.38 → −0.72 → +0.66 으로 휘청이고, 배틀에서는 상대 차에 붙어 벽에 박힌 뒤
        #  출발 지점을 못 벗어남(31~101번 충돌). 첫 경유점(약 11 m)까지는 출발선에 정렬된 그대로 조향 0·풀스로틀로 곧게 감
        #  (알베르토 출발 위빙은 그대로 둠. 엉터리 값으로는 아무것도 배우지 않고, 끝나면 그동안의 측정·계획을 비움)
        if c.launch_mode and fr.launch_glitch and self.t_move < c.launch_max_t:
            self.launch_on = True
            steer = self._sysid_weave(fr)
            self.prev = fr
            self.prev_steer, self.prev_throttle, self.prev_brake = steer, 1.0, 0.0
            self._log(fr, steer, 1.0, 0.0)
            return self._emit(steer, 1.0, 0.0)
        if self.launch_on:
            self.launch_on = False
            self.f_v.reset(fr.v)
            self.f_psi.reset(fr.psi)
            self.f_n.reset(fr.n)
            self.f_course.x = None
            self.kappa_meas = 0.0
            self.kdes_lagged = 0.0
            self.integ = 0.0
            self.a_cmd_f = 0.0
            self.acc_sent = []
            self.kdes_sent = []
            self.hist = []
            self.planner.prev_abs = []
            self.planner.prev_dp_abs = []
            self.planner.free_abs = []
        geo = RoadGeometry(fr.knot_d, fr.knot_th)
        if fr.teleport:
            self.f_psi.reset(fr.psi)
            self.f_n.reset(fr.n)
            self.integ = 0.0
            self.a_cmd_f = 0.0
            self.acc_sent = []
            self.kdes_sent = []
            self.gap_track = None
            self.brk_v0 = None
            self.planner.prev_abs = []
            self.planner.free_abs = []
            self.hist = []

        # --- 트랙 위치·랩 ---
        if fr.lap_len_found and self.lap_len is None:
            self._set_lap_len(fr.lap_len_found)
        s_key = fr.s % self.lap_len if self.lap_len else fr.s
        if (self.lap_len and self.prev_s_key is not None and not fr.teleport
                and self.prev_s_key > self.lap_len - 80.0 and s_key < 80.0):
            self._on_lap_end()
        self.s_key = s_key
        self.prev_s_key = s_key
        if self.lap_len is None:
            self.s_hist.append((self.t_move, fr.s))
            if len(self.s_hist) > 4000:
                self.s_hist = self.s_hist[-4000:]
        gb = int(s_key // c.bin_len)
        if gb not in self.lap_bin_t:
            self.lap_bin_t[gb] = self.lap_t
        # 학습값은 20초마다, 랩이 끝날 때, 완주할 때 저장 (여러 바퀴 경기는 API 진행률이 100에 안 닿을 수 있음)
        if self.cfg.memory_path and self.t_move - self.last_save > 20.0:
            self.save_memory()
            self.last_save = self.t_move
        if fr.progress_api is not None and fr.progress_api >= 99.9 and not self.finished:
            self.finished = True
            if self.lap_t > 5.0:
                self._on_lap_end()
            self.save_memory()
            if self.logger:
                self.logger.flush()

        # (2026-11-28 사용자 지시로 삭제) 부딪힌 자리를 '보이지 않는 장애물'로 기억해 다음 바퀴에 피하던 기능.
        #  장애물 위치를 기억해 쓰는 것은 하드코딩과 같음 → 장애물은 그 순간 센서에 보이는 것만으로 판단
        # 충돌 직후 비켜 가기: 방금 막힌 자리는 지나갈 때까지만 장애물로 둠 (아래 _recovery 참고)
        if fr.teleport:
            self.bumps = []
        self.bumps = [b for b in self.bumps if self.t - b[2] < c.bump_hold_t and b[0] - fr.s > -5.0]
        self.bump_now = []                     # 이번 프레임에 넣은 비켜 가기 표시 (위치를 모르므로 탈출 조향에는 안 씀)
        for sb, nb, _ in self.bumps:
            d = sb - fr.s
            if -5.0 < d < 200.0:
                fr.obstacles.append((d, nb))
                self.bump_now.append((d, nb))
        if fr.collided:
            self.last_col_t = self.t

        # --- 측정: 잡음을 걸러 낸 속도·방향·위치와 그 변화율 ---
        v_f, a_long = self.f_v.update(fr.v, dt)
        psi_f, psi_rate = self.f_psi.update(fr.psi, dt)
        n_f, _ = self.f_n.update(fr.n, dt)
        fr.v, fr.psi, fr.n = v_f, psi_f, n_f
        self.psi_rate = psi_rate
        kr0 = fr.kr0
        self.road_steady = abs(kr0 - fr.kr_next) < 0.15 * abs(kr0) + 0.0008
        # 절대 진행 방향 변화율로 잰 곡률 (2026-11-30 Map 61 결승 직전 급커브): 아래 식은 '기준선 대비 방향 변화율 + 기준선 곡률'이라
        #  커브 안쪽을 자를 때 기준선 위치가 한 프레임에 10 m 튀면 기준선 방향이 약 30° 한 번에 바뀌어 측정 곡률이 −0.22 처럼 엉터리
        #  → 조향 적분이 +0.5 (상한) 까지 쌓여 다음 커브에서 조향이 반만 나감 (목표 −0.08 인데 조향 −0.05 ~ −0.4), 출구 장애물 충돌.
        #  moving_angle(지금 경유점 구간 기준) + 지나온 구간 꺾임 누적은 기준선과 무관하게 이어짐. 한 프레임 0.35 rad 넘게 바뀌면
        #  (후진 전환·경유점 판정 어긋남·출발 엉터리 각도) 끊긴 것으로 보고 다시 잡음
        kmc_ok = False
        if fr.v > 3.0 and fr.moving_forward and not fr.teleport and self.f_course.x is not None \
                and abs(fr.course - (self.f_course.x + self.f_course.r * dt)) < 0.35:
            _, c_rate = self.f_course.update(fr.course, dt)
            self.kmc = c_rate / fr.v
            kmc_ok = True
        else:
            self.f_course.reset(fr.course)
        if fr.v > 3.0:
            denom = 1.0 - fr.n * kr0
            denom = denom if abs(denom) > 0.3 else 0.3
            km = psi_rate / fr.v + kr0 * math.cos(fr.psi) / denom
            if c.kmeas_course and kmc_ok:
                km = self.kmc
            self.kappa_meas += (1.0 - math.exp(-dt / 0.05)) * (km - self.kappa_meas)
        else:
            a_long = 0.0
        a_lat_meas = fr.v * fr.v * abs(self.kappa_meas)
        a_tot = math.hypot(a_lat_meas, a_long)

        # --- 학습 ---
        if c.learn_grip and c.use_verstappen:
            self._learn(fr, a_long, a_lat_meas, a_tot)
        else:
            # 실험 스위치: 그립 학습 멈춤(learn_grip) / 베르스타펜 끔(제동 학습 멈춤). 조향·가속 학습은 그대로
            dm = self.decel
            keep = (self.a_lat, self.a_brake, self.brake_cap,
                    {"sxx": [list(r) for r in dm.sxx], "sxy": list(dm.sxy), "A": dm.A, "B": dm.B, "n": dm.n})
            self._learn(fr, a_long, a_lat_meas, a_tot)
            if not c.learn_grip:
                self.a_lat = keep[0]
            self.a_brake, self.brake_cap = keep[1], keep[2]
            self.decel.from_dict(keep[3])

        # --- 복구 상태 기계 ---
        out = self._recovery(fr, dt)
        if out is not None:
            self.acc_sent = []                       # 복구 중 명령은 지연 예측에 쓰지 않음
            self.kdes_sent = []
            self.last_recover_t = self.t
            self.gap_track = None
            self.brk_v0 = None
            self.prev = fr
            self.prev_steer, self.prev_throttle, self.prev_brake = out
            self._log(fr, *out)
            return self._emit(*out)

        # --- 전략: 속도 배율 ---
        self._strategy(fr, dt)

        # --- 계획 ---
        # 장애물 없는 길 모드 일반화 (2026-11-29): Map 10 에서 늘 약 3.5초 빠른 묶음(약한 제동 없애기·평활화·끝 여유)이
        #  장애물 있는 31 에서는 회피 사고를 늘림 (오늘 기준 31 은 4번 충돌 0, 손댄 설정은 거의 모두 0.67~2/주행)
        #  → 이번 주행에서 장애물·다른 차를 한 번도 못 봤을 때만 clear_over 의 Config 값을 쓰고, 센서에 한 번이라도 보이면
        #    원래 값으로 되돌림 (장애물 위치는 기억하지 않음. '본 적 있는지'만)
        if fr.obstacles or fr.opponents:
            self.traffic_seen = True
        if c.clear_over:
            if not self.traffic_seen and self._clear_saved is None:
                self._clear_saved = {k: getattr(c, k) for k in c.clear_over if hasattr(c, k)}
                for k in self._clear_saved:
                    setattr(c, k, c.clear_over[k])
            elif self.traffic_seen and self._clear_saved:
                for k, v in self._clear_saved.items():
                    setattr(c, k, v)
                self._clear_saved = {}
        self.steer_gain.interp = c.gain_interp     # 조향 반응 보간도 장애물 없는 길 모드에서 바꿀 수 있게 (생성 때 값 고정 → 매 프레임 설정 따름)
        if len(self.t_list) != c.plan_stations + 1:
            self.t_list = [k * c.plan_ds / max(fr.v, 5.0) for k in range(c.plan_stations + 1)]
        anchor_ok = fr.moving_forward and not fr.teleport and self.t - self.last_recover_t > 1.5
        plan = self.planner.plan(fr, geo, self.travel, self.t_list, anchor_ok)
        N = int(c.profile_length / c.plan_ds) + 1
        # 장애물 없는 길 모드 (2026-11-28): 장애물이 있는 맵에서는 진입 속도를 올리는 변경마다 회피 사고(조향 지연 0.5초 + 회전 관성)가
        #  늘었고, 장애물 없는 Map 10 에서는 그립 배율 1.6 이 매번 약 3.5초 빠름 → 이번 주행에서 장애물·다른 차를 한 번도 못 봤으면
        #  grip_scale_clear 를 씀 (센서로만 판단, 맵 번호 안 씀). 한 번이라도 보면 그 뒤로는 grip_scale
        if fr.obstacles or fr.opponents:
            self.traffic_seen = True
        g_base = c.grip_scale_clear if (c.grip_scale_clear is not None and not self.traffic_seen) else c.grip_scale
        gs = [g_base] * N
        gs_v = [g_base] * N                       # 속도 계획용 (near_pre_speed_only 일 때만 gs 와 다름)
        if c.grip_scale_near is not None:
            near_items = [(o[0], o[1], True) for o in fr.obstacles] + [(o[0], o[1], False) for o in fr.opponents]
            for d, m_o, is_obs in near_items:
                if d + c.grip_near_post < 0.0:
                    continue
                if d > c.grip_near_range:
                    # 센서 범위 끝(약 130 m)의 장애물은 보였다 안 보였다 해서 구간이 켜졌다 꺼졌다 → 한계 속도가 흔들려
                    #  고속에서 브레이크가 튐 (2026-11-28 Map 31). 안정적으로 보이는 거리 안의 장애물만 씀 (기억은 쓰지 않음)
                    continue
                # 속도에 비례한 근처 구간 (2026-12-01 Map 31 s≈1880~1960): 176 km/h 에서 40 m 는 0.8초라, 그 앞 차선 변경은 그립 1.3 배로 계획됨
                #  → 장애물 쪽으로 차선을 바꾸며 넘침. grip_near_pre_t 면 차 속도 × 그 시간까지 근처 그립(보수적)으로 계획
                pre = c.grip_near_pre
                if c.grip_near_pre_t > 0.0:
                    pre = max(pre, fr.v * c.grip_near_pre_t)
                k0 = max(0, int((d - pre) / c.plan_ds))
                # (2026-12-01) 늘린 구간을 조향 곡률 상한(gs0)에도 쓰면 조향 지연 차가 덜 꺾어 밀림 (견고성 독일 벌점 87)
                #  → near_pre_speed_only 면 조향 쪽은 원래 구간(grip_near_pre) 만
                k0_s = max(0, int((d - c.grip_near_pre) / c.plan_ds)) if c.near_pre_speed_only else k0
                k1 = min(N - 1, int((d + c.grip_near_post) / c.plan_ds) + 1)
                # 속도에 따른 근처 그립 (2026-11-30): 근처 그립 1.15 는 61 (약 100 km/h 로 장애물 통과) 에서 −8초인데
                #  31 (119~164 km/h 로 통과) 에서는 사고가 늘었음 → 차 속도가 near_v_lo 이하면 grip_scale_near_lo,
                #  near_v_hi 이상이면 grip_scale_near, 사이는 섞음 (grip_scale_near_lo 가 None 이면 예전)
                g_near = c.grip_scale_near
                if c.grip_scale_near_lo is not None:
                    w_v = clamp((fr.v - c.near_v_lo) / max(c.near_v_hi - c.near_v_lo, 1e-3), 0.0, 1.0)
                    g_near = c.grip_scale_near_lo + (c.grip_scale_near - c.grip_scale_near_lo) * w_v
                # 넉넉히 비켜 가는 장애물 (2026-12-02): 근처 그립 1.15 는 31·61 을 4~5초 줄였지만 사고가 장애물이 좁게 붙거나 커브와 겹치는 자리
                #  (61 s≈1948·5520·5623·5720·5817) 에서 늘어남 → 계획선이 그 장애물 옆 위치에서 near_wide_clear m 넘게 떨어져 지나면
                #  grip_scale_near_wide, 아니면 grip_scale_near. 겹치는 구간은 작은 값 (그 순간 보이는 장애물과 지금 계획선만 씀)
                if c.grip_scale_near_wide is not None and is_obs:
                    clear_m = abs(lerp_list(plan.d, plan.n, clamp(d, 0.0, plan.d[-1])) - m_o)
                    if clear_m > c.near_wide_clear:
                        g_near = c.grip_scale_near_wide
                    for k in range(k0, k1 + 1):
                        gs_v[k] = g_near if gs_v[k] == g_base else min(gs_v[k], g_near)
                    for k in range(k0_s, k1 + 1):
                        gs[k] = g_near if gs[k] == g_base else min(gs[k], g_near)
                    continue
                for k in range(k0, k1 + 1):
                    gs_v[k] = g_near
                for k in range(k0_s, k1 + 1):
                    gs[k] = g_near
        if c.near_tight_k > 0.0:
            # 급커브 안 장애물 근처 그립 (2026-12-02 Map 61 결승 직전 급커브): 근처 그립을 1.10 으로 올리면 출구 장애물의 근처 구간이
            #  급커브 둘째 회전까지 덮여 빨리 들어가고 출구에서 후진 (4번 중 2번) → 도로 곡률이 near_tight_k 넘는 지점은 1.0 위로 안 올림
            for k in range(N):
                if gs_v[k] > 1.0 and gs_v[k] < g_base:
                    if abs(geo.curvature(max(0.0, k * c.plan_ds - c.plan_ds / 2), k * c.plan_ds + c.plan_ds / 2)) > c.near_tight_k:
                        gs_v[k] = 1.0
                        if k < len(gs):
                            gs[k] = min(gs[k], 1.0)
        self.gs0 = gs[0]
        mu = [self.a_lat * self.grip.get(self._s_ahead(k * c.plan_ds)) * self.factor * gs_v[k] for k in range(N)]
        vcap = c.max_speed_kmh / 3.6
        # 제동 방향 그립 (타원 마찰원): 실측 제동+옆 가속 합이 약 13~14 로 옆 그립(약 11)보다 큼 (2026-11-25 Map 10).
        #  계획은 실제로 낸 최대 제동(brake_cap)보다 3%만 더 씀 → 낼 수 있으면 다음에 조금 더, 포화되면 그 값에 멈춤
        ax_ratio = 1.0
        if c.brake_ellipse and c.use_verstappen:
            bc_p = self.brake_cap
            if c.bcap_plan_floor:
                # (2026-12-01) 학습값에 하한을 걸면(bcap_floor) 장애물이 보인 뒤에도 높은 값이 남아 61 결승 직전 늦은 제동·출구 사고 (4번 중 3번)
                #  → 계획에 쓰는 값에만 걸어, 장애물 없는 길 모드가 끝나면 바로 학습값으로
                bc_p = max(bc_p, self.a_lat)
            ax_plan = min(bc_p * c.brake_cap_margin, self.a_brake)
            ax_ratio = clamp(ax_plan / max(self.a_lat, 1.0), 1.0, 1.5)
        # 장애물 앞 부드러운 감속 (2026-11-28 Map 31): 속도 계획은 '가장 늦게·가장 세게' 제동이라 장애물 앞 감속이 회피 동작 한가운데의
        #  최대 제동으로 몰리고, 그때 꺾으면 미끄러져 사고. 장애물 앞 obs_brake_pre m ~ 뒤 grip_near_post m 는 계획 감속을
        #  obs_brake_scale 배로 → 더 일찍·약하게 감속해 회피 중 조향에 쓸 그립을 남김 (그 순간 센서에 보이는 장애물만 씀)
        bsc = None
        if c.obs_brake_scale < 1.0:
            bsc = [1.0] * N
            for d in [o[0] for o in fr.obstacles] + [o[0] for o in fr.opponents]:
                if d + c.grip_near_post < 0.0:
                    continue
                k0 = max(0, int((d - c.obs_brake_pre) / c.plan_ds))
                k1 = min(N - 1, int((d + c.grip_near_post) / c.plan_ds) + 1)
                for k in range(k0, k1 + 1):
                    bsc[k] = c.obs_brake_scale
        kskip = 0.0
        if (c.kappa_skip > 0.0 and fr.moving_forward and abs(fr.psi) < c.kappa_skip_psi * DEG and fr.v > 15.0
                and self.t - self.last_recover_t > 1.5 and not fr.collided):
            kskip = c.kappa_skip
        yaw_lock = c.steer_lock_frac * self.steer_gain.c_yaw if c.steer_lock_frac > 0.0 else 0.0
        prof = self.speed_planner.build(plan, geo, fr.v, mu, self.a_brake, self.decel, self.a_drive, self.drag, vcap,
                                        ax_ratio, bsc, kskip, yaw_lock)
        self.t_list = prof.t[: c.plan_stations + 1]
        self.last_plan, self.last_prof, self.last_geo, self.last_mu = plan, prof, geo, mu

        # --- 조향: 순수 추종 + 곡률 서보 ---
        v = max(fr.v, 0.0)
        # 지연 보상: moving_angle 은 반 프레임 늦은 값이고, 이번 명령은 다음 0.1초 동안 적용됨
        #  → 명령이 실제로 듣는 시점(약 τ초 뒤)의 내 위치·방향을 예측해서 그 자리에서 추종
        # 직선 흔들림 방지 (조향 스미스 예측기): 조향 명령이 실제 곡률로 나타나기까지 약 0.44초 (2026-11-25 Map 10).
        #  예전에는 지금 회전 속도로 0.15초만 내다봐서, 이미 보냈지만 아직 안 돈 조향을 모르고 계속 더 꺾다가 넘어감
        #  → 직선에서 약 1.3초 주기로 좌우 흔들림(조향 ±0.15~0.29), 빠를수록 커짐.
        #  이제 최근 steer_smith 초 동안 보낸 목표 곡률만큼 '앞으로 더 돌 것'으로 보고 그 자세에서 목표점을 잡음.
        #  (측정 곡률을 쓰면 잡음이 커지고, 예측 시간만 늘리면 더 흔들려서 이 방식을 고름)
        #  다른 차가 가까우면 끔 (같은 AI끼리 배틀에서 서로 늦게 비켜 부딪힘: 가짜 차 시험)
        #  장애물 근처에서는 끄지 않음 (2026-11-25 Map 61·161 실측으로 고침): 예전에는 장애물이 80 m·옆 6 m 안이면 꺼서
        #  피하는 순간마다 보상이 사라지고, 경계에서 켜졌다 꺼졌다 하며 조향이 튐(+0.08 → −0.28) → 0.5초 늦게 장애물 쪽으로 휘어
        #  부딪힘(Map 61 t122·t241, Map 161 t49.7). 장애물 근처 진행 방향 8° 넘는 비율 25~30% (장애물 없는 직선 4~6%)
        #  조향이 빠른 차는 학습 지연이 짧아 창이 0 이라 영향 없음
        #  비정상 자세(역주행, 46° 넘게 틀어짐, 복구 직후, 도로 끝 근처)에서도 끔
        normal_pose = (fr.moving_forward and abs(fr.psi) < 0.8 and self.t - self.last_recover_t > 1.5
                       and abs(fr.n) < fr.half - 1.0)            # 도로 끝 근처·바깥이면 예전처럼 빨리 돌아옴
        clear_road = not any(-10.0 < d < 60.0 for d, _, _ in fr.opponents)
        # 창 길이 = 학습한 조향 지연(측정 지연 포함) − 0.2초, 최대 steer_smith.
        #  조향이 빠른 차는 학습 지연이 짧아 창이 거의 0 → 예전과 같음 (빠른 차에 쓰면 코너에서 덜 꺾어 느려짐: 가짜 차 시험)
        #  실제 차는 0.5초(후보 최대)로 학습됨 → 창 0.3초
        #  (2026-11-29) 실제 차는 늘 후보 최대 0.5초로 학습됨 → 실제 지연은 0.5초 이상일 수 있는데 창은 0.3초 → 고속 옆 이동에서 약 1.5 m 넘침
        #  → 빼는 몫을 smith_offset 으로 (기본 0.2 = 예전)
        win = clamp(self.lag_taus[self.lag_best] - c.smith_offset, 0.0, c.steer_smith)
        # 예전 방식 예측 (0.15초, 지금 회전 속도 유지)
        tau = 0.5 * dt + 0.5 * dt + 0.05
        psi_p = fr.psi + psi_rate * tau
        d0 = v * tau * math.cos(fr.psi)
        n_p = fr.n + v * tau * math.sin(fr.psi + 0.5 * psi_rate * tau)
        # 켜고 끌 때 자세 예측이 갑자기 바뀌지 않게 섞는 비율을 천천히 바꿈 (켤 때 0.5초, 끌 때 0.3초)
        w_tgt = 1.0 if (win >= 0.95 * dt and normal_pose and clear_road) else 0.0   # 창에 명령이 한 프레임 이상 들어갈 때만
        rate = dt / 0.5 if w_tgt > self.smith_w else dt / 0.3
        self.smith_w = clamp(self.smith_w + clamp(w_tgt - self.smith_w, -rate, rate), 0.0, 1.0)
        if self.smith_w > 0.0:
            t2 = 0.5 * dt                                      # moving_angle 은 반 프레임 늦은 값
            psi_s = fr.psi + psi_rate * t2
            d_s = v * t2 * math.cos(fr.psi)
            n_s = fr.n + v * t2 * math.sin(fr.psi + 0.5 * psi_rate * t2)
            for (ts, kd, hh) in self.kdes_sent:
                if ts > self.t - win - 1e-6:
                    kr = geo.curvature(d_s, d_s + max(v * hh, 0.1))
                    psi_s += v * (kd - kr) * hh
                    n_s += v * hh * math.sin(psi_s)
                    d_s += v * hh * math.cos(psi_s)
            w = self.smith_w
            psi_p = (1.0 - w) * psi_p + w * psi_s
            n_p = (1.0 - w) * n_p + w * n_s
            d0 = (1.0 - w) * d0 + w * d_s
        cx0, cy0 = geo.path_point(d0, n_p)
        head = geo.heading(d0) + psi_p
        Ld_n = clamp(c.ld_gain * v + 5.0, 6.0, c.ld_max)
        if c.ld_hi > 0.0 and v > c.ld_hi_v:
            # 고속 목표점 (2026-11-30 Map 31 s≈1900~1960): 160 km/h 에서 목표점 20 m = 0.43초 거리로 조향 지연 0.5초보다 짧아
            #  차의 진행 방향이 계획 기울기의 약 2배까지 넘침 (계획 −4° 에 차 −7 ~ −10°) → 끝선 밖 3 m. 저속(급한 길)은 그대로 두고
            #  ld_hi_v 넘는 속도에서만 늘림 (전체를 늘린 사이클 70 ld_gain 0.45 는 61 급한 길에서 코너를 잘라 나빠짐)
            Ld_n = min(Ld_n + c.ld_hi * (v - c.ld_hi_v), c.ld_max + c.ld_hi * (v - c.ld_hi_v))
        # 직선 모드 (작대기처럼 1자로, 2026-11-25 Map 161 실측으로 넣음): 계획이 1자로 고정된 뒤에도 차가 그 선을 중심으로
        #  약 2.4초 주기로 흔들림 (150 km/h ±0.35 m, 185 km/h ±0.9 m·±3°, 조향 ±0.17 → 직선에서 옆 가속 약 11 m/s²).
        #  목표점 거리 32 m 는 50 m/s 에서 '선으로 되돌아오는 주기'가 약 2.8초라 조향 지연 0.5초에 여유가 거의 없음.
        #  → 장애물·다른 차가 없고, 앞 경로가 곧고(계획 곡률 반경 667 m 넘음, 60 m 넘게), 차가 계획 선 가까이(옆 1 m, 방향 3°)면
        #    목표점을 straight_look_t 초 앞(최대 straight_ld_max m, 곧은 거리의 0.9배까지)으로 늘림 → 0.5 m 벗어나도 조향 0.002 수준.
        #    코너가 가까워지면 곧은 거리에 맞춰 줄어들고, 장애물·다른 차가 보이면 0.3초 안에 원래대로
        #  S2 (2026-11-25 Map 161 실측으로 고침): 빠른 직선의 23%에서만 켜졌음
        #   ① 계획 곡률 문턱 0.0015 가 계획 안의 0.3 m 정도 작은 옆 조정에도 걸림 (631프레임 중 241) → 0.003 (반경 333 m)
        #   ② 켜는 조건(방향 3°)을 흔들림 자체가 넘어서 못 켜짐 (145프레임) → 켤 때 4.5°, 켜진 뒤에는 6° 넘어야 끔
        #   (도로 곡률로 판단하는 방식은 코너 앞 자리 잡기를 못 따라가 조향 지연 가짜 차에서 충돌·조향 이득 학습이 무너져 고르지 않음)
        Ld_t = Ld_n
        on = False
        if c.straight_mode and normal_pose and v > 22.0:
            busy = (any(-5.0 < d < 150.0 for d, _ in fr.obstacles)
                    or any(-10.0 < d < 150.0 for d, _, _ in fr.opponents))
            if not busy:
                L_free = plan.d[-1]
                for dk, kk in zip(plan.d, plan.kappa):
                    if abs(kk) > 0.003:
                        L_free = dk
                        break
                e_n = fr.n - plan.n[0]
                e_psi = fr.psi - math.atan((plan.n[1] - plan.n[0]) / max(plan.d[1] - plan.d[0], 1e-3))
                # (2026-12-02 Map 61 s≈5424) 직선 모드에서 목표점이 18.7 → 40 m 로 늘어 보정이 약해진 사이 적분이 쌓이고, 6° 넘어 꺼지면
                #  짧아진 목표점과 겹쳐 지나치게 꺾어 고속 좌우 진동 → 문턱을 Config 로 (기본 = 예전)
                psi_lim = (c.straight_psi_off if self.straight_on else c.straight_psi_on) * DEG
                on = L_free > 60.0 and abs(e_n) < 1.0 and abs(e_psi) < psi_lim
                if on:
                    Ld_t = max(Ld_n, min(c.straight_look_t * v, c.straight_ld_max, 0.9 * L_free))
        self.straight_on = on
        if self.ld_f is None:
            self.ld_f = Ld_n
        self.ld_f = clamp(Ld_t, self.ld_f - 300.0 * dt, self.ld_f + 40.0 * dt)   # 늘 때는 천천히, 줄 때는 빨리
        Ld = max(self.ld_f, 6.0)
        self.straight_w = clamp((Ld - Ld_n) / 40.0, 0.0, 1.0)
        n_at = lerp_list(plan.d, plan.n, d0 + Ld)
        px, py = geo.path_point(d0 + Ld, n_at)
        dx, dy = px - cx0, py - cy0
        cp, sp = math.cos(head), math.sin(head)
        xc = dx * cp + dy * sp
        yc = -dx * sp + dy * cp
        k_pp = 2.0 * yc / max(xc * xc + yc * yc, 1.0)
        # 곡률 미리보기 (2026-11-30): 조향 지연 0.5초인데 미리보기는 0.15초 앞 → 코너 진입·탈출마다 조향이 늦어 고속 옆 이동에서 넘침.
        #  ff_preview 초 앞의 계획 곡률을 씀 (기본 0.15 = 예전)
        k_ff = lerp_list(plan.d, plan.kappa, min(v * c.ff_preview, plan.d[-1]))
        self.kappa_des = 0.7 * k_pp + 0.3 * k_ff
        # 그립 한계 이상으로 조향하지 않음: 앞바퀴가 미끄러지면 브레이크까지 안 듣게 되므로
        # 장애물 근처 그립 배율(gs0)은 속도 계획용 (2026-11-29 Map 61 s≈1700): 장애물 앞 40 m 에 들어오면 gs0 1.30 → 1.0 이라
        #  160 km/h 에서 조향 곡률 상한이 0.0100 → 0.0077 로 줄어 길이 요구하는 곡률(약 0.01)을 못 꺾고 바깥으로 밀림
        #  (이미 1.30 그립 속도로 와 있는데 조향만 묶임) → klim_base 면 상한에는 기본 그립 배율을 씀
        gs_k = c.grip_scale if c.klim_base else self.gs0
        k_lim = 1.08 * self.a_lat * self.grip.get(self.s_key) * gs_k / max(v * v, 1.0)
        # 다만 상한을 다 풀면(klim_base) 장애물 근처에서 꺾는 양이 커져 넘침 (사이클 51 Map 31 장애물 세 개 줄) →
        #  klim_ff 면 계획 경로 자체 곡률(속도 계획이 이미 감안한 곡률)의 klim_ff 배보다는 상한을 낮추지 않음
        if c.klim_ff > 0.0:
            k_lim = max(k_lim, c.klim_ff * abs(k_ff))
        grip_capped = abs(self.kappa_des) > k_lim
        self.kappa_des = clamp(self.kappa_des, -k_lim, k_lim)
        self.kdes_sent.append((self.t, self.kappa_des, dt))   # 조향 지연 예측용 기록
        if len(self.kdes_sent) > 8:
            self.kdes_sent.pop(0)
        g = self.steer_gain.get(v)
        steer_ff = self.kappa_des / max(g, 1e-3)
        steer_ff += self._sysid_weave(fr)
        sat = abs(steer_ff + self.integ) >= 1.0 or grip_capped
        # 적분은 '지연만큼 늦춘 목표 곡률'과 실제 곡률을 비교 (2026-11-25 고침): 실제 곡률은 약 0.4초 전 명령의 결과라
        #  지금 목표와 비교하면 코너 진입·회피 때마다 지연 차이를 '이득 오차'로 쌓아 다음 조향을 상쇄함
        #  (가짜 차 시험: 목표 −0.017 인데 조향 +0.04 → 도로 밖). 정상 상태의 이득 오차만 고치도록.
        #  단 조향 이득을 아직 덜 배웠을 때(서버 첫 랩: 초기값 0.2, 실제 약 0.06)는 지금 목표와 비교해 모자란 조향을
        #  빨리 채움 (늦춘 목표만 쓰면 가짜 차 basic 에서 코너 진입이 늦어 52.5 → 58.2초, 벌점). 배운 양(조향² 합 0.3)에 따라 섞음
        conf = clamp(self.steer_gain.Sxx / 0.3, 0.0, 1.0)
        k_ref = self.kappa_des + conf * (self.kdes_lagged - self.kappa_des)
        # 타이어 포화 중 적분 멈춤 (2026-12-02 Map 10 1랩 s≈560~610): 140 km/h 코너 출구에서 실제 곡률 +0.013 (옆 가속 약 19.7 m/s² = 계획 그립 한계)
        #  로 차가 계속 돌고 있는데 목표는 이미 반대(−0.01) → 그 차이를 '조향 반응 오차' 로 1.2초 동안 적분해 −0.2 가 쌓임.
        #  다음 방향 전환 때 그 적분이 반대로 밀어 진행 방향 +11 → −26° 넘침 → 도로 밖. 포화 중의 곡률 차이는 이득 오차가 아니므로 적분하지 않음
        integ_hold = False
        if c.integ_sat_frac > 0.0:
            a_cap = self.a_lat * self.grip.get(self.s_key) * gs_k
            integ_hold = abs(self.kappa_meas) * v * v > c.integ_sat_frac * a_cap
        if v > 4.0 and not sat and not integ_hold:
            # 직선 모드에서는 적분도 거의 멈춤 (먼 점을 겨누는 느린 보정과 싸우지 않게)
            # (2026-12-01 Map 10 s≈1911~1965, 61 s≈540: 직선에서 노면이 한쪽으로 미는데 적분이 80% 멈춰 있어 진행 방향 오차가 커진 뒤에야 직선 모드가 꺼짐
            #  → 계획이 차를 따라가고 속도 붕괴·벌점. 멈추는 비율을 straight_integ_cut 으로, 기본 0.8 = 예전)
            self.integ += 1.2 * (1.0 - c.straight_integ_cut * self.straight_w) * (k_ref - self.kappa_meas) / max(g, 1e-3) * dt
        self.integ = clamp(self.integ * (1 - 0.3 * dt), -0.5, 0.5)
        steer = clamp(steer_ff + self.integ, -1.0, 1.0)

        # --- 가감속: 피드포워드 + P ---
        # 베르스타펜 다듬기 (브레이크 지연 보상): 스로틀·브레이크는 약 0.25초 늦게 듣는다 (실측).
        #  보상이 없으면 브레이크를 놓은 뒤에도 0.25초 동안 계속 감속해 코너마다 8~18 km/h 더 느려진다.
        #  → 이미 보냈지만 아직 듣지 않은 명령(최근 speed_lag 초)의 효과를 더해 '명령이 듣는 시점의 속도·위치'를
        #    예측하고, 그 상태로 가감속을 계산한다 (조향의 지연 예측과 같은 생각, 제어 이론의 스미스 예측기).
        tau_v = c.speed_lag
        # 자세가 비정상(역주행, 진행 방향이 46° 넘게 틀어짐, 복구·U턴 직후)이면 지연 보상 없이 예전 방식 그대로
        #  (벽 쪽을 향해 있을 때 브레이크를 일찍 놓으면 위험. 정상 코너링도 30° 가까이 틀어지므로 기준은 넉넉히)
        if not fr.moving_forward or abs(fr.psi) > 0.8 or self.t - self.last_recover_t < 1.5:
            tau_v = 0.0
        inc = sum(a * h for (ts, a, h) in self.acc_sent if ts > self.t - tau_v - 1e-6) if tau_v > 0 else 0.0
        # 장애물·앞차 앞에서 멈추거나 비켜야 할 때는 '브레이크를 덜 밟는 쪽'으로는 예측을 쓰지 않음
        #  (실제 지연이 생각보다 짧으면 덜 밟아서 부딪히게 됨. 일찍 밟는 쪽(inc > 0)은 그대로 씀)
        near_block = (any(0.0 < d < 60.0 and abs(m - fr.n) < 4.0 for d, m in fr.obstacles)
                      or any(0.0 < d < 40.0 for d, _, _ in fr.opponents)
                      or any(b for b, dd in zip(plan.blocked, plan.d) if dd < 80.0))
        if near_block:
            inc = max(inc, 0.0)
        v_c = max(v + inc, 0.0)
        self.v_pred = v_c
        d_c = max(v + 0.5 * inc, 0.0) * tau_v
        d_ref = max(v_c * 0.3, 2.0)
        d_t = min(d_c + d_ref, prof.d[-1])
        v_ref = lerp_list(prof.d, prof.v, d_t)
        # 베르스타펜 학습 (브레이크 뒤 구동 공백): 크게 감속한 뒤 브레이크를 놓으면 약 1초 동안 풀스로틀이어도
        #  구동력이 안 나온다 (2026-11-25 Map 10: 직선에서도 놓은 뒤 0~0.5초 −4.3, 0.5~1초 −1.9 m/s², 자동 변속기로 보임)
        #  → 코너마다 계획보다 평균 12 km/h 더 느려짐. 크게 감속하는 중(감속 시작보다 10 km/h 넘게 느려짐)과
        #    놓은 뒤 1.2초 동안은 목표를 '앞 1.2초 동안 계획한 최저 속도 + 학습값 gap_dv' 로 삼아
        #    (원래 목표보다 높을 때만) 제동 끝 무렵에 그만큼 일찍 놓는다. 제동 구간 한가운데에서는
        #    1.2초 뒤 계획 속도가 훨씬 낮아 올라가지 않음. 그 지점의 옆 그립 한계 속도는 넘지 않음 (코너 정점에서는 안 올림)
        depth = (self.brk_v0 - v) if self.brk_v0 is not None else 0.0
        braking_seq = self.prev_brake > 0.05 or self.t - self.brk_last_t < 1.2
        w_gap = clamp((depth - 2.8) / 2.8, 0.0, 1.0) if (braking_seq and tau_v > 0 and not near_block) else 0.0
        v_ref_gap = v_ref
        gap_capped = False
        if c.gap_comp and w_gap > 0.0 and self.gap_dv > 0.0:
            hz = v * 1.2
            v_min_ahead = min(lerp_list(prof.d, prof.v, min(d_t + hz * q, prof.d[-1])) for q in (0.0, 0.25, 0.5, 0.75, 1.0))
            v_lim_t = lerp_list(prof.d, prof.lim, d_t) if prof.lim else v_ref
            want = v_min_ahead + w_gap * self.gap_dv
            gap_capped = want > v_lim_t                  # 그립 한계에 막혀 다 못 올림
            v_ref_gap = max(v_ref, min(want, v_lim_t))
        a_raw = (v_ref_gap * v_ref_gap - v_c * v_c) / (2 * d_ref) + 1.0 * (v_ref_gap - v_c)
        self.a_cmd_f += c.a_cmd_smooth * (a_raw - self.a_cmd_f)
        if a_raw < self.a_cmd_f - 2.0 or (a_raw < 0.0 < self.a_cmd_f):     # 새 제동 요구는 바로 반영
            self.a_cmd_f = a_raw
        a_cmd = self.a_cmd_f
        drag_a = self.drag * v * v
        if a_cmd >= -drag_a:
            throttle = clamp((a_cmd + drag_a) / max(self.a_drive, 1.0), 0.0, 1.0)
            brake = 0.0
        else:
            throttle = 0.0
            brake = clamp((-a_cmd - drag_a) / max(self.a_brake, 1.0), 0.0, 1.0)
            if 0.0 < brake < c.brake_deadband and v > 15.0 and not (c.deadband_clear_only and self.traffic_seen):
                # 약한 제동 없애기 (2026-11-28 Map 10 실측): 브레이크를 0.2초·0.21 만 밟아도 놓은 뒤 1.5초 동안
                #  132 → 116 km/h (자동 변속기 기어 내림으로 구동이 끊김). 코너에서 풀스로틀이면 옆 가속 8~12 에서도
                #  +0.65 m/s² 인데 부분 스로틀·제동 직후는 −4.3. 1위 팀은 Map 10 에서 브레이크 0번
                #  → 장애물·다른 차가 가깝지 않으면 약한 제동은 밟지 않고 스로틀 유지 (필요하면 곧 센 제동이 한 번 들어감)
                busy_b = (any(-5.0 < d < 100.0 for d, _ in fr.obstacles)
                          or any(-10.0 < d < 100.0 for d, _, _ in fr.opponents))
                # 큰 감속 구간이 다가오면(앞 2초 안 계획 최저 속도가 지금보다 deadband_dv 넘게 낮음) 약한 제동도 그대로 밟음:
                #  감속은 약하게 시작해 세지므로 앞부분을 건너뛰면 헤어핀 앞 제동이 늦어짐 (가짜 차 germany 조향 지연 시험에서 충돌)
                if c.deadband_dv > 0.0:
                    hz2 = max(v * 2.0, 10.0)
                    v_min2 = min(lerp_list(prof.d, prof.v, min(d_c + hz2 * q, prof.d[-1])) for q in (0.0, 0.25, 0.5, 0.75, 1.0))
                    busy_b = busy_b or (v - v_min2 > c.deadband_dv)
                # 이미 계획 속도보다 deadband_over 넘게 빠르면 밟음 (계획보다 빨리 코너에 들어가지 않게)
                busy_b = busy_b or (v_c - v_ref_gap > c.deadband_over)
                if not busy_b:
                    brake = 0.0
                    throttle = c.deadband_throttle
            if c.slide_release and brake > c.slide_brake and v > 15.0 and self.kdes_sent:
                # 제동 중 미끄러짐이면 브레이크를 풂 (2026-11-28 Map 31 실측): 166 km/h 로 장애물 앞 풀브레이크 → 왼쪽으로 꺾는데
                #  차는 2초 넘게 오른쪽으로 계속 돌아(오버스티어) 도로 밖 18 m. 조향 지연만큼 전에 보낸 목표 곡률보다
                #  같은 쪽으로 slide_k 넘게 더 돌고 있으면 제동을 slide_brake 로 줄여 옆 그립을 되찾음
                t_lag = self.t - self.lag_taus[self.lag_best]
                kd_lag = min(self.kdes_sent, key=lambda e: abs(e[0] - t_lag))[1]
                err = self.kappa_meas - kd_lag
                if abs(err) > c.slide_k and err * self.kappa_meas > 0.0:
                    brake = c.slide_brake
            if c.brake_fric and v > c.brake_fric_v and brake > c.brake_fric_min:
                # 꺾으면서 세게 밟지 않기 (2026-11-30 Map 31 s≈1900~1960, Map 10 s≈1901): 175~181 km/h 로 장애물 앞 차선을 바꾸며
                #  풀브레이크 → 오른쪽 조향 +0.3 ~ +0.8 인데 측정 곡률 0 근처 (앞바퀴 포화), 계획보다 3 m 더 밀려 벌점선 밖.
                #  목표 곡률이 쓰는 옆 가속 v²|κ| 가 옆 그립 한계에 가까우면 제동은 마찰원 나머지 √(1 − 비율²) 까지만 (최소 brake_fric_min)
                a_lat_lim = max(self.a_lat * self.grip.get(self.s_key) * self.gs0, 1.0)
                q = min(v * v * abs(self.kappa_des) / a_lat_lim, 1.0)
                brake = min(brake, max(c.brake_fric_min, math.sqrt(1.0 - q * q)))
            if c.reverse_brake and brake >= 0.95 and v > 8.0:
                throttle = -1.0                          # 후진 기어 제동 (선택)
        if fr.v < -0.3:                                  # 아직 뒤로 가고 있으면 멈추고 출발
            throttle, brake = 0.0, 1.0
        # 구동 공백 학습: 크게 감속한 뒤 놓은 순간 '앞 1.2초 동안 계획한 최저 속도'를 적어 두고,
        #  1.2초 동안 실제 최저 속도와 비교해 gap_dv 를 고침 (공백이 없는 차·맵이면 0 으로 줄어듦)
        if brake > 0.05:
            if self.brk_v0 is None or self.t - self.brk_last_t > 1.5:
                self.brk_v0 = v                            # 새 감속 시작
            self.brk_last_t = self.t
            if self.gap_track is not None:                 # 놓은 뒤 다시 밟음 → 지금까지로 마감
                self._gap_finish()
        else:
            if (self.prev_brake > 0.05 and depth > 5.6 and tau_v > 0 and not near_block
                    and self.gap_track is None):
                hz = v * 1.2
                tgt = min(lerp_list(prof.d, prof.v, min(d_c + hz * q, prof.d[-1])) for q in (0.0, 0.25, 0.5, 0.75, 1.0))
                self.gap_track = [self.t, tgt, v, 1.0 if gap_capped else 0.0]
            if self.gap_track is not None:
                self.gap_track[2] = min(self.gap_track[2], v)
                if self.t - self.gap_track[0] > 1.2:
                    self._gap_finish()
            if self.t - self.brk_last_t > 1.5:
                self.brk_v0 = None
        # 이번 명령이 낼 것으로 기대하는 가속도를 기록 (다음 프레임들의 지연 예측에 씀)
        self.acc_sent.append((self.t, throttle * self.a_drive - brake * self.a_brake - drag_a, dt))
        if len(self.acc_sent) > 10:
            self.acc_sent.pop(0)

        # --- 기록 ---
        self._telemetry(fr, geo)
        self.grip.note_used(self.s_key, a_tot / max(self.a_lat * self.grip.get(self.s_key), 1.0))
        self.debug = {"mode": self.plan_mode, "factor": round(self.factor, 3), "v_ref": round(v_ref * 3.6, 1),
                      "k_des": self.kappa_des, "k_meas": self.kappa_meas, "n_target": n_at,
                      "a_lat_est": self.a_lat, "gain": g}
        self.prev = fr
        self.prev_steer, self.prev_throttle, self.prev_brake = steer, throttle, brake
        self._log(fr, steer, throttle, brake)
        return self._emit(steer, throttle, brake)

    def _vlim_dbg(self) -> Optional[List[float]]:
        """로그용: 앞 100 m 안에서 옆 그립 한계 속도가 가장 낮은 지점 [거리 m, 한계 km/h, 그 지점 그립 m/s², 곡률]."""
        prof = getattr(self, "last_prof", None)
        mu = getattr(self, "last_mu", None)
        if not prof or not prof.lim or not mu:
            return None
        best = None
        for k, (d, lv) in enumerate(zip(prof.d, prof.lim)):
            if d > 100.0:
                break
            if best is None or lv < best[1]:
                best = (d, lv, mu[k] if k < len(mu) else 0.0)
        if best is None:
            return None
        kap = best[2] / max(best[1] * best[1], 1e-6)
        return [round(best[0], 1), round(best[1] * 3.6, 1), round(best[2], 1), round(kap, 4)]

    def _gap_finish(self) -> None:
        """구동 공백 학습 한 번 마감: 계획한 최저 속도보다 실제로 더 떨어진 만큼 gap_dv 를 올리고, 덜 떨어졌으면 내림."""
        t0, tgt, vmin, capped = self.gap_track
        self.gap_track = None
        if self.t - t0 < 0.4:                 # 놓자마자 다시 밟은 경우는 판단하기 이름
            return
        err = tgt - vmin
        if err > 0 and capped > 0.5:          # 그립 한계에 막혀 다 못 올린 코너: 올려도 못 쓰므로 키우지 않음 (와인드업 방지)
            return
        self.gap_dv = clamp(self.gap_dv + 0.4 * err, 0.0, self.cfg.gap_max)
        self.gap_events += 1

    def _log(self, fr: Frame, steer: float, throttle: float, brake: float) -> None:
        if not self.logger:
            return
        self.logger.write({
            "t": round(self.t, 2), "s": round(fr.s, 1), "v": round(fr.v * 3.6, 1), "n": round(fr.n, 2),
            "n_raw": round(fr.n_raw, 2), "psi": round(fr.psi / DEG, 2), "kr0": round(fr.kr0, 5),
            "prog": fr.progress_api, "fwd": fr.moving_forward, "col": fr.collided,
            "obs": [[round(d, 1), round(m, 2)] for d, m in fr.obstacles[:3]],
            "opp": [[round(d, 1), round(m, 2), round(sp * 3.6, 1)] for d, m, sp in fr.opponents[:2]],
            "st": round(steer, 3), "th": round(throttle, 3), "br": round(brake, 3),
            "state": self.state, "mode": self.plan_mode, "fac": round(self.factor, 3),
            "vref": self.debug.get("v_ref"), "vpred": round(self.v_pred * 3.6, 1), "gapdv": round(self.gap_dv * 3.6, 1),
            "vlim": self._vlim_dbg(),
            "bcap": round(self.brake_cap, 2), "slag": self.lag_taus[self.lag_best], "smw": round(self.smith_w, 2),
            "ld": round(self.ld_f, 1) if self.ld_f is not None else None,
            "kdes": round(self.kappa_des, 5), "kmeas": round(self.kappa_meas, 5), "kmc": round(self.kmc, 5),
            "alat": round(self.a_lat, 2), "abrk": round(self.a_brake, 2), "gain": round(self.steer_gain.get(max(fr.v, 0.0)), 4),
            "tp": fr.teleport, "stale": self.stale_now, "anc": round(self.planner.anchor_w, 2), "lch": self.launch_on,
            "wpd": getattr(self.adapter, "dbg", None), "hl": round(fr.half, 2),
            "plan": [round(x, 2) for x in getattr(self, "last_plan", None).n[:12:2]] if getattr(self, "last_plan", None) else None,
            "lohi": [[round(a, 1), round(b, 1)] for a, b in zip(self.last_plan.lo[:12:2], self.last_plan.hi[:12:2])] if getattr(self, "last_plan", None) else None})

    def _sysid_weave(self, fr: Frame) -> float:
        """알베르토식 '첫 랩 전에 차를 파악': 출발 직후 아주 작은 조향 사인파(옆 이동 ~0.1 m).
        속도가 바뀌는 구간이라 '곡률형/요레이트형' 조향 모델을 첫 장애물 전에 판별할 수 있음.
        주변에 차·장애물이 있으면 하지 않음."""
        c = self.cfg
        if not c.sysid_weave or not c.use_alberto or self.steer_gain.Sxx > 0.05:
            return 0.0
        t0, t1 = 0.6, 0.6 + 2.0 / c.sysid_freq
        tt = self.t_move - t0
        if tt < 0 or self.t_move > t1 or fr.v < 2.0:
            return 0.0
        for d, n, _ in fr.opponents:
            if abs(d) < 25.0 and abs(n - fr.n) < 5.0:
                return 0.0
        for d, n in fr.obstacles:
            if 0 < d < 50.0:
                return 0.0
        return c.sysid_amp * math.sin(2 * math.pi * c.sysid_freq * tt)

    def _emit(self, steer: float, throttle: float, brake: float) -> Tuple[float, float, float]:
        return clamp(steer * self.auto_sign, -1, 1), clamp(throttle, -1, 1), clamp(brake, 0, 1)

    # ---------------- 학습 ----------------
    def _learn(self, fr: Frame, a_long: float, a_lat_meas: float, a_tot: float) -> None:
        if self.prev is None or self.state != self.DRIVE or fr.teleport:
            self.slip_frames = 0
            return
        v = fr.v
        straight = a_lat_meas < 0.3 * self.a_lat
        # 조향 이득: 타이어에 여유가 있고 도로 곡률이 일정할 때, '반응 지연'을 맞춘 조향과 측정 곡률 비교
        dt = self.wall_dt if self.cfg.dt_from_clock else self.cfg.dt
        self.steer_filt += (self.prev_steer - self.steer_filt) * min(1.0, dt / 0.1)
        for j, tau in enumerate(self.lag_taus):
            self.lag_sig[j] += (self.prev_steer - self.lag_sig[j]) * (1.0 - math.exp(-dt / tau))
        self.steer_lagged = self.lag_sig[self.lag_best]
        # 출발 직후 조향 부호 빠른 점검: 부호가 반대면 차가 바로 돌아 버리므로 정밀 학습 조건을 기다리지 않음
        if (self.t_move < 15.0 and v > 3.0 and fr.moving_forward and self.t - self.last_col_t > 1.0
                and self.sign_flips == 0):
            x = self.lag_sig[1]
            y = self.kappa_meas
            self.sg_xx += x * x
            self.sg_xy += x * y
            self.sg_yy += y * y
            self.sg_n += 1 if abs(x) > 0.02 else 0
            r = self.sg_xy / math.sqrt(max(self.sg_xx * self.sg_yy, 1e-12))
            if self.sg_n >= 6 and self.sg_xx > 0.003 and r < -0.5:
                self.auto_sign = -self.auto_sign
                self.steer_gain = SteerGain(self.cfg.steer_gain_init, interp=self.cfg.gain_interp)
                self.integ = 0.0
                self.lag_sig = [0.0] * len(self.lag_taus)
                self.sg_xx = self.sg_xy = self.sg_yy = 0.0
                self.sg_n = 0
                self.sign_flips += 1
        # 요구 하중은 이득을 작게 잘못 배웠어도 과소평가되지 않도록 사전값 이상으로 계산
        #  (과소평가 → 마찰원에 걸린 샘플이 섞임 → 이득을 더 작게 배우는 악순환 방지)
        g_gate = max(self.steer_gain.get(v), self.cfg.steer_gain_init)
        demand = abs(g_gate * self.steer_lagged) * v * v
        # 조향이 0.4초 동안 크게 변하지 않았을 때만 (빠른 회피 동작 중에는 지연 오차가 커서 이득을 작게 배움)
        self.steer_win.append(self.prev_steer)
        if len(self.steer_win) > max(3, int(round(0.4 / dt))):
            self.steer_win.pop(0)
        sw_mean = sum(self.steer_win) / len(self.steer_win)
        steady = max(self.steer_win) - min(self.steer_win) < 0.03 + 0.25 * abs(sw_mean)
        if (a_tot < 0.65 * self.a_lat and math.hypot(demand, a_long) < 0.95 * self.a_lat
                and abs(self.steer_lagged) < 0.95 and self.road_steady and steady
                and v > 5.0 and self.t - self.last_col_t > 1.5 and fr.moving_forward):
            self.steer_gain.update(v, self.steer_lagged, self.kappa_meas)
        # 지연 후보별 상관 (곡률형 기준) → 가장 잘 맞는 지연 선택. 조건을 이득 학습과 분리 (2026-11-25 실측으로 고침)
        #  예전: 이득 학습과 같은 조건(조향이 0.4초 동안 거의 일정 + 사전 이득 0.2 기준 요구 하중 < 0.95×그립)에서만 골라서
        #  고속에서는 조향이 거의 0인 직선 잡음만 들어옴 → 후보가 주행마다 0.08~0.5초로 흔들림
        #  (Map 161 같은 장애물 쌍을 0.08 일 때는 부딪히고 0.5 일 때는 통과). 지연은 조향이 '바뀔 때'만 구별됨
        #  → 타이어가 선형 영역(측정 옆 가속 < 0.65×그립)이면 조향이 바뀌는 중에도 쓰고, 잊는 속도를 늦추고(0.995 → 0.998)
        #    새 후보가 지금 것보다 상관이 0.02 넘게 좋을 때만 바꿈.
        #  실제 로그 재생: 모든 맵에서 0.5초가 84~93%, 주행당 바꿈 1~3번 (Map 10 실측 약 0.44초와 일치)
        if (v > 5.0 and fr.moving_forward and self.t - self.last_col_t > 1.5 and self.t - self.last_recover_t > 1.5
                and a_lat_meas < 0.65 * self.a_lat and abs(fr.psi) < 20.0 * DEG and abs(self.prev_steer) < 0.95):
            lam = 0.998
            y = self.kappa_meas
            self.lag_syy = lam * self.lag_syy + y * y
            best_r, best_j = -9.0, self.lag_best
            rs = []
            for j, x in enumerate(self.lag_sig):
                self.lag_sxx[j] = lam * self.lag_sxx[j] + x * x
                self.lag_sxy[j] = lam * self.lag_sxy[j] + x * y
                r = self.lag_sxy[j] / math.sqrt(max(self.lag_sxx[j] * self.lag_syy, 1e-12))
                rs.append(r)
                if r > best_r:
                    best_r, best_j = r, j
            if self.lag_sxx[best_j] > 0.01 and best_j != self.lag_best and best_r > rs[self.lag_best] + 0.02:
                self.lag_best = best_j
            # 조향 부호 자동 판별: 어떤 지연으로 봐도 꺾은 방향과 반대로 돌면 부호를 뒤집고 다시 배움
            #  (출발 직후 40초 안에서만, 충분한 데이터가 쌓였을 때만)
            if (self.t_move < 40.0 and min(self.lag_sxx) > 0.02 and max(rs) < -0.4):
                self.auto_sign = -self.auto_sign
                self.steer_gain = SteerGain(self.cfg.steer_gain_init, interp=self.cfg.gain_interp)
                self.integ = 0.0
                self.lag_sig = [0.0] * len(self.lag_taus)
                self.lag_sxx = [0.0] * len(self.lag_taus)
                self.lag_sxy = [0.0] * len(self.lag_taus)
                self.lag_syy = 0.0
                self.sign_flips += 1
        # 브레이크·가속·저항: 같은 명령이 이어진 구간의 평균 가속도로만 학습
        self.hist.append((self.t, v, self.prev_throttle, self.prev_brake))
        if len(self.hist) > 7:
            self.hist.pop(0)
        # 충돌·복구 직후 1.5초는 제동·가속 학습에서 뺌: 2026-11-25 Map 61·161 에서 충돌 순간 감속을 브레이크 힘으로 배워
        #  브레이크 1당 감속 15.8 → 25.1, 풀브레이크 모델 37.8 m/s²(약 3.9 g)까지 부풀었음
        incident = self.t - max(self.last_col_t, self.last_recover_t) < 1.5
        if len(self.hist) == 7 and straight and not incident:
            h = self.hist[1:]
            t0, v0 = h[0][0], h[0][1]
            t1, v1 = h[-1][0], h[-1][1]
            span = t1 - t0
            vm = 0.5 * (v0 + v1)
            acc = (v1 - v0) / span if span > 0 else 0.0
            ths = [x[2] for x in h]
            brs = [x[3] for x in h]
            # 베르스타펜: 실측 감속도에서 공기저항 몫을 빼고 '브레이크 1당 감속도'만 추정 (2026-11-25 실측으로 고침)
            #  - 브레이크는 약 speed_lag 초 늦게 들으므로 최근 3구간의 감속은 lag 프레임 앞선 명령과 짝지음
            #    (예전: 같은 시각 명령과 비교 → 밟기 시작한 직후 '안 줄었다'로 낮게 학습)
            #  - 예전 조건 '감속 < 0.85×옆 그립'은 실제 제동(1당 13~15)을 모두 걸러 한 번도 학습되지 않았음 → 뺌
            #  - 풀브레이크로 실제 나온 감속은 '브레이크 1당 효과'의 하한 (1로 12.5가 나왔으면 1당 12.5 이상)
            n_h = len(self.hist)
            lag_n = int(clamp(round(self.cfg.speed_lag / max(dt, 0.02)), 0, 3))
            hv = self.hist[-4:]                                    # 속도 3구간
            cmd = [x[3] for x in self.hist[n_h - 3 - lag_n:n_h - lag_n]]
            ths_b = [x[2] for x in self.hist[n_h - 4 - lag_n:]]
            span_b = hv[-1][0] - hv[0][0]
            if span_b > 0 and max(ths_b) <= 0 and min(cmd) > 0.05:
                vmb = 0.5 * (hv[0][1] + hv[-1][1])
                acc_b = (hv[-1][1] - hv[0][1]) / span_b
                tire = -acc_b - self.drag * vmb * vmb
                br_m = sum(cmd) / len(cmd)
                # 제동 방향 그립 학습 (타원 마찰원): 실제로 낸 감속을 '순수 제동'으로 환산
                #  포화(풀브레이크, 또는 명령한 만큼 감속이 안 나옴 = 그립 한계)면 그 값이 한계,
                #  여유가 있었으면 '적어도 이만큼은 됨' (한 번에 5% 넘게는 안 올림)
                #  '명령만큼 안 나옴' 판정은 지연 앞뒤 1프레임까지 브레이크가 거의 일정할 때만 함:
                #  2026-11-25 Map 10 에서 브레이크를 0.33 → 0.64 → 0.47 로 빠르게 바꾸는 중에 지연이 1프레임 어긋난 것을
                #  그립 한계로 오인해 제동 그립을 10.9 → 9.0 으로 깎았음
                if vmb > 8 and 0.0 < tire < 30.0 and self.t - self.last_col_t > 1.5:
                    a_y = max(self.a_lat * self.grip.get(self.s_key), 1.0)
                    r = min(a_lat_meas / a_y, 0.9)
                    eq = tire / math.sqrt(1.0 - r * r)
                    cmd_w = [x[3] for x in self.hist[max(0, n_h - 4 - lag_n):n_h - lag_n + 1]]
                    steady_w = max(cmd_w) - min(cmd_w) < 0.15
                    # 풀브레이크 감속은 대개 페달 한계 (페달 한계는 a_brake 가 따로 계획 상한으로 씀) → bcap_full_lb 면 그립의 하한으로만 씀
                    #  (2026-12-01: 절대 방향 측정 곡률이면 옆 가속이 덜 부풀어 Map 10 bcap 14.0 → 11.9~12.9, 2바퀴째 bcap 13.5 미만 주행이 평균 0.75초 느림)
                    #  명령만큼 감속이 안 나오면(진짜 그립 한계) 예전처럼 내림
                    full_b = min(cmd) > 0.95 and not self.cfg.bcap_full_lb
                    if full_b or (steady_w and tire < 0.85 * br_m * self.a_brake):
                        self.brake_cap += 0.3 * (eq - self.brake_cap)
                    elif br_m > 0.3:
                        self.brake_cap = max(self.brake_cap, min(eq, self.brake_cap * 1.05))
                if vmb > 8 and min(cmd) > 0.95:
                    self.decel.update(vmb * vmb, -acc_b)          # 풀브레이크 실측 총감속도
                    if tire > self.a_brake:
                        self.a_brake += 0.3 * (min(tire, 30.0) - self.a_brake)
                elif vmb > 8 and 0.2 < br_m < 0.9:
                    meas = tire / br_m
                    if 2.0 < meas < 30.0:
                        w = 0.3 * min(1.0, br_m)
                        self.a_brake += w * (meas - self.a_brake)
                self.a_brake = min(self.a_brake, self.cfg.a_brake_max)
                # 제동 방향 그립 하한 (2026-12-01 Map 10): 절대 방향 측정 곡률 계열 20번 중 2바퀴째 bcap 13.5 이상 9번 평균 80.05초,
                #  미만 11번 80.83초. 풀브레이크 감속(대개 페달 한계)이 '명령만큼 안 나옴'으로 잡혀 bcap 이 11.9~12.9 로 내려감
                #  (기존 측정 곡률은 옆 가속을 부풀려 우연히 14 에 머묾). 타이어 제동 그립은 옆 그립보다 작지 않음 → bcap_floor 면 a_lat 아래로 안 내림
                if self.cfg.bcap_floor:
                    self.brake_cap = max(self.brake_cap, self.a_lat)
            if max(brs) == 0 and min(ths) >= 0 and max(ths) - min(ths) < 0.1 and vm > 3:
                self.drive_model.update(sum(ths) / len(ths), vm * vm, acc)
                self.a_drive, self.drag = self.drive_model.a_drive, self.drive_model.drag
        # 그립: 조향으로 기대한 곡률보다 실제 곡률이 모자라고, 옆 그립을 많이 쓰는 중이면 미끄러짐
        k_pred = self.steer_gain.get(v) * self.steer_filt
        local = self.grip.get(self.s_key)
        load = self.a_lat * self.factor * local
        short_pred = k_pred * self.kappa_meas > 0 and abs(k_pred) > 1.2 * abs(self.kappa_meas) + 0.002
        # 목표 곡률도 조향 지연만큼 늦춘 값과 비교 (2026-11-25): 적분을 지연 맞춘 목표로 바꾼 뒤로는 실제 곡률이 지금 목표를
        #  억지로 따라가지 않으므로, 지금 목표와 비교하면 '지연 차이'를 미끄러짐으로 오인해 그립을 깎음 (가짜 차 basic 10.9 → 7.8)
        self.kdes_lagged += (self.kappa_des - self.kdes_lagged) * (1.0 - math.exp(-dt / self.lag_taus[self.lag_best]))
        kl = self.kdes_lagged
        short_des = kl * self.kappa_meas > 0 and abs(kl) > 1.12 * abs(self.kappa_meas) + 0.001
        slipping = v > 8 and a_lat_meas > 0.75 * load and (short_pred or short_des)
        self.slip_frames = self.slip_frames + 1 if slipping else 0
        # 그립을 올리는 '깨끗한 고하중'은 정말로 목표만큼 돌았을 때만 셈 (2026-11-25 Map 31·61·161 실측으로 고침)
        #  예전: '실제 곡률 ≥ 목표의 0.95배'만 봄 → 조향을 이미 풀었는데 조향 지연(약 0.5초) 때문에 아직 도는 순간
        #  (목표 옆 가속 13 → 2, 실측 12~15)과 스핀·충돌 중 옆 가속(39~63 m/s²)까지 세어 옆 그립이 11.4 → 22 로 부풀었고,
        #  그 값으로 코너·장애물 회피를 시도하다 미끄러지고 부딪힘
        #  → 학습한 조향 지연만큼 늦춘 목표 곡률과 실제 곡률이 같은 방향·0.85~1.25배, 조향이 0.4초 동안 일정,
        #    진행 방향 오차 10° 안, 충돌·복구 뒤 3초, 측정값이 지금 학습값의 1.3배 이하일 때만
        #  실제 차는 이렇게 '제대로 따라가며 계획 하중을 다 쓰는' 순간이 드물어서(Map 10 네 번 주행에 0.9배 넘는 프레임 10개)
        #  기준을 계획 하중의 0.85배·0.2초로 둠. 실제 로그 재생: Map 10 은 9.0 → 10.0, Map 31·61·161 은 11.4 → 최대 12.1
        #  (예전 규칙은 같은 로그에서 13.5 / 18.6 / 21.8 까지 올라감)
        follows = kl * self.kappa_meas > 0 and 0.85 * abs(kl) <= abs(self.kappa_meas) <= 1.25 * abs(kl)
        calm = (abs(fr.psi) < 10.0 * DEG and self.t - self.last_col_t > 3.0 and self.t - self.last_recover_t > 3.0
                and a_lat_meas < 1.3 * self.a_lat)
        #  ('지금 목표의 0.95배 이상' 조건은 뺌: 적분이 지연 맞춘 목표를 따르게 된 뒤로는 지연 차이만으로 자주 떨어져
        #   가짜 차 basic 2랩 그립이 10.9 → 9.9 로 덜 오름. 실제 로그 재생에서도 11.4 → 최대 12.1)
        clean_hi = not slipping and follows and steady and calm and a_lat_meas > 0.85 * load
        self.grow_frames = self.grow_frames + 1 if clean_hi else 0
        need = max(2, int(round(0.2 / dt)))              # 0.2초 동안 깨끗하게
        if self.grow_frames >= need:
            self.best_clean = max(self.best_clean, a_lat_meas)
        if self.slip_frames == max(2, int(round(0.3 / self.cfg.dt))):
            self.slips += 1
            sk = self.s_key
            ratio = a_tot / max(self.a_lat, 1.0)
            if self.prev_brake > 0.1:                    # 제동 중 미끄러짐 → 제동 방향 그립도 깎음
                self.brake_cap = max(0.8 * self.a_lat, self.brake_cap * 0.92)
                if self.cfg.bcap_floor:
                    self.brake_cap = max(self.brake_cap, self.a_lat)
            # 해밀턴: 먼저 '그 자리'만 깎음 (젖은 노면·범프 같은 국소 문제일 수 있음)
            local_before = self.grip.get(sk)
            self.grip.cut(sk, ratio * 0.97, 4, 2)
            self.slip_spots = [(t, q, r) for (t, q, r) in self.slip_spots if self.t - t < 60.0]
            if local_before >= 0.95 and all(self._sdist(q, sk) > 50.0 for (_, q, _) in self.slip_spots):
                self.slip_spots.append((self.t, sk, ratio))
            # 1분 안에 서로 다른 3곳 이상에서 미끄러졌다 → 국소 문제가 아니라 전체 그립 과대추정
            if len(self.slip_spots) >= 3:
                rs = sorted(r for (_, _, r) in self.slip_spots)
                med = rs[len(rs) // 2]
                new_lat = max(4.0, self.a_lat * min(1.0, med / self.factor * 0.98))
                scale = self.a_lat / new_lat
                for (_, q, _) in self.slip_spots:      # 전체를 깎은 만큼 그 자리 배율은 되돌림
                    self.grip.scale_around(q, 4, scale)
                self.a_lat = new_lat
                self.slip_spots = []
                self.global_slips += 1
        elif self.grow_frames >= need and self.t - self.last_grow > 1.0:
            grow = 1.012 if self.global_slips == 0 else 1.004
            # AIMD: 계획 하중을 다 쓰고도 안 미끄러지면 올림. 단, 실제로 깨끗하게 써 본 최대 하중의 5% 위까지만
            self.a_lat = max(self.a_lat, min(self.cfg.a_lat_max, self.a_lat * grow, self.best_clean * 1.05))
            self.last_grow = self.t

    # ---------------- 복구 ----------------
    def _enter(self, state: str) -> None:
        self.state, self.state_t = state, 0.0
        self.integ = 0.0
        self.calm_t = 4.0
        self.lap_clean = False

    def _recovery(self, fr: Frame, dt: float) -> Optional[Tuple[float, float, float]]:
        if self.state == self.DRIVE:
            stuck = (fr.collided or (abs(fr.v) < 1.0 and self.prev_throttle > 0.3)) and self.t_move > 1.0
            self.stuck_t = self.stuck_t + dt if stuck else 0.0
            wrong = (not fr.moving_forward) and self.prev_throttle > 0.05 and fr.v > 1.0
            self.wrong_t = self.wrong_t + dt if wrong else 0.0
            if self.stuck_t > 0.4:
                self.stuck_t = 0.0
                self._enter(self.REVERSE)
                self.crashes += 1
                self.lap_crashes += 1
                # (2026-11-28 사용자 지시로 삭제) 사고 자리 그립을 12% 깎아 다음 바퀴에 그 자리에서 느리게 가던 것,
                #  센서에 없는 것에 막힌 자리를 '보이지 않는 장애물'로 기억하던 것 → 둘 다 사고(대개 장애물) 위치를 기억해 쓰는 것
                # 충돌 직후 비켜 가기 (사용자 승인 2026-11-28): 대회 API 는 경유점 선 위에 정확히 놓인 장애물을 목록에서 빠뜨림.
                #  충돌 센서가 켜졌는데 앞에 알려진 장애물·차·벽이 없으면 바로 앞을 막힌 것으로 보고, 후진 뒤 그 자리를
                #  지나갈 때까지만(최대 bump_hold_t 초) 피함. 지나가면 잊고 다음 바퀴에는 쓰지 않음 (누적 주행 거리 기준, 파일 저장 없음)
                known = any(-2.0 < d < 8.0 and abs(m - fr.n) < 3.0 for d, m in fr.obstacles)
                known = known or any(-3.0 < d < 8.0 and abs(m - fr.n) < 3.0 for d, m, _ in fr.opponents)
                wall = abs(fr.n) > fr.half - 1.0
                if self.cfg.bump_avoid and fr.collided and not known and not wall and fr.moving_forward:
                    self.bumps.append((fr.s + 0.5 * self.cfg.car_length + 1.0, fr.n, self.t))
            elif self.wrong_t > 0.5:
                # 역주행: 넓은 쪽으로 크게 돌아 U턴 (7기 팀 방식: 오른쪽에 있으면 오른쪽으로 꺾음)
                self.wrong_t = 0.0
                self._enter(self.UTURN)
                self.uturns += 1
                self.fwd_t = 0.0
                self.uturn_dir = 1.0 if fr.n_raw >= 0 else -1.0
            else:
                return None
        self.state_t += dt
        if self.state == self.UTURN:
            self.fwd_t = self.fwd_t + dt if fr.moving_forward else 0.0
            if self.fwd_t > 0.3:
                self.state = self.DRIVE
                return None
            if self.state_t > 1.0 and (fr.collided or abs(fr.v) < 0.5):
                self._enter(self.REVERSE)
            elif self.state_t > 8.0:
                self._enter(self.REVERSE)
            else:
                return self.uturn_dir, 0.5, 0.0
        if self.state == self.REVERSE:
            # 앞을 막은 장애물이 있으면 돌아 나갈 거리(약 12 m)가 생길 때까지 후진
            ahead_block = any(0 < d < 12 and abs(m - fr.n) < 3.0 for d, m in fr.obstacles)
            ahead_block = ahead_block or any(0 < d < 8 and abs(m - fr.n) < 2.5 for d, m, _ in fr.opponents)
            near_wall = abs(fr.n) > fr.half - 1.6
            steer = 0.0
            esc_ok = False
            if near_wall:
                steer = clamp(fr.psi / 0.3, -1.0, 1.0)       # 후진하며 머리를 도로 쪽으로
            elif self.cfg.esc_psi > 0.0:
                # 장애물 옆 박힘 탈출 (2026-11-29 Map 61 s≈1948: 막힌 칸 안에 박혀 똑바로 후진 → 같은 줄로 다시 전진 → 부딪힘 7번, 40초)
                #  → 앞을 막은 가장 가까운 장애물의 빈 쪽(차가 이미 치우친 쪽)으로 후진하며 머리를 esc_psi 만큼 돌려 둠.
                #  후진 중 조향 s 는 머리를 −s 방향으로 돌림 (벽 쪽 처리와 같은 식). 그 장애물이 esc_dist m 넘게 떨어지고 머리가 돌아가면 끝
                #  센서에 보인 장애물만 (충돌로 추정한 비켜 가기 표시는 차 옆 위치 그대로라 빈 쪽을 정할 근거가 없음 → 예전처럼 똑바로 후진)
                bnow = getattr(self, "bump_now", [])
                obs_a = [(d, m) for d, m in fr.obstacles if 0 < d < 12 and abs(m - fr.n) < 3.0 and (d, m) not in bnow]
                if obs_a:
                    d0, m0 = min(obs_a)
                    # 빈 쪽: 차가 장애물보다 0.5 m 넘게 치우쳐 있으면 그쪽, 아니면 도로 끝까지 공간이 넓은 쪽 (2026-11-30: 보이지 않는 장애물은
                    #  '비켜 가기 표시'를 차의 옆 위치 그대로 넣어서 늘 오른쪽으로 정해짐 → 오프라인 '보이지 않는 장애물' 충돌 1 → 3)
                    off = fr.n - m0
                    if abs(off) > 0.5:
                        side = 1.0 if off > 0 else -1.0
                    else:
                        side = 1.0 if (fr.half - m0) >= (fr.half + m0) else -1.0
                    psi_t = side * self.cfg.esc_psi
                    steer = clamp((fr.psi - psi_t) / 0.3, -1.0, 1.0)
                    esc_ok = d0 > self.cfg.esc_dist and abs(fr.psi - psi_t) < 0.12
            done = self.state_t > 0.5 and ((not ahead_block and not near_wall and abs(fr.psi) < 0.35) or esc_ok)
            if done or self.state_t > 4.0:
                self.state, self.state_t = self.SETTLE, 0.0
            return steer, -0.6, 0.0
        # SETTLE: 후진을 멈추고 정지
        if fr.v < -0.3 and self.state_t < 1.0:
            return 0.0, 0.0, 1.0
        self.state = self.DRIVE
        return None

    # ---------------- 전략 ----------------
    def _strategy(self, fr: Frame, dt: float) -> None:
        c = self.cfg
        # 슈마허 + 알베르토: 최고 랩 대비 늦으면(앞이 비었을 때) 플랜 B
        if self.ghost and c.use_schumacher:
            gb = int(self.s_key // c.bin_len)
            if gb in self.ghost:
                delta = self.lap_t - self.ghost[gb]
                clear = (not any(0 < d < 60 for d, _ in fr.obstacles)
                         and not any(0 < d < 60 for d, _, _ in fr.opponents))
                if delta > 0.3 and clear:
                    self.plan_mode = "B"
                elif delta < -0.3:
                    self.plan_mode = "A"
        target = c.factor_plan_b if self.plan_mode == "B" else c.factor_plan_a
        # 베텔: 초반 이후 뒤차와 멀면 관리 주행
        behind = min([-d for d, _, _ in fr.opponents if d < 0] or [999.0])
        early = self.lap == 0 and self.s_key < 170.0
        if c.race_with_others and c.use_vettel_manage and fr.opponents and not early and behind >= 40:
            target = min(target, c.factor_manage)
        # 베텔 + 문호준: 사고 뒤 침착 모드, 뒤차가 붙으면 해제
        if self.calm_t > 0 and not c.use_calm:
            self.calm_t = 0.0
        if self.calm_t > 0:
            if behind < 20:
                self.calm_t = 0.0
            else:
                target = min(target, c.factor_calm)
                self.calm_t -= dt
        # 세나: 배율은 천천히 바꿈
        step = c.factor_rate * dt if c.use_senna else 9.0
        self.factor += clamp(target - self.factor, -step, step)

    # ---------------- 기록 ----------------
    def _telemetry(self, fr: Frame, geo: RoadGeometry) -> None:
        in_corner = abs(geo.heading(20.0)) > 6 * DEG
        v = fr.v * 3.6
        if in_corner:
            if self._corner is None:
                self._corner = [self.lap + 1, round(self.s_key, 1), round(v), round(v), 0.0]
            else:
                self._corner[3] = min(self._corner[3], round(v))
        elif self._corner is not None:
            if self._corner[4] == 0.0 or v > self._corner[4]:
                self._corner[4] = round(v)
            if abs(geo.heading(60.0)) > 6 * DEG:     # 다음 코너가 보이면 기록 확정
                self.corner_log.append(self._corner)
                self._corner = None


# =====================================================================
# 비상용 단순 주행 (주행 AI에서 예외가 나면 대신 운전 → 차가 멈추지 않게)
# =====================================================================
def fallback_drive(sensing_info: Any, half_limit: float) -> Tuple[float, float, float]:
    speed = float(_get(sensing_info, "speed", 0.0) or 0.0)
    angles = list(_get(sensing_info, "track_forward_angles", []) or [0] * 20)
    tm = float(_get(sensing_info, "to_middle", 0.0) or 0.0)
    ma = float(_get(sensing_info, "moving_angle", 0.0) or 0.0)
    idx = min(int(speed / 45), len(angles) - 1)
    ref = angles[idx] if idx > 0 else 0
    steer = (ref - ma) / (max(speed, 20.0) * 1.0) - tm / 80.0
    sharp = max([abs(a) for a in angles[:max(1, int(speed / 25))]] or [0])
    if sharp > 40 and speed > 70:
        return clamp(steer, -1, 1), 0.0, 0.6
    return clamp(steer, -1, 1), (0.7 if speed < 110 else 0.4), 0.0


# =====================================================================
# 대회 템플릿
# =====================================================================
def local_map_number() -> Optional[str]:
    """로컬 연습 때만 사용: 문서\\AirSim\\settings.json 의 Map 번호 (맵별로 학습값을 따로 저장하려고).
    대회 서버에서는 호출하지 않음."""
    docs = None
    try:
        from win32com.shell import shell, shellcon
        docs = shell.SHGetFolderPath(0, shellcon.CSIDL_PERSONAL, None, 0)
    except Exception:
        docs = None
    if not docs:
        docs = os.path.join(os.path.expanduser("~"), "Documents")
    try:
        with open(os.path.join(docs, "AirSim", "settings.json"), encoding="utf-8-sig") as f:
            value = json.load(f).get("Algo", {}).get("Map")
    except Exception:
        return None
    if value is None:
        return None
    text = "".join(ch for ch in str(value) if ch.isalnum())
    return text or None


def load_tune_overrides() -> Optional[Dict[str, Any]]:
    """로컬 실험 때만 사용: 환경 변수 SSAFY_TUNE=<json 경로> 의 Config 덮어쓰기 값. 없으면 None.
    대회 서버에서는 호출하지 않음 (SSAFY_LOCAL=1 일 때만)."""
    p = os.environ.get("SSAFY_TUNE")
    if not p:
        return None
    try:
        with open(p, encoding="utf-8") as f:
            d = json.load(f)
        return dict(d) if isinstance(d, dict) else {}
    except Exception as e:
        print("[MyCar] tune file read failed:", e)
        return {}


class DrivingClient(DrivingController):
    def __init__(self):
        # =========================================================== #
        #  Area for member variables =============================== #
        # =========================================================== #
        # Editing area starts from here
        #

        self.is_debug = False

        # api or keyboard
        self.enable_api_control = True  # True(Controlled by code) /False(Controlled by keyboard)
        super().set_enable_api_control(self.enable_api_control)

        # 주행 AI 설정
        #  - run_bot.bat 로 실행하면(SSAFY_LOCAL=1) 맵별 학습값과 주행 로그를 저장
        #      memory_map<맵번호>.json : 그 맵의 학습값 (같은 맵을 다시 달릴 때 전부 사용)
        #      memory_car.json         : 가장 최근 학습값 (처음 달리는 맵에서는 차 특성만 가져다 씀)
        #      logs/drive_map<맵번호>_날짜_시간.jsonl : 0.1초마다 주행 기록
        #  - 서버에 제출하면 이 환경 변수가 없으므로 자동으로 모두 꺼짐 (파일 읽기·쓰기 없음)
        local = os.environ.get("SSAFY_LOCAL") == "1"
        mem_path = mem_shared = log_path = None
        if local:
            map_no = local_map_number()
            tag = "map" + map_no if map_no else "map"
            mem_path = "memory_" + tag + ".json"
            mem_shared = "memory_car.json"
            try:
                os.makedirs("logs", exist_ok=True)
                log_path = os.path.join("logs", "drive_" + tag + "_" + time.strftime("%Y%m%d_%H%M%S") + ".jsonl")
            except Exception:
                log_path = None
            print("[MyCar] local practice: map={} memory={} log={}".format(map_no, mem_path, log_path))
        tune = load_tune_overrides() if local else None
        if tune is not None:
            # 자동 개선 반복의 시험 주행 (서버 조건 재현): 맵 학습값은 읽지도 쓰지도 않고, 차 특성만 고정 파일에서 읽음
            mem_path = None
            mem_shared = tune.pop("_car_path", os.path.join("tune", "baseline_car.json"))
        self.brain_cfg = Config(memory_path=mem_path, memory_shared_path=mem_shared, log_path=log_path)
        if tune:
            for k, v in tune.items():
                if hasattr(self.brain_cfg, k):
                    setattr(self.brain_cfg, k, v)
                else:
                    print("[MyCar] tune: unknown Config key", k)
            print("[MyCar] tune overrides:", tune)
        self.brain = None
        self.brain_errors = 0

        #
        # Editing area ends
        # ==========================================================#
        super().__init__()

    def control_driving(self, car_controls, sensing_info):

        # =========================================================== #
        # Area for writing code about driving rule ================= #
        # =========================================================== #
        # Editing area starts from here
        #

        if self.brain is None:
            self.brain = RaceBrain(self.brain_cfg, self.half_road_limit)

        try:
            steer, throttle, brake = self.brain.step(sensing_info)
        except Exception as e:                        # 어떤 경우에도 차는 계속 달리게
            self.brain_errors += 1
            if self.brain_errors <= 3:
                import traceback
                print("[MyCar] brain error:", e)
                traceback.print_exc()
            steer, throttle, brake = fallback_drive(sensing_info, self.half_road_limit)

        car_controls.steering = steer
        car_controls.throttle = throttle
        car_controls.brake = brake

        if self.is_debug:
            print("[MyCar] steering:{}, throttle:{}, brake:{}".format(car_controls.steering, car_controls.throttle, car_controls.brake))

        #
        # Editing area ends
        # ==========================================================#
        return car_controls

    # ============================
    # If you have NOT changed the <settings.json> file
    # ===> player_name = ""
    #
    # If you changed the <settings.json> file
    # ===> player_name = "My car name" (specified in the json file)  ex) Car1
    # ============================
    def set_player_name(self):
        player_name = ""
        return player_name


if __name__ == '__main__':
    print("[MyCar] Start Bot! (PYTHON)")
    client = DrivingClient()
    return_code = client.run()
    print("[MyCar] End Bot! (PYTHON)")

    exit(return_code)
