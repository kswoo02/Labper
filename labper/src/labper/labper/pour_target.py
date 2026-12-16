# -*- coding: utf-8 -*-
# ============================================================
# pour_target: 목표량 붓기 (2026-12-13 시작, 2026-12-14 지금 방식으로 굳힘)
#   동작: 병 위에서 빈손 재기 -> 똑바로 내려가 잡기 -> 들어 무게 재기 -> 경유점 -> 붓기 위치 (입구는 받는 쪽에서 dz mm 띄움, pour_move 가 함).
#   붓기 단계만 이 파일이 함:
#     0) 10° 기울였다 0° 로 돌아와 기준을 잼 (손목 J5 관절 토크, Fz 도 같이 기록)
#     1) 0° -> lo(병 무게로: 처음 깊이 - 7°)° 를 fast_vel(30°/s) 로, lo -> 이번 깊이 까지 swing_vel(5°/s) 로 내려가며 부음.
#        도중 멈춤은 안전장치 하나: 이번에 남은 양 x 2/3 (최소 chunk 20 g), 근처에선 안 씀 넘게 늘면 멈춤. 처음 0.5 초는 안 봄
#     2) 0° 로 back_vel(30°/s) -> rest_deg(10°) 기울였다 0° (기준 잴 때와 같게) -> settle 초 기다림 -> meas 초 재기 (위아래 20 % 버린 평균)
#        빠진 양 = j5_g x J5 변화(mNm) (J5 를 못 읽으면 그 번만 Fz 로)
#     3) 목표까지 tol g 이하 남으면 세움. 아니면 다시 1).
#   깊이 (12-14 21 시 오늘 데이터로 다시 짬): 나오는 양 ≈ k(병 무게) x (깊이 - th0(병 무게)) (+ 이번 병 보정), model_g 참고
#     바라는 양(남은 양 x 0.6, 근처면 x 0.8) 이 나오는 깊이를 거꾸로 풀어 감. 한 번에 2.5° 까지만 바꿈, hi 까지
#     -> 많이 남으면 깊게, 조금 남으면 얕게. 병이 가벼워질수록(자갈이 줄수록) 같은 양에 더 깊게
#   혼자 실행: target 은 받는 병 저울 총 무게 (빈 병 80 g 포함). target_is=gravel 이면 자갈 무게
#     ask: 매번 잰 뒤 저울 값(병 포함)을 넣으면 그 값으로 맞춤 / Enter = 다음 / q = 끝
#     manual (12-15 사용자): 한 번 붓고 -> 저울 값(병 포함) 입력 -> 다음 각도 입력 (Enter = 추천 각도 그대로). 처음 각도도 물음.
#       각도마다 실제로 나온 g 을 logs/pour_target_manual.csv 에 남김 -> 나중에 g 마다 맞는 각도를 찾는 데 씀
#     deep=140 (12-15 사용자: 300 g 병도 붓게, manual 과 같이만): hi(125.8°) 까지는 지금처럼 J6 로 기울이고, 그 뒤는 병 입구 아래 끝이
#       제자리에 있게 손끝을 같이 옮기며 더 세움 (deep_pose). 지금까지 간 가장 깊은 각도보다 DEEP_STEP(2°) 씩만 더 깊게.
#       start=135 를 같이 주면 첫 회만 그 각도까지 바로 감 (12-15 사용자), 그다음부터 다시 2° 씩.
#       잴 때마다 20 mm 올라갔다 내려와 관절이 들어오는 방향을 맞춤 (J5 이력). 깔때기·옆 병과 부딪힘은 계산 안 함
#   full_process 에서: run_full() 로 A·B 를 차례로, 병마다 자갈 목표(g). 묻는 것 없음 (12-14 사용자)
#   지운 것: 예전 방식(step·shake·bump·rock·wave·live 등) -> ../backup_20261214/pour_target.py,
#            12-14 저녁 lead·cycles·j5_off·lift_zero 옵션 (늘 기본값이라)
# !! 로봇과 그리퍼가 움직임. 비상정지 버튼에 손을 두고 실행할 것 !!
#
# [실행]
#   ros2 run labper pour_target target=200 auto ask            A 병, 저울 총 200 g
#   ros2 run labper pour_target target=200 auto bottle=B       B 병
#   ros2 run labper pour_target target=200 auto manual         저울 값과 다음 각도를 매번 직접 입력
# [기록] logs/pour_target.csv (읽은 값마다), pour_target_torque.csv (관절 토크), pour_target_steps2.csv (단계마다),
#        pour_target_lift.csv (들 때), pour_target_runs.csv (병마다)
#        pour.db: pour_runs (병마다, J5 값 포함), pour_target_steps (단계마다)
#        /labper/probe : 읽은 값마다 JSON (관제 PC 수집기가 MinIO 녹화에 실음)
# ============================================================
import datetime
import json
import math
import os
import sys
import time

import rclpy
from rclpy.signals import SignalHandlerOptions
import DR_init

from labper import pour_db, pour_move, run_signal
from labper.pour_move import POS_TOL, ROT_TOL, pos_gap, rot_gap
from labper.pour_move import CARRY, POUR_SLOW, ROBOT_ID, TILT_DEG, LOG_DIR, RunLog, append_csv, r2, stop_robot
from labper.tilt_probe import G, READ_DT

EMPTY_G = 80.0          # 받는 병(빈 병) 무게, 혼자 실행할 때 저울 값에서 뺌

# 12-14 굳힌 값. 옵션으로 바꿀 수 있음 (예: tol=3)
DEFAULTS = {
    "settle": 1.5, "meas": 2.0,           # 0° 에서 1.5 초 기다리고 2 초 평균 (12-14 사용자)
    "dz": 10.0,                           # 붓기 위치를 이만큼 올림 (mm). 12-14 저녁 5 -> 10 (hi 125° 라 입구가 안 닿게). 붓는 Z = POUR_X 271.59 + 10 = 281.59 (12-15, 전엔 272 + 10 = 282)
    "lo": None, "hi": 125.8,              # 빠르게 갈 각도(None = 병 무게로), 가장 깊은 각도. 12-15 사용자: 127 -> 126 -> 125.8. 12-14 저녁 사용자: 123.88 -> 125 -> 127 (127° 에서 입구 닿는지 실제 확인 전)
    "lo_gap": 7.0,                        # lo 자동 = 처음 깊이 - lo_gap (105~116). 12-14 저녁 사용자: 무거운 병은 일찍, 가벼운 병(450 g)은 늦게 천천히
                                          #  600 g 119.5° -> 112.5°, 500 g 121° -> 114°, 400 g 122° -> 115°
                                          # (가벼운 A 병이 123.88° 에 4~5 번 만에 닿고 그 뒤 한 번에 0~12 g 씩만 나와 15 번 넘게 부음)
    "hi_start": None,                     # 처음 깊이. None = 들 때 무게로 정함
    "fine_step": 0.5,                     # 조금 남았을 때(safe_from 이하) 한 번에 바꾸는 각도
    "safe_from": 40.0,                    # 남은 양이 이보다 많을 때만 도중 멈춤(안전장치) 씀 (12-14 21:20 실제: 남은 30·23 g 에서 20 g 기준이 잘못 걸려 +7, +3 g)
    "near_g": 20.0,                       # 이만큼 이하 남으면 근처: 바라는 양 = 남은 양, near_vel, 안전장치 = 남은 양까지
    "want_far": 0.6, "want_near": 0.8,    # 바라는 양 = 남은 양 x want_far (근처면 want_near). 근처는 식 오차(약 12 g) 때문에 덜 바람
    "step_max": 2.5,                      # 한 번에 깊이를 이만큼(°)까지만 바꿈
    "swing_vel": 5.0, "fast_vel": 30.0, "back_vel": 30.0, "near_vel": 3.0,   # °/s. 12-14 저녁 사용자: 0<->115° 왕복 15 -> 30 (한 번에 23 초 중 16 초가 왕복)
    "chunk": 20.0,                        # 한 번에 안전장치(아래) 넘게 늘면 멈춤, 최소값
    "chunk_k": 0.667,                      # 안전장치 = max(chunk, 남은 양 x chunk_k). 12-14 저녁 사용자: 남은 양 50 %, 최소 30 g -> "초반엔 확 쏟아져도 됨" 70 %, 최소 30 -> 20 g -> 처음 1~2 번에 받는 병 밖으로 흘러 50 % -> 2/3
    "tol": 5.0,                           # 목표까지 이만큼 이하 남으면 끝
    "rest_deg": 10.0,                     # 재기 전에 이만큼 기울였다 0° 로 (기준 잴 때와 같게). 0 이면 안 함 (12-14 저녁)
    "j5_g": 0.355,                        # 빠진 양(g) = j5_g x J5 변화(mNm). 12-14 저녁 0.34 -> 0.355 (저울 입력 71 번 맞춤: 0.34 는 평균 3.5 g 적게 봄)
}
IGNORED = ("first_extra", "mode", "meas_at", "max_hold", "flow_g", "flow_k", "win", "hi_step", "gain_g", "far_g", "want_k", "extra_max", "extra_k", "far_step", "far_extra")                             # 예전 명령 그대로 쳐도 되게 (무시)
HI_START_BY_G = [(350.0, 124.0), (400.0, 123.0), (500.0, 121.5), (600.0, 119.5)]   # 들 때 병 무게 -> 처음 깊이
# (12-14 실제. 저녁 사용자: 가벼울 때 더 깊게. 400 g 병이 123.8~124° 에서 첫 회 29~34 g -> 400 g 122 -> 123, 350 g 124 추가, 500 g 121 -> 121.5)


LO_MIN, LO_MAX = 105.0, 116.0   # lo 자동 범위


def lo_for(hi_start, P):
    """천천히 내려가기 시작할 각도: 옵션 lo 가 있으면 그것, 없으면 처음 깊이 - lo_gap (LO_MIN~LO_MAX)"""
    if P["lo"] is not None:
        return P["lo"]
    return round(min(LO_MAX, max(LO_MIN, hi_start - P["lo_gap"])), 2)


# 나오는 양 식 (12-14 21:25 다시 맞춤, 저울 값 있는 붓기 23 번 + 실제로 간 각도 기준)
#   흘러나오기 시작하는 각도 th0 는 병이 가벼울수록 깊어짐, 넘어선 1° 당 양 k 는 병이 가벼울수록 작아짐
#   병 407 g 125.9° 65 g, 418 g 124.5° 47 g, 403 g 127° 92 g / 병 300~340 g 124~125.6° 5~10 g, 123° 아래 0~2 g
def th0_of(w):
    return 121.5 + 0.02 * (410.0 - w)


def k_of(w):
    return max(4.0, min(20.0, 5.0 + 0.12 * (w - 320.0)))


def model_g(deg, w):
    return k_of(w) * max(0.0, deg - th0_of(w))


def depth_for(g, w):
    """병 무게 w 일 때 g 가 나오는 깊이 (식을 거꾸로)"""
    return th0_of(w) + max(0.0, g) / k_of(w)


def trim_mean(xs, cut=0.2):
    """위아래 cut 비율씩 버린 평균 (값이 5 개 미만이면 그냥 평균)"""
    xs = sorted(xs)
    k = int(len(xs) * cut) if len(xs) >= 5 else 0
    xs = xs[k:len(xs) - k] if k else xs
    return sum(xs) / len(xs)


def hi_start_for(w):
    """들 때 병 무게(g) -> 처음 깊이(°). 못 쟀으면 121°. 범위 밖은 끝 값"""
    if w is None:
        return 121.0
    pts = HI_START_BY_G
    if w <= pts[0][0]:
        return pts[0][1]
    for (w0, a0), (w1, a1) in zip(pts, pts[1:]):
        if w <= w1:
            return round(a0 + (a1 - a0) * (w - w0) / (w1 - w0), 2)
    return pts[-1][1]


VIRTUAL_DEMO = os.environ.get("LABPER_VIRTUAL_DEMO") == "1"   # 가상 로봇 시연 전용 (힘 측정 없이 동작만 보임)
GOAL_BASE_G, GOAL_FIRST_FRAC, GOAL_SHIFT_MAX = 120.0, 0.3, 2.0


def goal_shift(goal, w):
    """목표 붓는 양에 따른 처음 깊이 보정(°): 목표 120 g 을 기준으로, 첫 회에 목표의 30 % 쯤 나오게 하는 각도 차이.
    목표가 크면 깊게, 작으면 얕게 (식은 depth_for 와 같은 k_of: 병이 가벼울수록 1° 당 양이 적어 더 많이 움직임). ±2° 까지만.
    12-15 사용자 요청. 목표가 120 g(A) 70 g(A) 120·200 g(B)인 기록뿐이라 30 % 와 2° 는 어림이고 실제 시험으로 맞출 것"""
    if goal is None:
        return 0.0
    k = k_of(w if w is not None else 400.0)
    return round(max(-GOAL_SHIFT_MAX, min(GOAL_SHIFT_MAX, GOAL_FIRST_FRAC * (goal - GOAL_BASE_G) / k)), 2)


def parse_params(opts):
    """옵션(dict, 문자열 값) 에서 DEFAULTS 에 있는 것을 꺼내 숫자 P 로. 잘못되면 ValueError(이유)"""
    P = dict(DEFAULTS)
    for k in list(opts):
        if k in DEFAULTS:
            P[k] = float(opts.pop(k))
    hs = P["hi_start"]
    lo = P["lo"] if P["lo"] is not None else LO_MIN
    if not (90 <= lo < P["hi"] <= 140 and (hs is None or lo + 3 < hs <= P["hi"]) and 3 <= P["lo_gap"] <= 15):
        raise ValueError("90 <= lo < hi <= 140, lo+3 < hi_start <= hi, lo_gap 3~15")
    if P["hi"] > TILT_DEG + 1e-6 and P["dz"] < 10:
        raise ValueError(f"hi 가 {TILT_DEG:g}° 보다 크면 입구가 받는 쪽에 닿을 수 있어 dz=10 이상으로 띄워야 함")
    if not (0.5 <= P["settle"] <= 5 and 0.2 <= P["meas"] <= 3 and 0 <= P["dz"] <= 30 and 0 <= P["tol"] <= 50
            and 0.05 <= P["j5_g"] <= 2 and 0 <= P["chunk_k"] <= 1 and 0 <= P["step_max"] <= 4 and 0 <= P["safe_from"] <= 300 and 0.1 <= P["fine_step"] <= 2 and 0.1 <= P["want_far"] <= 1 and 0.1 <= P["want_near"] <= 1 and 0 <= P["rest_deg"] <= 30 and all(1 <= P[v] <= 30 for v in ("swing_vel", "fast_vel", "back_vel", "near_vel"))):
        raise ValueError("settle 0.5~5, meas 0.2~3, dz 0~30, tol 0~50, j5_g 0.05~2, step_max 0~4, want_far·want_near 0.1~1, rest_deg 0~30, chunk_k 0~1, 속도 1~30")
    return P


def ask_angle(n, rec, lo_ok, hi_ok, rem, w_now, last):
    """manual: 이번에 기울일 각도를 물음 -> (각도, 직접 넣었는지). q 면 (None, False). last = (지난 각도, 나온 g) 또는 None"""
    print(f"   [{n}번째 붓기] 남은 {rem:.0f} g" + ("" if w_now is None else f" | 병 약 {w_now:.0f} g")
          + (f" | 지난번 {last[0]:.1f}° 에서 {last[1]:+.0f} g" if last else "") + f" | 추천 {rec:g}°", flush=True)
    while True:
        try:
            s = input(f"      받는 병을 제자리에 놓고 손을 뺀 뒤, 각도({lo_ok:g}~{hi_ok:g}) 넣고 Enter / 그냥 Enter = 추천 {rec:g}° / q = 끝: ")
        except EOFError:
            return None, False
        s = s.strip().lower().replace("°", "")
        if s == "q":
            return None, False
        if s == "":
            return rec, False
        try:
            d = float(s)
        except ValueError:
            print("   숫자, Enter, q 중 하나로", flush=True)
            continue
        if lo_ok <= d <= hi_ok:        # nan 도 여기서 걸러짐
            return round(d, 2), True
        print(f"   {s}° 는 범위 밖. {lo_ok:g}~{hi_ok:g}° 로 다시 넣어 주세요", flush=True)


DEEP_STEP = 2.0         # deep: 지금까지 간 가장 깊은 각도보다 한 번에 이만큼(°)만 더
DEEP_CHUNK = 100.0      # deep: 안전장치 (g). 12-15 20:23 실제: 30~50 g 이면 움직일 때 Fz 흔들림에 2~7 회 모두 걸림 (6 회는 0 g 인데 멈춤)
DEEP_LIN = 15.0         # deep: 더 세울 때 손끝 속도 (mm/s)
DEEP_BACK = 40.0        # deep: 돌아올 때 손끝 속도 (mm/s)
DEEP_UP = 20.0          # deep: 재기 전에 올라갔다 내려오는 높이 (mm)
MOUTH_L, MOUTH_R = 126.25, 25.0   # 잡은 점 ~ 병 입구 거리, 입구 반지름 (mm)


def _lip(pos, c):
    """pos(세운 자세, posx) 에서 C 를 c° 돌렸을 때 잡은 점에서 본 병 입구의 가장 낮은 점 (베이스 기준 mm)"""
    a, b, g = (math.radians(v) for v in pos[3:6])

    def rot(g):
        ca, sa, cb, sb, cg, sg = math.cos(a), math.sin(a), math.cos(b), math.sin(b), math.cos(g), math.sin(g)
        return [[ca * cb * cg - sa * sg, -ca * cb * sg - sa * cg, ca * sb],
                [sa * cb * cg + ca * sg, -sa * cb * sg + ca * cg, sa * sb],
                [-sb * cg, sb * sg, cb]]
    up = rot(g)[2]                                        # 세운 자세에서 병 축(위)을 툴 기준으로
    ax = [sum(m * u for m, u in zip(row, up)) for row in rot(g + math.radians(c))]
    d = [ax[2] * ax[0], ax[2] * ax[1], ax[2] * ax[2] - 1.0]   # 입구 면 안에서 가장 아래쪽
    n = math.sqrt(sum(v * v for v in d)) or 1.0
    return [MOUTH_L * u + MOUTH_R * v / n for u, v in zip(ax, d)]


def deep_pose(pos, c, hi0):
    """c° 기울인 자세. hi0 까지는 C 만 돌리고, 넘으면 입구 아래 끝이 hi0 때 자리에 있게 손끝을 옮김 (최대 3 mm 더 띄움)"""
    x = list(pos[:5]) + [pos[5] + c]
    if c > hi0:
        x[:3] = [v + p - q for v, p, q in zip(x[:3], _lip(pos, hi0), _lip(pos, c))]
        x[2] += min(3.0, 0.5 * (c - hi0))
    return x


def deep_next(n, pick, stop, cut, gain, rem, first):
    """더 세우기에서 n 번째(2~) 추천 각도와 까닭. pick: 지난번 고른 각도, stop: 실제 멈춘 각도, cut: 안전장치로 멈춤,
    gain: 지난번 나온 g, rem: 남은 g, first: start 각도(없으면 None)
    (12-15 20:23 실제, 300 g 병 저울: 135° 70 g -> 133° 15 g -> 134° 12, 1 g -> 136.5° 10 g. 자갈이 줄수록 더 세워야 나옴)"""
    if cut and stop < pick - 1.0:
        return pick, "지난번 도중에 멈춰 같은 각도로 다시"
    if n > 2 and gain > rem + 10.0:
        return pick - 0.5, f"지난번 {gain:.0f} g 이 남은 양보다 많아 -0.5°"
    if first and n == 2:
        return pick + 0.5, "2 회 +0.5°"
    if first and n == 3:
        return pick + 1.0, "3 회 +1°"
    if gain >= 10.0:
        return pick, f"지난번 {gain:.0f} g -> 그대로"
    up = 1.0 if first else DEEP_STEP
    return pick + up, f"지난번 {gain:.0f} g (10 g 미만) -> +{up:g}°"


def check_deep(dr, pos, hi0, deep):
    """hi0 ~ deep° 를 컨트롤러의 ikin/fkin 으로 검사 (움직이지 않음). 갈 수 있으면 None, 아니면 까닭"""
    from DR_common2 import posj, posx
    q_prev = [float(v) for v in dr.get_current_posj()]
    sol, first = int(dr.get_solution_space(posj(q_prev))), True
    cs = [hi0 + (deep - hi0) * i / 5 for i in range(6)]
    for c in cs:
        x = deep_pose(pos, c, hi0)
        q = [float(v) for v in dr.ikin(posx(x), sol, dr.DR_BASE)]
        q = [v + 360.0 * round((p - v) / 360.0) for v, p in zip(q, q_prev[:5] + [q_prev[5] + (c if first else 0.0)])]
        back = dr.fkin(posj(q), dr.DR_BASE)
        if pos_gap(back, x) > POS_TOL or rot_gap(back, x) > ROT_TOL:
            return f"{c:.1f}° 에 도달할 수 없음"
        for j, (v, lim) in enumerate(zip(q, pour_move.JOINT_LIMIT), 1):
            if abs(v) > lim:
                return f"{c:.1f}° 에서 J{j} {v:.1f}° 가 한계 ±{lim:g}° 를 넘음"
        if abs(q[4]) < pour_move.WRIST_MIN:
            return f"{c:.1f}° 가 손목 특이점 근처 (J5 {q[4]:.1f}°)"
        ref = q_prev[:5] + [q_prev[5] + c] if first else q_prev
        if max(abs(v - p) for v, p in zip(q, ref)) > pour_move.STEP_JUMP:
            return f"{c:.1f}° 에서 팔 모양이 바뀜"
        q_prev, first = q, False
    return None


def move_stop(node, mode=2):
    """dsr_controller2 의 motion/move_stop (2 = 부드럽게 멈춤). 움직이는 중 바로 세울 때. 성공 True"""
    from dsr_msgs2.srv import MoveStop
    cli = node.create_client(MoveStop, "dsr_controller2/motion/move_stop")
    try:
        if not cli.wait_for_service(timeout_sec=1.0):
            return False
        fut = cli.call_async(MoveStop.Request(stop_mode=mode))
        rclpy.spin_until_future_complete(node, fut, timeout_sec=2.0)
        return bool(fut.done() and fut.result() and fut.result().success)
    finally:
        node.destroy_client(cli)


def run_target(node, auto, log, bottles, goals, P, ask=False, bottle_g=None, sig_id="", scale=True, manual=False, deep=None, start=None, **move_kw):
    """bottles 를 차례로 잡아 goals[병] g (자갈) 만큼 붓고 제자리에 놓음. 병마다 결과 dict 를 돌려줌.
    scale: 받는 쪽이 80 g 병이고 저울이 있음 (혼자 실행). False 면 저울 어림을 안 띄우고 ask 도 안 함
    manual: 매번 저울 값과 다음 각도를 물음 (혼자 실행에서만)
    deep: 각도를 주면 hi 보다 더 깊이(이 각도까지) 입구를 제자리에 두고 세움. manual 일 때만. start: 첫 회 추천 각도
    오류가 나도 그때까지 결과는 log.target_res 에 남음. move_kw 는 pour_move.run 으로 (from_here, to_home)"""
    res = log.target_res = {}
    pub = None
    if os.environ.get("LABPER_RECORD", "1") != "0":
        from std_msgs.msg import String
        pub = node.create_publisher(String, "/labper/probe", 100)
    S, tol = P["settle"], P["tol"]

    def probe(dr, line, force, pos, tilted, real, log):
        from DR_common2 import posx
        name = getattr(log, "pouring", bottles[0])
        goal = goals[name]
        lift = getattr(log, "robot_fixed", {}).get(name)
        if not real:
            if not VIRTUAL_DEMO:
                raise RuntimeError("가상 로봇에서는 힘을 못 읽어 시험할 수 없음")
            # 가상 시연 (LABPER_VIRTUAL_DEMO=1 일 때만, 12-16 사용자 요청 GIF): 힘을 못 읽으니 측정 없이 처음 깊이까지 한 번 기울였다 세움.
            # 부은 양은 잰 값이 아님 -> 기록은 저장하지 않음 (save_bottle)
            hi_d = min(P["hi"], hi_start_for(lift) + goal_shift(goal, lift))
            print(f"   [가상 시연] 힘 측정 없이 {hi_d:g}° 까지 기울였다 세움 (부은 양은 재지 않음)", flush=True)
            line(pos[:5] + [pos[5] + hi_d], [POUR_SLOW, 15])
            time.sleep(2.0)
            line(list(pos), [POUR_SLOW, 15])
            res[name] = {"est": None, "angle": 0.0, "why": "[가상 시연] 측정 없음", "steps": 1, "goal": goal, "hi_start": hi_d, "lo": None}
            return
        # 충돌로 멈췄다가 복구해 이 단계를 다시 하면(collision.step) 처음부터가 아니라 이어서 부음 (12-14 사용자):
        # 멈추기 전의 0° 기준(J5)·기울기 기준·깊이를 그대로 써서, 멈추는 동안 쏟아진 양까지 다시 재고 이어 감
        prev = res.get(name) or {}
        resume = prev.get("tq_ref") is not None
        hi_n = prev["hi_n"] if resume else (P["hi_start"] or min(P["hi"], hi_start_for(lift) + goal_shift(goal, lift)))
        out = res[name] = prev if resume else {"est": None, "angle": None, "why": "", "steps": 0, "goal": goal, "hi_start": hi_n,
                                               "lo": lo_for(hi_n, P)}
        if not resume:
            print(f"   처음 깊이 {hi_n:g}°, {out['lo']:g}° 부터 천천히 (들 때 {'-' if lift is None else f'{lift:.0f}'} g, 목표 {goal:g} g 보정 {goal_shift(goal, lift):+g}°)", flush=True)
        t0, k = time.monotonic(), [0]
        j6_0 = prev["j6_0"] if resume else float(dr.get_current_posj()[5])
        state = {}
        db_id = f"target_{log.id}" + (f"_{name}" if len(bottles) > 1 else "")

        def read(phase):
            """힘(베이스) 다음 관절값, 응답 받은 뒤 돌아옴. 기록하고 (Fz g, 기울기) 반환. 못 읽으면 None"""
            try:
                f = dr.get_tool_force(dr.DR_BASE)
                q = dr.get_current_posj()
                if not (isinstance(f, (list, tuple)) and len(f) >= 3):
                    return None
            except Exception:
                return None
            fz, ang = float(f[2]) / G * 1000.0, float(q[5]) - j6_0
            k[0] += 1
            row = {"실행ID": log.id, "시각": datetime.datetime.now().strftime("%H:%M:%S.%f")[:-3], "목표(g)": goal, "lead(g)": 0,
                   "병 무게(g)": r2(bottle_g), "순서": k[0], "단계": f"{name} {phase}", "t(s)": r2(time.monotonic() - t0),
                   "기울기(deg)": r2(ang), "Fx(N)": round(float(f[0]), 3), "Fy(N)": round(float(f[1]), 3), "Fz(N)": round(float(f[2]), 3),
                   "빠진 양 추정(g)": ""}     # 칸은 예전 파일과 맞추려고 남김
            append_csv("pour_target.csv", row)
            try:                                       # 손목 관절 토크도 늘 같이 기록 (12-14 사용자)
                ext, jts = dr.get_external_torque(), dr.get_joint_torque()
                if isinstance(jts, (list, tuple)) and len(jts) >= 6:
                    state["jts"] = [float(x) for x in jts[:6]]
                trow = {"실행ID": log.id, "순서": k[0], "단계": row["단계"], "t(s)": row["t(s)"], "기울기(deg)": r2(ang), "Fz(g)": r2(fz)}
                for i in range(6):
                    trow[f"ext{i + 1}(Nm)"] = round(float(ext[i]), 4) if isinstance(ext, (list, tuple)) else ""
                for i in range(6):
                    trow[f"jts{i + 1}(Nm)"] = round(float(jts[i]), 4) if isinstance(jts, (list, tuple)) else ""
                append_csv("pour_target_torque.csv", trow)
            except Exception:
                pass
            if pub:
                try:
                    from std_msgs.msg import String
                    pub.publish(String(data=json.dumps({"run": sig_id, "id": log.id, "prog": "pour_target", "target": goal,
                                                        "bottle": name, "phase": phase, "t": row["t(s)"], "tilt": round(ang, 2),
                                                        "f": [round(float(v), 3) for v in f[:3]], "est_g": ""},
                                                       ensure_ascii=False)))
                except Exception:
                    pass
            return fz, ang

        def go(c_deg, phase, vel=POUR_SLOW, lin=POUR_SLOW, up=0.0):
            """붓기 위치에서 C 를 c_deg 만큼 기울인 자세까지 한 번에 움직이며 읽음. 도착은 위치를 직접 읽어 확인"""
            target_x = list(pos[:2]) + [pos[2] + up] + list(pos[3:5]) + [pos[5] + c_deg]
            acc = vel if vel <= POUR_SLOW else vel * 3                       # 빠르게 오갈 때(fast_vel·back_vel)는 가속을 크게
            if dr.amovel(posx(target_x), vel=[lin, vel], acc=[lin if lin <= POUR_SLOW else lin * 3, acc], ref=dr.DR_BASE) != 0:
                raise RuntimeError(f"{phase} 이동 명령 실패")
            ts = time.monotonic()
            while dr.check_motion() == 0 and time.monotonic() - ts < 2.0:
                time.sleep(0.02)
            done = 0
            while done < 3:
                if dr.check_motion() == 0:
                    done += 1
                    time.sleep(0.05)
                    continue
                done = 0
                read(phase)
                time.sleep(READ_DT)
            if dr.get_robot_state() != 1:
                raise RuntimeError(f"{phase} 중 로봇이 멈춤: 펜던트 알람 확인")
            now = dr.get_current_posx(dr.DR_BASE)[0]
            if pos_gap(now, target_x) > POS_TOL or rot_gap(now, target_x) > ROT_TOL:
                line(target_x, [POUR_SLOW, POUR_SLOW])

        def say(txt):
            print(txt, flush=True)

        def mean_fz(phase):
            """멈춘 채 settle 초 기다린 뒤 meas 초 Fz 평균 (g). 관절 토크 평균은 state["tq_mean"]"""
            end = time.monotonic() + S
            while time.monotonic() < end:
                read("기다림 " + phase)
                time.sleep(READ_DT)
            vals, tqs, end = [], [], time.monotonic() + P["meas"]
            while time.monotonic() < end:
                state["jts"] = None
                v = read("재기 " + phase)
                if v:
                    vals.append(v[0])
                    if state.get("jts"):
                        tqs.append(state["jts"])
                time.sleep(READ_DT)
            if not vals:
                raise RuntimeError("힘을 못 읽음")
            # 튀는 값에 덜 흔들리게 위아래 20 % 씩 버린 평균 (12-14 저녁 사용자: 흔들림 줄이기)
            state["tq_mean"] = [trim_mean([t[i] for t in tqs]) for i in range(6)] if tqs else None
            return trim_mean(vals)

        def same_way(phase):
            """deep: 똑바로 올라갔다 내려옴. 기준 잴 때와 붓고 잴 때 J1~J5 가 같은 방향에서 들어오게 (12-15 J5 이력)"""
            if deep_to:
                go(0.0, f"올리기 {phase}", lin=20.0, up=DEEP_UP)
                go(0.0, f"내리기 {phase}", lin=20.0)

        lo, hi = out["lo"], P["hi"]
        hi0, deep_to = hi, None                                # hi0: J6 만으로 기울이는 끝. deep_to: 더 세울 끝 (None = 안 함)
        if deep:
            if resume and rot_gap(dr.get_current_posx(dr.DR_BASE)[0], pos) > hi0:
                go(hi0, "이어서 입구 자리로", P["back_vel"], lin=DEEP_BACK)   # 더 세운 채 멈췄으면 왔던 길로
            if resume:
                go(0.0, "이어서 세우기", P["back_vel"])
            bad = check_deep(dr, pos, hi0, deep)
            if bad:
                say(f"   !! 더 세우기를 끔: {bad} -> {hi0:g}° 까지만")
            else:
                deep_to = deep
                say(f"   더 세우기 켬: {deep:g}° 까지 관절 검사 통과 (깔때기·옆 병과 부딪힘은 검사 안 함, 비상정지에 손)")
        first_deg = start if deep_to else None                 # 더 세우기가 꺼졌으면 start 도 안 씀
        deepest = prev.get("deepest", hi0) if resume else max(hi0, (first_deg or 0.0) - DEEP_STEP)   # 지금까지 실제로 간 가장 깊은 각도
        man_rows = []                                          # manual: 이번 병에서 (각도, 저울로 잰 나온 양, 안전장치 걸림)
        sc_prev = None if resume else EMPTY_G                  # manual: 바로 앞 회차의 저울 값. 모르면 None (그 회차 나온 양은 비워 둠)
        last_sc = None                                         # 지난번 넣은 저울 값 (잘못 친 값 막기)
        if resume:
            tq_ref, lo_ref, adj, n = prev["tq_ref"], prev["lo_ref"], prev["adj"], prev["steps"]
            go(0.0, "이어서 0", P["back_vel"])                # 기울어진 채 멈췄을 수 있음 -> 0° 로 돌아와 다시 잼
            if deep_to:
                same_way("이어서")
                go(P["rest_deg"] or 10.0, "이어서 고르기")
                go(0.0, "이어서 고르기 0", P["back_vel"])
            est_fz = mean_fz("이어서 0°") - lo_ref
            tq = state.get("tq_mean")
            est = (P["j5_g"] * 1000 * (tq[4] - tq_ref[4]) if (tq and tq_ref) else est_fz) + adj
            say(f"   이어서 붓기: 지금까지 자갈 {est:.0f} g (멈추기 전 {prev.get('est') or 0:.0f} g) / 목표 {goal:.0f} g")
            out["est"] = est
        else:
            est, adj, n = 0.0, 0.0, 0                          # adj: 저울 값을 넣으면 로봇 추정을 저울에 맞춘 차이 (12-14 15:23)
            same_way("기준")
            go(P["rest_deg"] or 10.0, "기준 10")
            go(0.0, "기준 0", P["back_vel"])
            lo_ref = mean_fz("0° 기준")                      # 재는 기준: 10° 에서 돌아와 0° 에 멈춤 (매번 돌아오는 방향과 같음)
            tq_ref = state.get("tq_mean")
            if not tq_ref:
                say("   !! 0° 기준: 손목 토크 못 읽음 -> Fz 로")
            out.update(tq_ref=tq_ref, lo_ref=lo_ref, j6_0=j6_0, adj=adj, hi_n=hi_n)
        est_prev, keep_depth = est, resume                    # 이어서 할 때 첫 번은 멈추기 전 깊이 그대로
        w0 = lift if lift else 430.0                          # 들 때 병 무게 (못 쟀으면 오늘 A 병 평균)
        bias, prev_d, prev_cut, gain = out.get("bias", 0.0), hi_n, True, 0.0
        while est < goal - tol:
            n += 1
            out["steps"] = n
            last_pick = hi_n                                  # 지난번 고른 각도 (deep_next 가 씀)
            if deep_to:
                hi = round(min(deep_to, deepest + DEEP_STEP), 2)
            near = n > 1 and goal - est <= P["near_g"]
            notes = []                                        # 이번 깊이를 정한 까닭 (회차 끝 한 줄에 같이 찍음)
            # 깊이 = 오늘 데이터로 맞춘 식 (12-14 21 시 사용자: "많이 필요하면 많이, 적게 필요하면 적게", 이전 데이터 분석해서)
            #   나오는 양(g) ≈ k(병 무게) x (깊이 - th0(병 무게)) + bias   (위 model_g)
            #   -> 바라는 양이 나오는 깊이를 거꾸로 풀어 씀. bias 는 이번 병에서 식과 실제의 차이 (회차마다 반씩 따라감)
            #   바라는 양 = 남은 양 x want_far (near_g 넘게 남음) / 남은 양 x want_near (근처)
            rem = goal - est
            want = rem * (P["want_near"] if near else P["want_far"])
            if n > 1 and not keep_depth:
                gain = est - est_prev
                if not prev_cut:   # 끝까지 간 회차만 식과 비교 (도중에 멈춘 회차는 자갈이 나오기 전에 돌아와 식을 틀리게 만듦, 12-14 21:20)
                    bias = 0.5 * bias + 0.5 * (gain - model_g(prev_d, w0 - est_prev))
            fine = n > 1 and rem <= P["safe_from"]
            if fine and not keep_depth:
                # 조금 남음(safe_from 이하, 안전장치 없음): 식 안 쓰고 지난번 실제로 간 각도에서 fine_step 씩만 (12-14 21:20 실제:
                #  병 325 g 남은 20 g 에서 식+보정이 127° 로 보내 한 번에 +43 g, 목표 120 -> 143 g. 125.5° 까지는 3~7 g 이던 병)
                if gain >= want:
                    step = -P["fine_step"]
                    notes.append(f"지난번 {gain:.0f} g >= 바라는 {want:.0f} g -> {step:+g}°")
                else:
                    step = P["fine_step"]
                    notes.append(f"바라는 {want:.0f} g -> {step:+g}°")
                hi_n = round(min(hi, max(lo + 4.0, prev_d + step)), 2)
            elif not keep_depth and not (n == 1 and P["hi_start"]):   # hi_start 를 주면 첫 회는 그 깊이
                w_now = w0 - est
                d_new = depth_for(want - bias, w_now)
                if n > 1:
                    d_new = min(hi_n + P["step_max"], max(hi_n - P["step_max"], d_new))   # 한 번에 너무 크게 안 바꿈
                hi_n = round(min(hi, max(lo + 4.0, d_new)), 2)
                notes.append(f"바라는 {want:.0f} g (병 {w_now:.0f} g, 보정 {bias:+.0f} g)")
            if n == 1 and first_deg and not resume:
                hi_n, notes = min(hi, first_deg), [f"첫 각도 start={first_deg:g}°"]
            if deep_to and n > 1 and not keep_depth and last_pick > hi0:
                d_new, why_deep = deep_next(n, last_pick, prev_d, prev_cut, est - est_prev, rem, first_deg)
                hi_n, notes = round(min(hi, max(hi0, d_new)), 2), [why_deep]
            rec, typed = hi_n, False                          # 추천 각도, 직접 넣었는지
            if manual:
                hi_n, typed = ask_angle(n, rec, round(lo + 4.0, 2), hi, rem, w0 - est, (prev_d, est - est_prev) if n > 1 and not keep_depth else None)
                if hi_n is None:
                    n -= 1
                    out["steps"], out["why"] = n, f"사용자가 {n} 번째 뒤 끝냄"
                    break
                if typed:
                    notes = [f"직접 넣음 (추천 {rec:g}°)"]
            est_prev, keep_depth = est, False
            out["hi_n"], out["bias"] = hi_n, bias
            v_down = min(P["swing_vel"], P["near_vel"]) if near else P["swing_vel"]
            go(lo, f"기울이기 {n} 0->{lo:g}", P["fast_vel"])
            d_n = hi_n
            is_deep = bool(deep_to) and d_n > hi0              # 이번에 hi0 보다 더 세움
            part1 = hi0 if is_deep else d_n                    # J6 로만 가는 곳까지
            if dr.amovel(posx(pos[:5] + [pos[5] + part1]), vel=[POUR_SLOW, v_down],
                         acc=[POUR_SLOW, v_down * 3], ref=dr.DR_BASE) != 0:
                raise RuntimeError("내려가기 명령 실패")
            ts, trig, k_loop, part2 = time.monotonic(), None, 0, False
            deep_vals, deep_base = [], None                    # 더 세우는 동안의 Fz 기준
            chunk = max(P["chunk"], P["chunk_k"] * (goal - est)) if P["chunk"] and goal - est > P["safe_from"] else 0.0   # 이번 회차 안전장치 (g)
            # 근처(near_g 이하 남음)에선 도중 멈춤 안 씀 (12-14 21:15 실제: 남은 양 8~15 g 기준이 움직일 때 Fz 흔들림 안에 있어
            #  4~6 회가 121~123° 에서 잘못 멈춰 0~1 g). 근처는 깊이를 조금씩 바꾸고 매번 0° 에서 잼
            # (쏟아짐 규칙 '0.3 초에 flow_g 넘게 늘면 멈춤' 은 12-14 저녁 사용자 요청으로 없앰. 21:02 실제: 깊은 각도에선
            #  진짜로 흐르기 시작하자마자 걸려 2 회 126.5° 목표가 123.7° 에서 멈춤 +5 g. 이제 안전장치만 봄)
            if is_deep:
                chunk = DEEP_CHUNK                             # 더 세울 때는 남은 양과 상관없이 늘 이 값으로 켬
            base_c, base_vals = None, []
            while True:
                k_loop += 1
                v = read(f"내려가기 {n}")
                now = time.monotonic() - ts
                if v:
                    fz, a_now = v
                    # 멈춰 있다 움직이기 시작하면 Fz 가 약 +100 g 바뀜 -> 처음 0.5 초는 안 봄 (12-14)
                    # 이번 회차 기준 = 0.5 초 뒤 lo+1 ~ lo+3° (자갈 안 나오는 곳) 움직이는 중 Fz 평균
                    if now >= 0.5 and base_c is None:
                        if a_now <= lo + 3.0:
                            base_vals.append(fz)
                        else:
                            base_c = sum(base_vals) / len(base_vals) if base_vals else fz
                    if part2:
                        # 여러 관절이 같이 움직이면 자갈이 안 나와도 Fz 가 약 -230 g 밀림 (12-15 20:03 실제, 127.8° 저울 4 g)
                        # -> 출발 0.4~0.7 초 평균을 새 기준으로, 그때부터 늘어난 양만 봄
                        if 0.4 <= now < 0.7:
                            deep_vals.append(fz)
                        elif now >= 0.7 and deep_base is None:
                            deep_base = sum(deep_vals) / len(deep_vals) if deep_vals else fz
                    ref_fz = deep_base if part2 else base_c
                    if ref_fz is not None:
                        d = fz - ref_fz
                        # 움직이는 중 Fz 로는 목표 판단 안 함 (12-14 14:40: 119.7° 에서 "260 g >= 목표" 로 잘못 멈춤)
                        if chunk and d >= chunk:              # 도중 멈춤은 안전장치 하나만
                            trig = f"이번에 +{d:.0f} g >= {chunk:.0f} g"
                    if trig or (not is_deep and a_now >= d_n - 0.05):
                        break
                if k_loop % 5 == 0 and dr.check_motion() == 0:
                    if not is_deep or part2:
                        break
                    if dr.get_robot_state() != 1:
                        raise RuntimeError("기울이는 중 로봇이 멈춤: 펜던트 알람 확인")
                    now_x = dr.get_current_posx(dr.DR_BASE)[0]
                    if pos_gap(now_x, pos) > POS_TOL or abs(rot_gap(now_x, pos) - hi0) > ROT_TOL:
                        if now > 60.0:
                            raise RuntimeError(f"{hi0:g}° 에 도착하지 못함")
                        continue                               # 아직 출발 전이거나 가는 중
                    part2 = True                               # hi0 도착 -> 입구를 제자리에 두고 더 세움
                    if dr.amovel(posx(deep_pose(pos, d_n, hi0)), vel=[DEEP_LIN, v_down],
                                 acc=[DEEP_LIN * 2, v_down * 3], ref=dr.DR_BASE) != 0:
                        raise RuntimeError("더 세우기 명령 실패")
                    ts = time.monotonic()
                time.sleep(0.02)
            if trig and not move_stop(node, 1):
                raise RuntimeError("움직이는 중 멈추기 실패")
            t_end = time.monotonic() + 1.5
            while dr.check_motion() != 0 and time.monotonic() < t_end:
                read(f"멈춤 {n}")
                time.sleep(READ_DT)
            a_stop = float(dr.get_current_posj()[5]) - j6_0
            if part2:                                          # 여러 관절이 같이 움직여 J6 만으로는 각도를 모름 -> 자세로
                a_stop = rot_gap(dr.get_current_posx(dr.DR_BASE)[0], pos)
                deepest = out["deepest"] = max(deepest, a_stop)
                go(hi0, f"입구 자리로 {n}", P["back_vel"], lin=DEEP_BACK)   # 왔던 길 그대로
            prev_d, prev_cut = a_stop, bool(trig)
            go(0.0, f"돌아오기 {n}", P["back_vel"])
            same_way(f"{n}")
            if P["rest_deg"]:
                # 기준(0° 기준 잼)과 같은 자세 이력으로 재기: rest_deg 기울였다 0° (12-14 저녁: 깊이 기울였다 바로 세운 채 재면
                # 자갈이 입구 쪽에 남아 판단이 저울보다 평균 13 % 많고 회차마다 ±10 g 흔들림, 흘림 없음 사용자 확인)
                go(P["rest_deg"], f"고르기 {n}", P["back_vel"])
                go(0.0, f"고르기 0 {n}", P["back_vel"])
            est_fz = mean_fz(f"0° {n}") - lo_ref
            tq = state.get("tq_mean")
            d5 = 1000 * (tq[4] - tq_ref[4]) if (tq and tq_ref) else None
            est_j5 = None if d5 is None else P["j5_g"] * d5
            used_j5 = est_j5 is not None
            if not used_j5:
                say("   !! 손목 토크를 못 읽어 이번엔 Fz 로 판단")
            est = (est_j5 if used_j5 else est_fz) + adj
            why = "" if not trig else " 안전장치" if trig.startswith("이번에") else " 쏟아짐"
            say(f"   {n:2d}번 {d_n:5.1f}°" + (f" -> {a_stop:5.1f}° 에서 멈춤({why.strip()})" if trig else "             ")
                + f" | {est - est_prev:+4.0f} g, 자갈 {est:4.0f} / {goal:.0f} g"
                + (" | " + ", ".join(notes) if notes else "") + ("" if used_j5 else " | J5 못 읽음 -> Fz"))
            srow = {"실행ID": log.id, "단계": n, "끝 각도(deg)": r2(d_n), "멈춘 각도(deg)": r2(a_stop),
                    "판단(g)": r2(est), "판단 기준": "j5" if used_j5 else "fz",
                    "손목 추정(g)": r2(est_j5), "Fz 빠진 양(g)": r2(est_fz), "Fz 변화(N)": round(est_fz * G / 1000, 4)}
            for j in (4, 5, 6):
                srow[f"J{j} 변화(mNm)"] = r2(1000 * (tq[j - 1] - tq_ref[j - 1])) if (tq and tq_ref) else ""
            srow["받는 병 저울(g)"], srow["저울 부은 양(g)"] = "", ""
            ans = ""
            est_robot = est                                   # 저울로 맞추기 전 로봇 판단
            if scale and (manual or (ask and est < goal - tol)):              # 사용자 요청 (12-14): 한 번 붓고 잰 뒤 저울 입력 / Enter 로 다음 붓기
                while True:
                    try:
                        ans = input(f"      목표 저울 {goal + EMPTY_G:.0f} g. 저울 값(병 포함) 넣고 Enter / 그냥 Enter = {'저울 없이 다음' if manual else '다음 붓기'} / q = 끝: ").strip().lower()
                    except EOFError:
                        ans = "q"
                    if ans in ("", "q"):
                        break
                    try:
                        sc = float(ans)
                    except ValueError:
                        print("   숫자, Enter, q 중 하나로", flush=True)
                        continue
                    # 잘못 친 값 막기 (12-14: 125645 "155155", 150113 "992" 로 바로 끝나 버림)
                    hi_ok = max(last_sc or 0.0, est + EMPTY_G) + 80.0
                    if not (70.0 <= sc <= hi_ok) or (last_sc is not None and sc < last_sc - 10.0):
                        print(f"   {sc:g} g 이 맞나요? 지난 값({'-' if last_sc is None else f'{last_sc:g}'} g)·로봇 추정({est + EMPTY_G:.0f} g) 과 너무 다름. "
                              f"다시 넣어 주세요 (70~{hi_ok:.0f} g)", flush=True)
                        continue
                    last_sc = sc
                    srow["받는 병 저울(g)"], srow["저울 부은 양(g)"] = r2(sc), r2(sc - EMPTY_G)
                    say(f"      저울 자갈 {sc - EMPTY_G:.0f} g | 로봇과 차이 {est - (sc - EMPTY_G):+.0f} g -> 저울 값으로 맞춤")
                    adj += (sc - EMPTY_G) - est                # 이제부터 저울 값을 기준으로 (남은 양·깊이·끝내기)
                    out["adj"] = adj
                    est = sc - EMPTY_G
                    ans = ""
                    break
            append_csv("pour_target_steps2.csv", srow)
            if manual:
                sc_now = last_sc if srow["받는 병 저울(g)"] != "" else None
                got = None if sc_now is None or sc_prev is None else sc_now - sc_prev
                append_csv("pour_target_manual.csv", {
                    "실행ID": log.id, "병": name, "단계": n, "목표(g)": goal, "들 때 병(g)": r2(lift), "붓기 전 병(g)": r2(w0 - est_prev),
                    "붓기 전 남은 양(g)": r2(goal - est_prev), "추천 각도(deg)": r2(rec), "고른 각도(deg)": r2(d_n),
                    "직접 입력": "예" if typed else "아니오", "멈춘 각도(deg)": r2(a_stop), "안전장치": "예" if trig else "아니오",
                    "속도(deg/s)": v_down, "로봇 나온 양(g)": r2(est_robot - est_prev), "저울 총(g)": r2(sc_now), "저울 나온 양(g)": r2(got)})
                man_rows.append((a_stop, got, bool(trig)))
                sc_prev = sc_now
            out["est"], out["est_j5"], out["j5_mnm"] = est, est_j5, d5
            _, db_err = pour_db.save_step(db_id, {
                "step": n, "end_deg": srow["끝 각도(deg)"], "stop_deg": srow["멈춘 각도(deg)"], "est_g": srow["판단(g)"],
                "est_src": srow["판단 기준"], "est_j5_g": srow["손목 추정(g)"], "est_fz_g": srow["Fz 빠진 양(g)"],
                "j4_mnm": srow["J4 변화(mNm)"], "j5_mnm": srow["J5 변화(mNm)"], "j6_mnm": srow["J6 변화(mNm)"],
                "scale_g": srow["받는 병 저울(g)"], "scale_poured_g": srow["저울 부은 양(g)"]})
            if db_err:
                say(f"   (단계 db 기록 실패: {db_err})")
            if est >= goal - tol:
                out["why"] = "저울로 목표 도달" if srow["받는 병 저울(g)"] != "" else "목표 도달"
                break
            if ans == "q":
                out["why"] = f"사용자가 {n} 번째 뒤 끝냄"
                break
        if man_rows:
            say("   이번 병 정리 (멈춘 각도 -> 저울로 나온 양)")
            for i, (a, g, cut) in enumerate(man_rows, 1):
                say(f"     {i:2d}번 {a:5.1f}° -> " + ("모름 (이번이나 앞 회차 저울 값 없음)" if g is None else f"{g:+.0f} g") + (" (안전장치로 멈춤)" if cut else ""))
        out["angle"] = 0.0                                     # 매번 0° 로 돌아와 재므로 세운 각도는 0°
        if not out["why"].startswith("[swing]"):
            out["why"] = "[swing] " + (out["why"] or "목표 도달")
        print(f"   세우기: {out['why']} (빠진 양 {est:.0f} g)", flush=True)

    base_x = list(pour_move.POUR_X)
    pour_move.POUR_X = base_x[:2] + [base_x[2] + P["dz"]] + base_x[3:]     # 붓기 위치를 dz 올림 (pour_poses 가 읽음)
    try:
        pour_move.run(node, auto, log, bottles=bottles, tilt_probe=probe, lift_zero=True, **move_kw)
    finally:
        pour_move.POUR_X = base_x                                          # 다음 부분(닫기·섞기)이 바뀐 위치를 안 쓰게
        if pub:
            node.destroy_publisher(pub)
    return res


def save_bottle(log, name, r, P, started_at, auto, result, error, bottle_g=None, after=None, multi=False):
    """병 하나의 기록: pour_target_lift.csv, pour_target_runs.csv, pour.db (pour_runs)"""
    if VIRTUAL_DEMO:                                  # 가상 시연은 잰 값이 없어 기록·통계에 섞지 않음
        return
    after, r = after or {}, r or {}
    lift = getattr(log, "robot_fixed", {}).get(name)
    dtq = getattr(log, "robot_dtq", {}).get(name)
    if lift is not None:
        lrow = {"실행ID": log.id, "병 자리": name, "입력 병 무게(g)": r2(bottle_g), "Fz 보정 무게(g)": r2(lift),
                "Z 보정 전(g)": r2(log.robot_gz.get(name)), "XYZ 보정 전(g)": r2(log.robot_g.get(name)), "같은 자세 빈손": "예"}
        for j in range(6):
            lrow[f"J{j + 1} 변화(mNm)"] = r2(dtq[j]) if dtq else ""
        append_csv("pour_target_lift.csv", lrow)
    recv, est = after.get("recv"), r.get("est")
    label = (f"{r.get('goal', '-')}g +{P['dz']:g}mm swing{r.get('lo') or P['lo'] or 0:g}-{P['hi']:g} v{P['swing_vel']:g} chunk{P['chunk']:g} "
             f"deep{r.get('hi_start', '-')}")
    total = (datetime.datetime.now() - datetime.datetime.strptime(started_at, "%Y-%m-%d %H:%M:%S")).total_seconds()
    motion = sum(x[2] for x in log.rows if not multi or x[0] == name)
    path, saved = pour_db.save("target_" + log.id + (f"_{name}" if multi else ""), started_at, auto, result, error,
                               round(total, 2), round(motion, 2), {name.lower(): bottle_g}, after,
                               f"pour_target {name} {label}" + (" (통합 실행)" if multi else ""), r.get("angle"), POUR_SLOW, None,
                               log.robot_g.get("A"), log.robot_g.get("B"), CARRY, log.robot_gz.get("A"), log.robot_gz.get("B"),
                               extra={"est_src": "j5", "j5_g": P["j5_g"], "j5_off": 0, "est_g": r2(est),
                                      "est_j5_g": r2(r.get("est_j5")), "j5_mnm": r2(r.get("j5_mnm")),
                                      "lift_j5_mnm": r2(dtq[4]) if dtq else None})
    print(f"   {name} 무게 기록: {path}" if path else f"   {name} 무게 기록 실패: {saved}", flush=True)
    append_csv("pour_target_runs.csv", {
        "실행ID": log.id, "날짜": started_at, "결과": result, "오류": error, "목표(g)": r.get("goal"), "lead(g)": 0,
        "start(deg)": r.get("hi_start", ""), "step(deg)": P["step_max"],
        "settle(s)": P["settle"], "meas(s)": P["meas"], "dz(mm)": P["dz"], "병 무게(g)": r2(bottle_g),
        "세운 각도(deg)": r2(r.get("angle")), "계단 수": r.get("steps", 0), "세울 때 빠진 양(g)": r2(est), "세운 이유": r.get("why", ""),
        "받는 병(g)": r2(recv), "저울 부은 양(g)": r2(None if recv is None else recv - EMPTY_G)})


def run_full(node, auto, log, goals, P, sig_id="", **move_kw):
    """full_process 의 붓기: goals = {"A": 자갈 g, "B": 자갈 g} 순서대로 붓기. 묻는 것 없음. 끝나면(오류여도) 병마다 기록"""
    started_at = datetime.datetime.now().strftime("%Y-%m-%d %H:%M:%S")
    bottles, result, error = "".join(goals), "오류", ""
    try:
        run_target(node, auto, log, bottles, goals, P, sig_id=sig_id, scale=False, **move_kw)
        result = "완료"
    except (KeyboardInterrupt, EOFError):
        result, error = "중단", "Ctrl+C"
        raise
    except Exception as e:
        error = str(e)
        raise
    finally:
        res = getattr(log, "target_res", {})
        for name in bottles:
            lift, r = getattr(log, "robot_fixed", {}).get(name), res.get(name, {})
            if lift is None and not r:
                continue
            est = r.get("est")
            print(f"   {name}: 들 때 {'-' if lift is None else f'{lift:.0f}'} g | 부은 양(J5) "
                  f"{'-' if est is None else f'{est:.0f}'} g / 목표 {goals[name]:g} g", flush=True)
            try:
                save_bottle(log, name, r, P, started_at, auto, result, error, multi=True)
            except Exception as e:
                print(f"   {name} 기록 실패: {e}", flush=True)


def main():
    args = sys.argv[1:]
    auto, ask, manual = "auto" in args, "ask" in args, "manual" in args
    opts = dict(a.split("=", 1) for a in args if "=" in a)
    usage = ("쓰는 법: pour_target target=200 [auto] [ask|manual [deep=140 [start=135]]] [bottle=A|B] [target_is=total|gravel] [hi_start=자동] [tol=5] "
             f"[그 밖에 {' '.join(k for k in DEFAULTS if k not in ('hi_start', 'tol'))}]")
    BT = opts.pop("bottle", "A").upper()    # 붓는 병 자리
    target_is = opts.pop("target_is", "total")
    deep = opts.pop("deep", None)           # 더 세우기 끝 각도
    start = opts.pop("start", None)         # 더 세우기 첫 회 각도
    for k in IGNORED:
        opts.pop(k, None)
    if BT not in ("A", "B") or target_is not in ("total", "gravel") or "target" not in opts \
            or any(a not in ("auto", "ask", "manual") and "=" not in a for a in args):
        sys.exit(usage)
    try:
        target = float(opts.pop("target"))
        P = parse_params(opts)
        if deep is not None:
            deep = float(deep)
            if not manual or not (P["hi"] < deep <= 145) or P["hi"] > 126 or P["dz"] != DEFAULTS["dz"]:
                raise ValueError("deep 은 manual 과 같이, hi(125.8) 보다 크고 145 이하. hi 는 126 이하, dz 는 기본값")
        if start is not None:
            start = float(start)
            if deep is None or not (P["hi"] < start <= deep):
                raise ValueError("start 는 deep 과 같이, hi(125.8) 보다 크고 deep 이하")
    except ValueError as e:
        sys.exit(usage + f"  ({e})")
    if opts:
        sys.exit(usage + f"  (모르는 옵션: {', '.join(opts)})")
    goal = target - (EMPTY_G if target_is == "total" else 0.0)
    if not (10 <= goal <= 320):
        sys.exit(usage + "  (자갈 목표 10~320 g, total 이면 target 90~400)")
    print(f"목표량 붓기: {BT} 병, 목표 {target:g} g" + (" (저울 총 무게)" if target_is == "total" else " (자갈)")
          + " | 처음 깊이 " + (f"{P['hi_start']:g}°" if P["hi_start"] else "들 때 무게로") + f", tol {P['tol']:g} g", flush=True)
    try:
        s = input("붓는 병 무게(g, 병 포함)를 입력 (모르면 그냥 Enter, 취소 Ctrl+C): ").strip().replace(",", "")
        bottle_g = float(s) if s else None
    except (KeyboardInterrupt, EOFError, ValueError) as e:
        print(f"\n취소 ({'숫자가 아님' if isinstance(e, ValueError) else 'Ctrl+C'})", flush=True)
        sys.exit(1)

    started_at = datetime.datetime.now().strftime("%Y-%m-%d %H:%M:%S")
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    node = rclpy.create_node("pour_target", namespace=ROBOT_ID)
    DR_init.__dsr__node = node
    log = RunLog(auto, prefix="target_")
    sig = run_signal.RunSignal("pour_target").start()
    result, error, code = "오류", "", 1
    try:
        run_target(node, auto, log, BT, {BT: goal}, P, ask=ask, manual=manual, deep=deep, start=start, bottle_g=bottle_g, sig_id=sig.run_id)
        result, code = "완료", 0
    except (KeyboardInterrupt, EOFError):
        print("\n중단", flush=True)
        result, error = "중단", "Ctrl+C"
        stop_robot(node)
    except Exception as e:
        print(f"\n오류로 멈춤: {e}", flush=True)
        error = str(e)
        stop_robot(node)
    finally:
        log.end(result)
        sig.stop(result)
        r = getattr(log, "target_res", {}).get(BT, {})
        est = r.get("est")
        print(f"결과: {result} {error} | 목표 {target:g} g, 빠진 양 {'-' if est is None else f'{est:.0f} g'}, "
              f"붓기 {r.get('steps', 0)} 번 | 기록: {LOG_DIR}/pour_target.csv", flush=True)
        lift = getattr(log, "robot_fixed", {}).get(BT)
        if lift is not None:
            print(f"   들 때 로봇이 잰 병 무게 {lift:.0f} g" + ("" if bottle_g is None else
                  f" | 입력한 병 무게 {bottle_g:g} g, 차이 {lift - bottle_g:+.0f} g"), flush=True)
        try:
            after = pour_db.ask_weights("붓기 후", ("recv",))
        except (KeyboardInterrupt, EOFError):
            after = {}
        recv = after.get("recv")
        if recv is not None:
            poured = recv - EMPTY_G
            print(f"   저울로 부은 양 {poured:.0f} g (받는 병 - 빈 병 80 g) | 목표와 차이 "
                  + (f"{recv - target:+.0f} g (저울 총 {recv:.0f} g / 목표 {target:g} g)" if target_is == "total" else f"{poured - target:+.0f} g")
                  + ("" if est is None else f" | 세운 뒤 더 나온 양(어림) {poured - est:+.0f} g"), flush=True)
        save_bottle(log, BT, r, P, started_at, auto, result, error, bottle_g=bottle_g, after=after)
        node.destroy_node()
        rclpy.shutdown()
    sys.exit(code)


if __name__ == "__main__":
    main()
