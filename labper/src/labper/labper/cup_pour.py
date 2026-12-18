# -*- coding: utf-8 -*-
# ============================================================
# cup_pour: 컵으로 붓기 (2026-12-15 사용자: 로봇이 잡아 붓는 통을 병 -> 컵으로, B 자리)
#   시작좌표 -> B 위 -> 똑바로 내려가 컵을 25 N 으로 잡기 -> 240 mm 들기 -> 바로 붓기 위치 (들 때 무게는 안 잼)
#   -> [각도 정하기 -> 기울여 붓기 -> 세우기 -> 저울 값 물음] 반복 -> 컵을 B 자리에 내려놓기
#   잡기·들기·옮기기·내려놓기는 pour_move.run 을 부르고, 기울이기만 이 파일이 함.
#   기울이기: 찌그러져 뾰족해진 쪽(그리퍼 앞쪽)을 받는 통 입구 위에 대고, 입구는 그 자리에 둔 채 컵 뒤쪽을 들어 올려 쏟음 (cup_pose)
#             세운 자세 -> 60° (이동하며) -> 90° -> 고른 각도. 돌아올 때는 60° 만 들러 바로 세움
#   각도는 남은 양을 보고 알아서 정함. 지금까지 간 가장 깊은 각도보다 STEP_MAX(10°) 넘게는 안 됨. 양은 로봇이 J4·J5 토크로 잰 값으로 판단하고, 저울 값을 넣으면 그 값으로 (12-16 사용자)
# !! 로봇과 그리퍼가 움직임. 비상정지 버튼에 손을 두고 실행할 것 !!
#
# [실행] 처음엔 빈 컵으로 길과 미끄러짐부터 볼 것
#   ros2 run labper cup_pour                       받는 병이 180 g (병 포함) 될 때까지 쏟기
#   ros2 run labper cup_pour target=200            target = 다 부은 뒤 받는 병 무게 (g, 병 80 g 포함. 12-16 사용자)
#   ros2 run labper cup_pour site=a                컵을 A 자리에 꽂았을 때 (기본 b, C 자리는 site=c). 옮기는 길이 B 자리 위를 낮게 지나니 B 는 비울 것
#   ros2 run labper cup_pour site=a check=5 dip=10   위처럼 재되, 잴 때마다 10 mm 위에서 똑바로 내려와 멈춘 뒤 잼 (마찰 맞추기 시험)
#   ros2 run labper cup_pour check=10              붓지 않고 무게만 10 번 재서 얼마나 흔들리는지 봄 (60° 까지 기울였다 세우며 잼). 기록 logs/cup_check.csv
#   ros2 run labper cup_pour up=37                 입구를 더 낮게 (기본 42). 닿으면 up=47 처럼 올림
#   부은 뒤 병까지 잰 값 + Enter = 바로 다음 붓기 (각도는 알아서), r = 관절 값으로 이어 감, q = 끝 (컵을 제자리에 놓음) (12-16 사용자)
# [기록] logs/cup_pour6.csv (붓기마다 한 줄: 컵에 있던 양, 각도, 나온 양. 다음 실행부터 각도를 고치는 데 씀), logs/cup_steps.csv (단계), logs/cup_force.csv (기울이는 중 Fz), 화면 내용은 run_logs/
#        pour.db 의 cup_pours: cup_pour6.csv 와 같은 줄 (통합 full_test 의 컵 붓기도)
# ============================================================
import contextlib
import csv
import math
import os
import sys
import time

import numpy as np
import rclpy
from rclpy.signals import SignalHandlerOptions
import DR_init

from labper import collision, link, pour_db, pour_move, run_signal
from labper.cup_shape import CUP_D1, CUP_G, GRIP_DOWN, GRIP_N, GRIP_TO_LIP, SITE
from labper.pour_move import POS_TOL, ROBOT_ID, ROT_TOL, RunLog, append_csv, pos_gap, r2, rot_gap, rot_zyz, stop_robot

EMPTY_G = 80.0          # 받는 병(빈 병) 무게 (g). 저울 값에서 뺌

# 붓는 자리: 병 때 자리를 안 쓰고 컵 크기와 받는 통 자리로 계산 (12-15 사용자: 컵 크기가 달라졌으니, 더 내려가고, 찌그러진 쪽이 향하게)
#   두 손가락이 누르면 컵은 그 90° 옆(그리퍼 앞쪽)이 뾰족해짐 -> 그리퍼 앞쪽으로 숙여 부음. 손가락은 컵 양옆이라 받는 통에 안 걸림
TEACH, TEACH_C = [576.91, -173.11, 267.10], 77.8   # 12-16 사용자가 key_move 로 딴 붓는 자리 (손끝 X Y Z, 자세 84.20 -165.85 -93.78 = 컵을 77.8° 숙인 자세). 기울일 때 꼭 지남
LIP_XY = (572.9, -225.2)       # 그 자세에서 계산한 컵 입구의 가장 낮은 점. 기울이는 내내 여기에 둠 (받는 통 가운데 567.55, -228.62 에서 5~6 mm)
LIP_BACK = 0.0                 # 기울이는 내내 입구의 가장 낮은 점을 LIP_XY 보다 이만큼 뒤(그리퍼 쪽)에 둠. 12-16 사용자: 앞으로 움직이며 쏟지 말고 가운데에서 바로 기울여 쏟기 (전에는 21 뒤에서 20 앞으로). 옵션 back=
STAND_BACK = 21.0              # 세우고 있을 때만 이만큼 뒤로 물러나 있음: 가운데에 세우면 계산상 컵 옆면이 받는 통에 닿음
LIP_Z = 187.7                  # 병으로 부을 때(125.8°) 입구 높이 (계산)
LIP_UP = 42.0                  # 컵 입구 높이를 LIP_Z 보다 이만큼 위로 (mm) -> Z 229.7 (12-16 사용자: 통에 닿으면 안 됨 -> 32 에서 1 cm 더 띄움, 계산상 간격 3 -> 13 mm. 09:22 실제 로봇: 32 로 안 닿고 자갈 나옴. 12-16: 12 로 내렸더니 입구 Z 218~212 에서 힘이 450 g 올라 멈춤 -> 사용자: 위로). 12-15 실제 로봇: 입구 Z 214(61°)·192(82°) 에서 닿음
                               # 받는 통 윗면은 약 216~218 로 봄 (힘이 오르기 시작한 높이, 재지 않음). 옵션 up=
STAND_Z = 235.0                # 세운 채 멈추는 손끝 높이 (병 때 281.6, 12-15 사용자: 더 내려가야 -> 250 -> 225, 12-16 사용자: 내려왔을 때 1 cm 위로 -> 235). 컵 바닥은 50 mm 아래. 옵션 stand=
SEG = 15.0                     # MID 부터는 이만큼씩 나눠 기울임 (한 번에 크게 가면 중간에 입구가 내려감)
YAW = -70.0                    # 붓는 방향을 병 때 그리퍼 방향에서 이만큼 돌림 (deg). 0 쪽이면 세울 때 J3 가 한계를 넘고, -80 을 넘으면 앞줄 병에 가까움
PRE, MID = 60.0, 90.0          # 세운 자세에서 바로 가는 각도, 중간에 거치는 각도
PRE_UP = 21.6                  # PRE 에서는 입구를 이만큼 더 위로 (MID 까지 고르게 줄임). TEACH 자세에서 입구 Z 238.5 가 되는 값
FIRST, FIRST_MAX, STEP_MAX, MAX = 90.0, 120.0, 10.0, 135.0   # 첫 추천 각도 (12-16: 09:13 110° 에서 안 나오고 09:22 112° 쯤에서 쏟아짐, 09:27 은 110° 에서 182 g 이 다 나옴, 09:34 는 100° 에서도 다 나옴 -> 90 부터 2° 씩), 처음에 넣을 수 있는 가장 큰 각도, 그 뒤 한 번에 더 갈 수 있는 각도, 가장 깊은 각도
TILT_V, MOVE_V, LIN_V, LIN_MOVE = 5.0, 30.0, 20.0, 40.0   # 붓는 회전·옮기는 회전 (deg/s), 붓는·옮기는 손끝 속도 (mm/s)
GRAB_C_J = [-10.8, 44.4, 118.2, -9.2, -72.0, 93.3]      # C 자리 (모형으로 계산한 값, 12-16)
GRAB_J = [10.8, 45.55, 117.74, 13.5, -72.97, 86.4]   # B 자리에서 컵을 잡을 때 관절값 (실제 로봇 기록)
GUARD, GUARD_T = 120.0, 0.5    # 기울이는 중 Fz 가 GUARD_T 초 사이에 이만큼(g) 갑자기 늘면 멈추고 돌아옴 (닿음·한꺼번에 나옴)
GUARD_ALL = 400.0              # 서서히 늘어도 이만큼(g) 넘으면 멈춤. 자세가 바뀌면 Fz 가 저절로 밀림: 12-15 21:36 자갈 든 컵이 70° 에서 두 번 잘못 멈춤
SLIP = 4.0                     # 잡은 폭이 이만큼(mm) 넘게 바뀌면 컵이 움직인 것으로 봄
TOL = 5.0                      # 목표까지 이만큼 이하 남으면 끝 (g)
ALONE_MAX = 12                 # 통합 실행에서 컵 하나를 붓는 최대 횟수
GO = 2.0                       # 무게를 넣은 뒤 움직이기 전 여유 (s)
GOAL_ERR = 5.0                 # 저울 값과 관절 값 차이의 목표 (g, 12-16 사용자)
SLOW_FROM, SLOW_V, SLOW_LIN = 105.0, 2.0, 8.0   # 이 각도보다 깊은 곳은 갈 때도 올 때도 천천히 (deg/s, mm/s). 가상에서 120° 때 J3 41 deg/s 로 급했음
RET_V, RET_LIN = 10.0, 15.0     # 쏟은 뒤 60° 까지 돌아오는 속도 (deg/s, mm/s). 12-16 컨트롤러 기록: 약 70° 보다 깊으면 특이점 구역(팔이 거의 펴짐) -> 30 deg/s 로 오면 소리가 남
NEAR = 5.0                     # 기울이는 중 목표 앞 이만큼(mm, deg) 안에서 서면 오류로 안 보고 진행. 12-16 09:22 팔이 갈 수 있는 끝(115°)에서 2.7 앞에 서서 오류로 끝남
# 12-16 실제 (30 N, 컵 안 자갈 약 180 g) 첫 붓기: 90° 20·24 g, 94.9° 77 g, 100° 160·130·124 g -> 직선
G90, SLOPE, SHORT = 21.6, 11.6, 0.35   # 90° 에서 나오는 양 (g), 1° 에 더 나오는 양 (g), 첫 붓기는 목표의 이 비율만큼(적어도 SHORT_MIN) 모자라게 (같은 각도라도 ±20 g 다름)
LOWER_LIGHT, LOWER_HEAVY = 150.0, 210.0   # 컵 무게 (컵 포함 g): 이하면 FIRST_LOWER 만큼 다 낮추고, 이상이면 안 낮춤, 사이는 비례 (12-16 20:25 사용자 ㄱ). 저울: 230 g 은 안 낮춰도 14·33 g, 2° 낮추면 2 g 뿐 / 130 g 은 안 낮추면 63 g 까지
FIRST_LOWER = 2.0              # 첫 붓기 각도를 식이 준 값보다 이만큼(°) 낮게. 12-16 저울: 같은 컵·각도에서 26~63 g 으로 들쭉날쭉 (한꺼번에 무너짐) -> 처음은 덜 나오게 하고 2번째부터 재며 올림. 4° 는 4 번 다 ±5 g 안이었으나 첫 붓기 1~6 g 뿐이라 시간 줄이려고 2° 시험 (12-16 20시 사용자)
SHORT_MIN = 20.0               # 12-16 20:30 사용자 "첫번째부터 많이 나오게": 35 -> 20 (목표 50 g 이면 첫 붓기 목표 15 -> 30 g). 컵 무게별 낮춤과 함께. 첫 붓기를 적어도 이만큼(g) 모자라게. 12-16 17:03 B 컵: 예상 32 g 인데 저울로 약 111 g 나옴 -> 15 에서 늘림 (첫 붓기 기록 29 번에 대 보면 목표 50 g 을 5 g 넘게 넘는 것이 8 번 -> 2 번)
AGAIN = 20.0                   # 세웠다가 같은 각도로 다시 기울이면 또 나오는 양 (g). 12-16 10:41 저울: 94.6° 뒤 1.3° 얕게 해서 4 g -> 4 + 1.3 x 11.6 = 19 (전에는 30)
STAGES = ((40.0, 0.8, 3.0), (20.0, 0.8, 1.5), (10.0, 0.8, 0.8), (-1e9, 0.8, 0.6))   # (남은 양 g 이 이보다 많으면, 그중 이만큼 나오게, 한 번에 올리는 최대 각도)
CUP_STD = 180.0                # 위 값들을 잰 때 컵에 담긴 자갈 (g, 어림). 이보다 많이 담으면 첫 붓기에서 그만큼 더 나온다고 봄
RECORDS = ("cup_pour5.csv", "cup_pour6.csv")   # 저울 값이 있는 붓기 기록 (6 부터 컵에 있던 양도 남김)
TWICE, FINAL_BAND = False, 8.0   # 12-17 20:55 사용자: 필요 없는 재기 빼기 -> False: 빈손 기준(scale)·목표 근처 측정을 한 번만. 아래 옛 설명은 True 일 때
#    # 컵 든 기준은 늘, 빈손 기준은 저울로 비교할 때만 두 번 재서 평균, 멈출지 정하는 측정(목표 - TOL - 이 g 넘으면)도 한 번 더 (12-17 사용자)
REF = "1"                         # 12-17 20:55 부터 기본 "1" (ref 시험: 두 번 잰 값 차이 많아야 2.5 g, 틀릴 때는 실행 전체가 같이 밀려 평균으로 안 고쳐짐). 컵 든 기준 재기 (12-17 20:30 사용자: 원인 가리기 시험, full_test ref=): "2" 두 번 재서 평균 (기본),
                                  # "1" 한 번만, "wait" 두 번 재는 것과 똑같이 움직이고 기다리되 첫 값만 씀 (평균이 아니라 기다림·움직임이 도움이 되는지)
REFS = {"1": "+기준1번", "wait": "+기준1번+기다림", "2": "+기준2번"}
DIP, DIP_V = 10.0, 10.0         # 재기 직전: 세운 자리보다 DIP mm 위로 갔다가 DIP_V mm/s 로 똑바로 내려와 멈춘 뒤 잼 (마지막 움직임을 늘 같게 -> 관절 마찰을 맞춤). 0 = 안 함 (옵션 dip=). 12-16 붓지 않고 잰 흔들림: 안 하면 -8~+11 g (10 번), dip 10 이면 3.7 g 안 (5 번) -> 기본으로
WAIT, MEAS = 0.5, 2.0          # 로봇으로 무게 재기: 세운 채 멈춰서 적어도 이만큼 기다림, 안정된 뒤 읽는 시간 (s). 까딱하지 않음 (12-16 사용자)
CALM, CALM_MAX = 3.0, 2.5      # 안정 판단: 최근 0.5 초 평균이 그 앞 0.5 초와 이만큼(g) 안이면 안정. 최대 기다리는 시간 (s) (12-16 사용자: 너무 길다 -> 1 g·10 초에서 줄임)
SCALE = (0.31, 0.16, 5.0)      # 기록이 적을 때 쓰는 관절 -> 저울 환산: J4 배율, J5 배율 (g/mNm), 상수 (g)
J45 = (224.19, 216.25, 90.0)   # J4, J5 변화 (mNm), 저울로 잰 자갈 (g): 10:23 실행. 파일에는 저울 값이 없어서 여기 둠
G = 9.80665


# C 자리 컵은 바닥이 책상에서 20 mm, A·B 는 13 mm (12-16 사용자) -> 그만큼 올려 잡으면 컵의 같은 곳을 잡아 붓는 좌표가 A·B 와 똑같음
C_PUT_DX = 0.0                 # C 컵을 부은 뒤 잡는 자리에서 X 로 이만큼 옮겨 놓음 (mm). 0 = 잡은 자리에 그대로 (12-16 사용자: -10 으로 했다가 되돌림)
C_HIGHER = 7.0                 # C 컵 바닥이 A·B 보다 높은 만큼 (mm) -> 잡는 손끝 Z 64.7 -> 71.7


def trim_mean(xs, cut=0.2):
    """위아래 cut 비율씩 버린 평균 (값이 5 개 미만이면 그냥 평균)"""
    xs = sorted(xs)
    k = int(len(xs) * cut) if len(xs) >= 5 else 0
    xs = xs[k:len(xs) - k] if k else xs
    return sum(xs) / len(xs)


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


def ahead(pos):
    """세운 자세에서 그리퍼가 향하는 수평 방향 (붓는 방향)"""
    r = rot_zyz(*pos[3:6])
    n = math.hypot(r[0][2], r[1][2])
    return r[0][2] / n, r[1][2] / n


def tilt(pos, c):
    """세운 자세를 그리퍼 앞쪽으로 c° 숙인 자세각 (A, B, C)"""
    fx, fy = ahead(pos)
    kx, ky, s, v = -fy, fx, math.sin(math.radians(c)), 1.0 - math.cos(math.radians(c))
    k = [[v * kx * kx + 1 - v, v * kx * ky, s * ky], [v * kx * ky, v * ky * ky + 1 - v, -s * kx], [-s * ky, s * kx, 1 - v]]
    r0 = rot_zyz(*pos[3:6])
    r = [[sum(k[i][m] * r0[m][j] for m in range(3)) for j in range(3)] for i in range(3)]
    return [math.degrees(v) for v in (math.atan2(r[1][2], r[0][2]), math.acos(max(-1.0, min(1.0, r[2][2]))),
                                      math.atan2(r[2][1], -r[2][0]))]


def cup_lip(pos, c, length, radius=CUP_D1 / 2):
    """앞으로 c° 숙였을 때 손끝에서 본 컵 입구의 가장 낮은 점 (베이스 기준 mm)"""
    fx, fy = ahead(pos)
    s, k = math.sin(math.radians(c)), math.cos(math.radians(c))
    out = length * s + radius * k
    return [out * fx, out * fy, length * k - radius * s]


def cup_pose(pos, c, length):
    """컵을 c° 숙인 자세 (c >= PRE). 입구의 가장 낮은 점이 늘 받는 통 위 같은 자리에 오게"""
    fx, fy = ahead(pos)
    up = LIP_UP + PRE_UP * max(0.0, min(1.0, (MID - c) / (MID - PRE)))
    target = [LIP_XY[0] - LIP_BACK * fx, LIP_XY[1] - LIP_BACK * fy, LIP_Z + up]
    return [t - o for t, o in zip(target, cup_lip(pos, c, length))] + tilt(pos, c)


def stand(yaw, length):
    """붓기 전후에 컵을 세우고 있는 자리 (posx): PRE 자세 자리에서 뒤로 물러난 곳"""
    a = list(pour_move.POUR_X)
    a[3] += yaw
    (fx, fy), x, d = ahead(a), cup_pose(a, PRE, length), STAND_BACK - LIP_BACK
    return [x[0] - d * fx, x[1] - d * fy, STAND_Z] + a[3:]


def way(pos, c, length):
    """세운 자세에서 c° 까지 거치는 자세들 [(각도, posx)]"""
    cs, v = [PRE] + ([TEACH_C] if c > TEACH_C + 0.5 else []), MID
    while v < c - 0.5:
        cs.append(v)
        v += SEG
    if c > PRE:
        cs.append(c)
    return [(v, cup_pose(pos, v, length)) for v in cs]


def reach(dr, pos, length, top=MAX):
    """컨트롤러 ikin/fkin 으로 갈 수 있는 가장 깊은 각도를 찾음 (움직이지 않음) -> (각도, 막힌 까닭)"""
    from DR_common2 import posj, posx
    q = [float(v) for v in dr.get_current_posj()]
    sol, ok, p0, c0 = int(dr.get_solution_space(posj(q))), 0.0, list(pos), 0.0
    stops = [PRE, MID] + [MID + 5.0 * i for i in range(1, int((top - MID) / 5) + 1)]
    for c in stops:
        p1 = cup_pose(pos, c, length)
        n = max(1, math.ceil((c - c0) / 10.0))
        for i in range(1, n + 1):
            x = [a + (b - a) * i / n for a, b in zip(p0[:3], p1[:3])] + tilt(pos, c0 + (c - c0) * i / n)
            guess = q
            s = [float(v) for v in dr.ikin(posx(x), sol, dr.DR_BASE)]
            s = [v + 360.0 * round((g - v) / 360.0) for v, g in zip(s, guess)]
            back = dr.fkin(posj(s), dr.DR_BASE)
            bad = None
            if pos_gap(back, x) > POS_TOL or rot_gap(back, x) > ROT_TOL:
                bad = "도달할 수 없음"
            elif any(abs(v) > lim for v, lim in zip(s, pour_move.JOINT_LIMIT)):
                j = next(k for k, (v, lim) in enumerate(zip(s, pour_move.JOINT_LIMIT)) if abs(v) > lim)
                bad = f"J{j + 1} {s[j]:.1f}° 가 한계를 넘음"
            elif abs(s[4]) < pour_move.WRIST_MIN:
                bad = f"손목 특이점 근처 (J5 {s[4]:.1f}°)"
            elif max(abs(a - b) for a, b in zip(s, guess)) > pour_move.STEP_JUMP:
                bad = "팔 모양이 바뀜"
            if bad:
                return ok, f"{c0 + (c - c0) * i / n:.0f}°: {bad}"
            q = s
        ok, p0, c0 = c, p1, c
    return ok, ""


BAD_CUPS = (("B", "20261217_1900", "20261218_0000"),)   # 찌그러진 컵 (12-17 사용자: B 컵 찌그러짐, 12-18 새 컵). 19:22 부터 B 만 잡은 폭이 8 mm 줄어 멈춤 5 번
                                                         # -> 붓는 각도 표에서 뺌 (무게 환산식은 컵 모양과 상관없어 그대로 씀)


def bad_cup(site, run):
    return any(site == s and lo <= (run or "") < hi for s, lo, hi in BAD_CUPS)


def records():
    """지금까지의 붓기 기록 (RECORDS 파일들). 숫자로 못 읽는 칸은 None"""
    out = []
    for name in RECORDS:
        try:
            with open(os.path.join(pour_move.LOG_DIR, name), encoding="utf-8-sig", newline="") as fp:
                for row in csv.DictReader(fp):
                    d = {"run": row.get("실행ID"), "site": row.get("자리")}
                    for key, col in (("n", "단계"), ("deg", "실제 각도(deg)"), ("j4", "J4 변화(mNm)"), ("j5", "J5 변화(mNm)"), ("total", "저울 총(g)"), ("cup0", "컵 처음(g)"),
                                     ("guess", "예상 양(g)"), ("got", "이번에 나온 양(g)")):
                        try:
                            d[key] = float(row[col])
                        except (KeyError, TypeError, ValueError):
                            d[key] = None
                    d["ok"] = row.get("안전장치") != "예" and row.get("미끄러짐") != "예"
                    d["cup_ok"] = not bad_cup(d["site"], d["run"])
                    out.append(d)
        except FileNotFoundError:
            pass
    return out


SCALE_SINCE = "20261216_2045"     # 붓는 동안 무게 환산은 재기 전 dip 을 넣은 뒤 기록만으로 (12-17: 예전 기록까지 쓰면 60 g 넘게 부을 때 +3~4 g 많게 읽음,
                                  # 실행 하나씩 빼고 맞춘 오차 rms 3.84 -> 3.4 g, 90~130 g 은 평균 +3.9 -> -0.8 g)

TWICE_SINCE, TWICE_W = "20261217_1106", 3   # 기준을 두 번 재기 시작한 뒤 기록은 3 배로 (12-17: 그 뒤 16 번이 평균 -2.0 g 적게 읽음.
                                            # 실행 하나씩 빼고: 1 배 -2.0 / rms 2.7 -> 3 배 -1.3 / 2.3 g)


def fit_scale(rows=None):
    """관절 값 -> 저울 값 환산을 지금까지 모인 짝으로 맞춤 -> ((J4 배율, J5 배율, 상수), 평균 오차 g, 짝 수). 저울 = 관절이 되게 하는 것이 목표 (12-16 사용자)
    J2 는 뺌: 11:36 에 36 g 을 80 g 때만큼 크게 읽음. 한 실행씩 빼고 맞춰 본 오차 (8 번 실행): J2 만 21 g, J2+J4 4.9 g, J4+J5 3.9 g"""
    pairs = [((J45[0], J45[1], 1.0), J45[2])]
    for d in records() if rows is None else rows:
        if (d["run"] or "") < SCALE_SINCE:
            continue
        if d["j4"] is not None and d["j5"] is not None and d["total"] is not None and d.get("ok", True):   # 12-17 21:10: 컵이 눌리거나 미끄러진 붓기는 뺌
            v, y = (d["j4"], d["j5"], 1.0), d["total"] - EMPTY_G
            if y >= 20.0 and abs(float(np.dot(v, SCALE)) - y) <= 30.0:   # 잘못 넣은 저울 값이나 크게 틀린 측정은 뺌
                pairs += [(v, y)] * (TWICE_W if (d["run"] or "") >= TWICE_SINCE else 1)
    if len(pairs) >= 8:
        x, y = np.array([v for v, _ in pairs]), np.array([v for _, v in pairs])
        k = np.linalg.lstsq(x, y, rcond=None)[0]
        if k[0] > 0.0 and k[1] >= 0.0:
            return tuple(float(v) for v in k), float(np.sqrt(np.mean((x @ k - y) ** 2))), len(pairs)
    return SCALE, 10.0, len(pairs)


def learn(rows=None):
    """기록(컵에 있던 양, 각도, 저울로 잰 나온 양)으로 각도 식을 고침 -> {"first", "next", "n1", "n2"} (12-16 사용자)
    첫 붓기:   나온 양 = a + b x (각도 - 90) + c x (컵 자갈 - CUP_STD)
    그다음:    나온 양 = A (두 번째만) + r x 지난번 나온 양 (세 번째부터) + s x (각도 - 지난 각도)
    기록이 적을 때는 손으로 맞춘 값(처음 값)에 가깝고, 쌓일수록 기록을 따라감"""
    def solve(mean, sd, lo, hi, data, noise):
        a, b = np.diag(1.0 / np.square(sd)), np.array(mean) / np.square(sd)
        used = 0
        for x, y in data:
            x = np.array(x)
            if abs(y - x @ np.array(mean)) > 60.0:              # 너무 다른 기록은 잘못 넣은 것으로 보고 뺌
                continue
            a, b, used = a + np.outer(x, x) / noise ** 2, b + x * y / noise ** 2, used + 1
        return [float(v) for v in np.clip(np.linalg.solve(a, b), lo, hi)], used

    first, after, runs = [], [], {}
    for d in records() if rows is None else rows:
        runs.setdefault(d["run"], {})[d["n"]] = d
    for run in runs.values():
        for n, d in run.items():
            if n is None or d["total"] is None or d["deg"] is None or not d["ok"] or not d.get("cup_ok", True):
                continue
            out = d["total"] - EMPTY_G
            if n == 1:
                if d["cup0"] is not None and 5.0 < out < d["cup0"] - 5.0:
                    first.append(([1.0, d["deg"] - 90.0, d["cup0"] - CUP_STD], out))
                continue
            p, q = run.get(n - 1), run.get(n - 2)
            if not p or p["total"] is None or p["deg"] is None or (n > 2 and (not q or q["total"] is None)):
                continue
            g, last = max(0.0, d["total"] - p["total"]), 0.0 if n == 2 else max(0.0, p["total"] - q["total"])
            x = [1.0 if n == 2 else 0.0, last, d["deg"] - p["deg"]]
            if g > 0.0 or x[0] * AGAIN + x[1] + SLOPE * x[2] > 0.0:
                after.append((x, g))
    f, n1 = solve((G90, SLOPE, 1.0), (8.0, 2.0, 0.4), (-20.0, 6.0, 0.0), (60.0, 20.0, 1.5), first, 12.0)
    a, n2 = solve((AGAIN, 1.0, SLOPE), (8.0, 0.25, 2.5), (5.0, 0.3, 6.0), (50.0, 1.4, 20.0), after, 5.0)
    return {"first": f, "next": a, "n1": n1, "n2": n2}


TABLE_HEAD = ("   │ 번째 │  각도  │ 나온 양 │ 받는 병 (저울) │ 로봇 │ 차이 │\n"
              "   │------│--------│---------│----------------│------│------│")


ROBOT_HEAD = ("   │ 번째 │  각도  │ 예상 양 │ 나온 양 (로봇) │ 받는 병 (로봇) │\n"
              "   │------│--------│---------│----------------│----------------│")


def robot_row(n, deg, guess, out, bottle):
    """저울 없이 붓기 한 번을 표 한 줄로 (화면용, 12-17 사용자). bottle = 로봇이 잰 받는 병 (병 포함)"""
    return f"   │ {n:4d} │ {deg:5.1f}° │ {guess:5.0f} g │ {out:12.0f} g │ {bottle:12.0f} g │"


def pad(t, n):
    """한글은 화면에서 두 칸이라 칸 맞추기"""
    return t + " " * max(0, n - sum(2 if ord(c) > 0x1100 else 1 for c in t))


def end_table(cups, goals, total):
    """컵 붓기 끝 요약 표 (화면용, 12-17 사용자). 저울 값이 있으면 마지막 저울 값도"""
    lines = ["   │ 컵 │ 목표  │ 부은 양 (로봇) │ 횟수 │ 결과           │", "   │----│-------│----------------│------│----------------│"]
    for k, v in cups.items():
        res = v["why"] or ("목표 도달" if v["ok"] else "목표에 못 미침")
        lines.append(f"   │ {k:>2} │ {goals[k]:3.0f} g │ {v['est']:12.0f} g │ {v['n']:4d} │ {pad(res[:14], 14)} │")
    sc = [v["sc"] for v in cups.values() if v.get("sc") is not None]
    lines.append(f"   │ 받는 병 (병 포함): 로봇 {total:.0f} g" + (f" | 저울 {sc[-1]:.0f} g" if sc else "") + " │")
    return "\n".join(lines)


def table_row(n, deg, out, scale_g, robot_g):
    """저울 확인 때 붓기 한 번을 표 한 줄로 (화면용). robot_g = 로봇이 잰 받는 병 (병 포함), 못 읽었으면 None"""
    rb, df = ("   -  ", "   -  ") if robot_g is None else (f"{robot_g:5.0f} ", f"{robot_g - scale_g:+5.0f} ")
    return f"   │ {n:4d} │ {deg:5.1f}° │ {out:5.0f} g │ {scale_g:12.0f} g │{rb}│{df}│"


def first_lower(cup):
    """첫 붓기를 식 값보다 몇 ° 낮출지. cup = 컵에 담은 자갈 (g, 컵 빼고). 가벼운 컵일수록 한꺼번에 쏟아져서 더 낮춤"""
    t = (LOWER_HEAVY - (cup + CUP_G)) / (LOWER_HEAVY - LOWER_LIGHT)
    return FIRST_LOWER * max(0.0, min(1.0, t))


NEAR_CUP, TABLE_MIN = 25.0, 4    # 기록 표: 컵 자갈이 이만큼(g) 안인 첫 붓기 기록만, 이만큼 모이면 표를 씀 (모자라면 예전 식)
STEP_MIN, STEP_TOP = 0.3, 3.5     # 두 번째부터: 지금까지 가장 많이 기울인 각도보다 적어도·많아야 이만큼 더 (그보다 낮으면 거의 안 나옴)


def pour_table(rows=None):
    """기록에서 각도 표를 만듦 (12-16 사용자: 컵 무게·순서에 맞는 각도를 기록에서 알기)
    first: (컵 자갈 g, 각도, 나온 양) 첫 붓기들
    over:  (지금까지 가장 많이 기울인 각도보다 더 기울인 °, 나온 양) 두 번째부터. 12-16 기록 83 번: 그 각도 이하면 중앙 4 g,
           +0~0.75° 10 g, +0.75~1.5° 16 g, +1.5~2.25° 18 g, +2.25~3.25° 26 g"""
    runs = {}
    for d in records() if rows is None else rows:
        if d["n"] is not None and d["deg"] is not None and d["total"] is not None:
            runs.setdefault(d["run"], {})[int(d["n"])] = d
    first, over = [], []
    for run in runs.values():
        deep, prev, got = None, EMPTY_G, 0.0
        for n in sorted(run):
            d = run[n]
            out = d["total"] - prev
            prev = d["total"]
            if d["ok"] and d.get("cup_ok", True) and -5.0 < out < 200.0:
                if n == 1 and d["cup0"] is not None:
                    first.append((d["cup0"], d["deg"], out))
                elif n > 1 and deep is not None:
                    left = None if run[1]["cup0"] is None else run[1]["cup0"] - (d["total"] - out - EMPTY_G)
                    over.append((d["deg"] - deep, out, left, got))  # left: 이번 붓기 전 컵의 자갈 (g), got: 바로 앞에서 나온 양
            if n != 1 and deep is None:
                break                                           # 첫 붓기 기록이 없는 실행은 순서를 모름
            deep, got = d["deg"] if deep is None else max(deep, d["deg"]), out
    return {"first": first, "over": over}


WRIST_A, WRIST_B, WRIST_MIN = 0.3897, -5.3, 5   # 컵 무게(컵 포함, g) = A x J4 차이(mNm) + B. 12-16 저울 7 번으로 맞춤 (한 개 빼고 맞춘 차이 rms 1.3 g)
WRIST_RECENT = 3                                  # 0 점을 맞추는 최근 저울 비교 수
WP = False         # 12-18 사용자: 컨트롤러 get_workpiece_weight 를 손목 J4·저울과 비교 (full_test ... wp). 붓는 동작은 같고 읽기만 더함
WP_N, WP_GAP = 5, 0.3   # 한 번 잴 때 읽는 횟수, 간격 (초)


class Workpiece:
    """컨트롤러의 get/reset_workpiece_weight (dsr_controller2 서비스). 단위는 확인 안 됨 -> 받은 값 그대로 기록.
    한 번이라도 답이 없으면 더 보내지 않음 (CLAUDE.md: 막히면 다른 서비스까지 멈춤)"""

    def __init__(self, node):
        from dsr_msgs2.srv import GetWorkpieceWeight, ResetWorkpieceWeight
        self.node, self.dead = node, False
        self.req_get, self.req_reset = GetWorkpieceWeight.Request, ResetWorkpieceWeight.Request
        self.cli_get = node.create_client(GetWorkpieceWeight, "dsr_controller2/force/get_workpiece_weight")
        self.cli_reset = node.create_client(ResetWorkpieceWeight, "dsr_controller2/force/reset_workpiece_weight")

    def _call(self, cli, req):
        if self.dead:
            return None
        if not cli.wait_for_service(timeout_sec=2.0):
            print("   !! workpiece: 서비스를 못 찾음 -> 이번 실행은 안 잼", flush=True)
            self.dead = True
            return None
        fut = cli.call_async(req)
        rclpy.spin_until_future_complete(self.node, fut, timeout_sec=3.0)
        if not fut.done() or fut.result() is None:
            print("   !! workpiece: 3 초 동안 답이 없음 -> 이번 실행은 더 안 물음", flush=True)
            self.dead = True
            return None
        return fut.result()

    def reset(self):
        r = self._call(self.cli_reset, self.req_reset())
        return bool(r and r.success)

    def read(self):
        """WP_N 번 읽은 평균, 가장 큰 차이. 음수(오류)는 뺌. 못 읽으면 (None, None)"""
        vals = []
        for i in range(WP_N):
            r = self._call(self.cli_get, self.req_get())
            if r is None:
                break
            if r.weight >= 0.0:
                vals.append(float(r.weight))
            if i < WP_N - 1:
                time.sleep(WP_GAP)
        if not vals:
            return None, None
        return sum(vals) / len(vals), max(vals) - min(vals)


def wp_of(node, log):
    """실행마다 하나만 만듦 (WP 가 꺼져 있으면 None)"""
    if not WP:
        return None
    if getattr(log, "wp", None) is None:
        log.wp = Workpiece(node)
    return log.wp


def wp_row(log, site, what, wp, spread, base, robot, scale):
    """logs/workpiece.csv 한 줄. wp: 받은 값 그대로, base: 비교 기준 (빈손 또는 컵 든 처음)"""
    append_csv("workpiece.csv", {"실행ID": log.id, "자리": site, "무엇": what, "workpiece": None if wp is None else round(wp, 5),
                                 "흔들림": None if spread is None else round(spread, 5), "기준": None if base is None else round(base, 5),
                                 "차이": None if wp is None or base is None else round(wp - base, 5),
                                 "로봇 J4·J5(g)": r2(robot), "저울(g)": r2(scale), "시각": time.strftime("%Y-%m-%d %H:%M:%S")})


EMPTY_REUSE_S = 600.0                             # 두 번째 컵은 앞 컵 빈손 기준을 이 초 안이면 다시 씀 (12-17 사용자)
WRIST_DQ = 0.2                                    # 빈손과 컵 든 자세의 관절 차이가 이보다 크면 손목 값을 안 씀 (°)


def wrist_fit(rows=None):
    """cup_weigh3.csv 의 저울 비교가 WRIST_MIN 번 이상이면 J4 차이 -> 저울 직선을 다시 맞춤 (12-16 사용자: 계속 쌓아 비교)"""
    if rows is None:
        try:
            with open(os.path.join(pour_move.LOG_DIR, "cup_weigh3.csv"), encoding="utf-8-sig") as f:
                rows = list(csv.DictReader(f))
        except OSError:
            rows = []
    pts = []
    for r in rows:
        try:
            pts.append((float(r["J4 차이(mNm)"]), float(r["저울(g)"])))
        except (KeyError, TypeError, ValueError):
            pass
    if len(pts) < WRIST_MIN or np.ptp([x for x, _ in pts]) < 50:
        return WRIST_A, WRIST_B, len(pts)
    b, a, pts = robust_fit(pts)
    # 기울기는 전부로, 0 점은 최근 WRIST_RECENT 번에 맞춤 (12-17 아침: 같은 180 g 에 J4 가 어제 473~479, 오늘 495~498 -> 하루 사이 +7 g 틀어짐)
    recent = pts[-WRIST_RECENT:]
    a += float(np.mean([y - (b * x + a) for x, y in recent]))
    return float(b), float(a), len(pts)


LIFT_A, LIFT_B = -0.1462, 24.5    # A 컵 들자마자 무게(컵 포함, g) = A x J2 변화(mNm) + B. 12-17 저울 20 번: J2+J3/13.39 는 rms 12.9 g (오늘 -11~-24), J2 만 6 g


def robust_fit(pts):
    """직선 맞추고, 그 직선에서 OUTLIER_G 넘게 벗어난 점을 빼고 다시 맞춤 -> (기울기, 절편, 쓴 점들)"""
    pts = list(pts)
    while True:                                  # 가장 크게 벗어난 점을 하나씩 뺌 (엉뚱한 점 하나가 직선을 끌고 가서 한 번에 못 찾음)
        x, y = np.array([p[0] for p in pts]), np.array([p[1] for p in pts])
        b, a = np.polyfit(x, y, 1)
        if len(pts) <= WRIST_MIN:
            return float(b), float(a), pts
        res = []                                 # 그 점을 빼고 맞춘 직선에서 얼마나 벗어났나
        for i in range(len(pts)):
            m = np.arange(len(pts)) != i
            bb, aa = np.polyfit(x[m], y[m], 1)
            res.append(abs(bb * x[i] + aa - y[i]))
        i = int(np.argmax(res))
        if res[i] <= OUTLIER_G:
            return float(b), float(a), pts
        pts.pop(i)


def lift_fit(rows=None):
    """cup_weigh2.csv 의 A 저울 비교로 J2 변화 -> 저울 직선 (12-17 사용자: 처음 재는 무게 고침). 모자라면 LIFT_A, LIFT_B"""
    if rows is None:
        try:
            with open(os.path.join(pour_move.LOG_DIR, "cup_weigh2.csv"), encoding="utf-8-sig") as f:
                rows = list(csv.DictReader(f))
        except OSError:
            rows = []
    pts = []
    for r in rows:
        try:
            if r.get("자리") == "A":
                pts.append((float(r["J2 변화(mNm)"]), float(r["저울(g)"])))
        except (KeyError, TypeError, ValueError):
            pass
    if len(pts) < WRIST_MIN or np.ptp([x for x, _ in pts]) < 200:
        return LIFT_A, LIFT_B, len(pts)
    b, a, pts = robust_fit(pts)
    return b, a, len(pts)


OUTLIER_G = 40.0                   # 저울과 이보다 크게 다른 비교 줄은 식 맞출 때 뺌


def lift_weight(name, log):
    """처음(들자마자) 잰 컵 무게: A 는 J2 직선, 관절 토크가 없거나 B·C 면 pour_move 가 잰 값 그대로"""
    old = getattr(log, "robot_fixed", {}).get(name)
    dtq = getattr(log, "robot_dtq", {}).get(name)
    if name in ("B", "C"):
        return old              # 12-17 사용자: 힘 센서 Z 는 -19~+12 g 로 튀어 고침값(lift_offset)이 오히려 +25 g 을 만듦 -> 고치지 않음, 컵이 있는지만 봄
    if name != "A" or not dtq:
        return old
    a, b, n = lift_fit()
    w = a * dtq[1] + b
    print(f"   들자마자 잰 A 컵 무게 (J2): {w:.0f} g (식 저울 {n} 번)", flush=True)
    return round(w, 1)


def rt_compare(st, log, svc, n_svc, t_from, t_to):
    """같은 재는 구간의 RT 토픽 평균을 서비스 값과 나란히 rt_cmp.csv 에 남김 (12-17 사용자: 비교만, 판단에는 안 씀)"""
    try:
        from labper import rt_torque
        rt = rt_torque.get()
        w = rt.window(t_from, t_to) if rt else None
        if not w or not svc:
            return
        mean, n, sd = w
        k = st.setdefault("rt_k", 0) + 1
        st["rt_k"] = k
        append_csv("rt_cmp.csv", {"실행ID": log.id, "자리": st.get("site"), "몇 번째 잼": k, "서비스 수": n_svc, "RT 수": n,
                                  **{f"서비스 J{i + 1}(mNm)": r2(svc[i]) for i in range(6)}, **{f"RT J{i + 1}(mNm)": r2(mean[i]) for i in range(6)},
                                  "RT J4 흔들림(mNm)": r2(sd), "시각": time.strftime("%Y-%m-%d %H:%M:%S")})
    except Exception:
        pass


def weigh_table(site, lift, wrist, scale, use, twice):
    """컵 무게 표 (12-17 사용자: 표로). 화면에는 이 표만 (scale 일 때)"""
    import unicodedata

    def pad(t, n):                          # 한글은 화면에서 두 칸
        w = sum(2 if unicodedata.east_asian_width(ch) in "WF" else 1 for ch in t)
        return t + " " * max(0, n - w)

    def row(name, v):
        d = "" if scale is None or v is None else f"{v - scale:+.0f}"
        return f"   │ {pad(name, 18)} │ {'' if v is None else f'{v:.0f}':>4} │ {'' if scale is None else f'{scale:.0f}':>4} │ {d:>4} │"
    lines = [f"   │ {pad((site or '') + ' 컵 무게(컵 포함)', 18)} │ 로봇 │ 저울 │ 차이 │", "   │" + "-" * 20 + "│------│------│------│",
             *([] if lift is None else [row("들자마자 잰 값", lift)]), row("손목 J4" + (" <- 각도" if use else " (안 씀)"), wrist)]
    if twice:
        lines.append("   │ 기준 두 번 잰 차이: " + ", ".join(f"{k} {v:+.1f} g" for k, v in twice.items()))
    return "\n".join(lines)


def wrist_weigh(st, coef, q0, log):
    """손목 J4 로 잰 컵 무게 (컵 포함): 잡기 전 빈손 기준(t_empty)과 컵을 든 기준(t0) 차이. 12-16 사용자: J4 값으로 첫 각도를 정함.
    빈손 기준이 없거나 자세가 다르면 지금 값(들자마자 잰 값) 그대로. 저울 값이 있으면 cup_weigh3.csv 에 비교로 남음"""
    te, t0 = st.get("t_empty"), st.get("t0")
    if not te or not t0:
        return
    a, b, n = wrist_fit()
    d4 = te[3] - t0[3]
    w4 = a * d4 + b
    w45 = (te[3] - t0[3]) * coef[0] + (te[4] - t0[4]) * coef[1]
    qe = st.get("q_empty")
    dq = None if not qe or not q0 else max(abs(x - y) for x, y in zip(qe, q0))
    sc, robot = st.get("scale_cup"), None if st.get("cup", 0.0) is None else st.get("cup", 0.0) + CUP_G      # robot: 들자마자 잰 값 (scale 때만)
    use = dq is None or dq <= WRIST_DQ
    if use:
        st["cup"], st["cup_src"] = w4 - CUP_G, "J4"
    print(f"   손목으로 잰 컵 무게 (J4): {w4:.0f} g" + (" <- 이 값으로 각도를 정함" if use else " (자세가 달라 안 씀)")
          + ("" if robot is None else f" | 들자마자 잰 값 {robot:.0f} g") + ("" if sc is None else f" | 저울 {sc:.0f} g")
          + ("" if dq is None else f" | 관절 차이 {dq:.2f}°") + f" | 식 저울 {n} 번", flush=True)
    print(weigh_table(st.get("site"), robot, w4, sc, use, st.get("twice", {})), flush=True)
    if sc is not None and no_cup(st.get("site"), log):              # 컵을 못 잡은 실행은 저울 비교를 남기지 않음 (12-17)
        return
    append_csv("cup_weigh3.csv", {"실행ID": log.id, "자리": st.get("site"), "저울(g)": r2(sc), "지금 값(g)": r2(robot), "손목(g)": r2(w45),
                                  "J4 차이(mNm)": r2(d4), "J5 차이(mNm)": r2(te[4] - t0[4]), "관절 차이 최대(deg)": r2(dq),
                                  "손목 J4(g)": r2(w4), "썼음": "J4" if use else "지금 값", "시각": time.strftime("%Y-%m-%d %H:%M:%S")})


def table_first(cup, want, goal, table, near=NEAR_CUP):
    """첫 붓기 각도를 표로: 비슷한 컵(±NEAR_CUP)의 첫 붓기들에 직선을 맞춰 want g 이 나올 각도.
    다만 비슷한 컵에서 목표보다 많이 쏟아졌던 각도보다는 0.5° 낮게. 기록이 모자라거나 이상하면 None"""
    pts = [(deg, out) for c, deg, out in table["first"] if abs(c - cup) <= near]
    if len(pts) < TABLE_MIN:
        return None
    x, y = np.array([p[0] for p in pts]), np.array([p[1] for p in pts])
    if np.ptp(x) < 1.0:
        return None
    b, a = np.polyfit(x, y, 1)
    if b <= 1.0:
        return None
    deg = (want - a) / b
    spill = [d for d, o in pts if o > goal]
    if spill:
        deg = min(deg, min(spill) - 0.5)
    return float(deg)


SITE_LAST, SITE_MIN, SITE_HOLD, SITE_TOP = 10, 5, 4, 15.0   # 자리별 첫 붓기 치우침: 최근 몇 번, 적어도 몇 번, 덜 믿는 정도, 많아야 (g)


def site_extra(rows, site):
    """이 자리 컵이 첫 붓기에서 예상보다 얼마나 더 나오는지 (g, 0 이상). 첫 붓기 겨냥을 이만큼 줄임.
    12-17 19:08: C 첫 붓기가 +44, +24 g, 최근 9 번 평균 +14 g (B 는 -, A 는 조금). 적게 나오는 자리는 안 고침: 더 기울이면 넘칠 수 있음"""
    gap = [d["got"] - d["guess"] for d in rows if d.get("site") == site and d["n"] == 1 and d["ok"] and d.get("cup_ok", True)
           and d.get("got") is not None and (d.get("guess") or 0.0) > 5.0][-SITE_LAST:]
    if len(gap) < SITE_MIN:
        return 0.0
    return max(0.0, min(SITE_TOP, sum(gap) / (len(gap) + SITE_HOLD)))


SMALL_REM = 20.0                  # 12-17 21:00 사용자: 12 -> 20. 남은 13~15 g 에 +0.3~0.4° 해서 19~21 g 나와 세 번 넘침 (기록: +0.05~0.65° 는 중앙 12~17, 많아야 23 g, 같은 각도는 중앙 6, 많아야 17 g).
# 남은 양이 이 이하면 가장 많이 기울인 각도 그대로 다시 기울임 (기록: 중앙 4 g, 많아야 15 g). 12-16 21:01 남은 10 g 에 +0.3° 했더니 16 g 나와 56/50


HEAVY_LEFT = 170.0                # 컵에 남은 자갈이 이 이상(컵 포함 약 190 g)일 때만 한 번 최대를 늘림 (가벼운 컵은 +2° 에 24~42 g 쏟아짐)
NEAR_CAP = 1.6                    # 비슷한 컵 기록으로 정했을 때 남은 양별 한 번 최대(STAGES)를 이만큼 늘림
NEAR_LEFT, NEAR_MIN = 40.0, 8     # 두 번째부터: 컵에 남은 자갈이 ±40 g 안인 기록이 8 개 넘으면 그것만으로 표
BIG_GOT, BIG_BACK = 20.0, 1.0     # 12-17 21:00: 앞이 20 g 넘으면 1° 덜 (기록: -0.5° 는 많아야 20 g (20:51 남은 10 g 에 20 g), -1° 이하는 4 번 0~8 g). 옛 값 30, 0.5: 12-17: 같은 각도로 다시 기울일 때 바로 앞이 30 g 넘었으면 10, 12, 16, 17 g (B 10:45 +10, 11:06 +8 넘침), 30 g 아래면 중앙 6 g -> 0.5° 덜
SMALL_GOT = 4.0                   # 같은 각도로 다시 기울였는데 이보다 적게 나왔으면 다음엔 +STEP_MIN (12-16 21:44 같은 각도 3, 1, 2 g 으로 세 번 헛붓기)


AFTER_BIG = 40.0                  # 바로 앞에서 이만큼 넘게 나왔으면 같은 각도를 더해도 더 나옴 (12-17: +1.5° 에 평균 26 g, 앞이 적었으면 16 g. 19:11 A 남은 22 g 에 35 g)


def after_big(want, table):
    """바로 앞에서 많이 쏟아진 뒤 몇 ° 더 기울이면 want g 이 나오는지. 그런 기록만으로 맞춤. 기록이 모자라면 None"""
    pts = [(p[0], p[1]) for p in table["over"] if len(p) > 3 and p[3] >= AFTER_BIG and 0.0 <= p[0] <= STEP_TOP + 1.0]
    if len(pts) < NEAR_MIN or np.ptp([p[0] for p in pts]) < 1.0:
        return None
    b, a = np.polyfit([p[0] for p in pts], [p[1] for p in pts], 1)
    return None if b <= 1.0 else max(0.0, (want - a) / b)


def table_next(deep, want, table, rem=None, last=None, left=None, info=None):
    """두 번째부터: 가장 많이 기울인 각도(deep)보다 몇 ° 더 기울이면 want g 이 나오는지 표에서.
    남은 양이 적으면 deep 그대로, 단 바로 앞(last=(각도, 나온 g))이 deep 에서 SMALL_GOT 보다 적게 나왔으면 +STEP_MIN"""
    if rem is not None and rem <= SMALL_REM:
        if last and last[0] >= deep - 0.2 and last[1] < SMALL_GOT:
            return deep + STEP_MIN
        if last and last[0] >= deep - 0.2 and last[1] >= BIG_GOT:
            return deep - BIG_BACK          # 바로 앞에서 많이 쏟아졌으면 같은 각도는 10~17 g 이 또 나옴 -> 조금 덜 기울임
        return deep
    pts = [(p[0], p[1]) for p in table["over"] if 0.0 <= p[0] <= STEP_TOP + 1.0]
    if left is not None:                                        # 컵에 남은 자갈이 비슷한 기록만 (12-17: 190 g 넘는 컵은 +1° 미만이면 중앙 5 g)
        near = [(p[0], p[1]) for p in table["over"] if 0.0 <= p[0] <= STEP_TOP + 1.0 and len(p) > 2 and p[2] is not None
                and abs(p[2] - left) <= NEAR_LEFT]
        if len(near) >= NEAR_MIN:
            pts = near
            if info is not None:
                info["near"] = len(near)
    if len(pts) >= TABLE_MIN:
        b, a = np.polyfit([p[0] for p in pts], [p[1] for p in pts], 1)
        if b <= 1.0:
            a, b = 8.0, 6.0
    else:
        a, b = 8.0, 6.0                                         # 12-16 기록의 중앙값 어림
    return deep + max(STEP_MIN, min(STEP_TOP, (want - a) / b))


def recommend(n, pick, gain, rem, cup=CUP_STD, model=None):
    """다음 각도. 많이 남았으면 크게, 목표에 가까울수록 조금씩 (12-16 사용자). cup = 처음 컵에 담은 자갈 (g), model = learn() 값
    처음은 목표보다 SHORT 만큼 모자라게. 그 뒤는 남은 양의 일부(part)만 나오게, 한 번에 cap° 까지만 올림"""
    m = model or {"first": (G90, SLOPE, 1.0), "next": (AGAIN, 1.0, SLOPE)}
    if n == 1:
        a, b, c = m["first"]
        return max(80.0, 90.0 + (rem - max(SHORT_MIN, SHORT * rem) - a - c * (cup - CUP_STD)) / b - first_lower(cup))
    part, cap = next((p, c) for lo, p, c in STAGES if rem > lo)
    if gain < 2.0 and n > 2:
        cap *= 2.0                                              # 지난번에 안 나왔으면 조금 더 올려도 됨
    again, ratio, slope = m["next"]
    again = again if n == 2 else ratio * max(0.0, gain)
    return pick + max(-2.0, min(cap, (part * rem - again) / slope))


def predict(n, deg, pick, gain, left, cup, model):
    """이 각도로 부으면 이번에 나올 양 (g). 컵에 남은 양(left)보다 많을 수 없음"""
    if n == 1:
        a, b, c = model["first"]
        g = a + b * (deg - 90.0) + c * (cup - CUP_STD)
    else:
        again, ratio, slope = model["next"]
        g = (again if n == 2 else ratio * max(0.0, gain)) + slope * (deg - pick)
    return max(0.0, min(left, g))


def new_state(**kw):
    return {"est": 0.0, "n": 0, "deep": 0.0, "pick": FIRST, "gain": 0.0, "why": "", **kw}


@contextlib.contextmanager
def cup_coords(lift=None):
    """pour_move 의 잡는 좌표·붓는 좌표·힘을 이 안에서만 컵 값으로 바꿈 (cup_pour 와 통합 실행이 같이 씀). 끝나면 되돌림
    lift: 드는 높이도 바꿀 때 (통합 실행)"""
    names = ("B_X", "C_X", "PUT_X", "NEAR_UP", "A_DOWN", "POUR_X", "POUR_ABOVE", "GRIP_FORCE", "LIFT")
    keep = {n: getattr(pour_move, n) for n in names}
    pour = stand(YAW, GRIP_TO_LIP)
    try:
        pour_move.B_X = pour_move.at(keep["B_X"], 0, 0, -GRIP_DOWN)
        pour_move.C_X = keep["C_X"][:2] + [pour_move.A_X[2] - GRIP_DOWN + C_HIGHER] + keep["C_X"][3:]
        pour_move.PUT_X = {"C": pour_move.at(pour_move.C_X, C_PUT_DX)} if C_PUT_DX else {}
        pour_move.A_DOWN = GRIP_DOWN
        pour_move.NEAR_UP = 80.0            # 컵 입구는 잡는 곳보다 45 mm 위
        pour_move.POUR_X, pour_move.POUR_ABOVE = list(pour), list(pour)   # 위에 들르지 않고 든 자리에서 붓는 위치로 바로 감 (12-15 사용자)
        pour_move.GRIP_FORCE = GRIP_N
        if lift is not None:
            pour_move.LIFT = lift
        yield
    finally:
        for n, v in keep.items():
            setattr(pour_move, n, v)


def full_coords():
    """통합 실행(full_test)용. 잡는 곳이 40 mm 낮아진 만큼 더 들어서, 자리 위 높이(Z 344.7)는 병 때와 똑같이 함
    -> 앞뒤 동작(통 확인, 열기 다음, 닫기)이 지나는 길이 그대로"""
    return cup_coords(lift=pour_move.LIFT + GRIP_DOWN)


CUP_TOP = 300.0 + CUP_G          # 컵+자갈로 받아들이는 가장 큰 무게 (g, 컵 포함)


PRESENT_G = 20.0                  # 들자마자 잰 값이 컵 무게 + 이만큼보다 적으면 컵이 비었거나 없다고 봄 (B 처음 무게는 날마다 10~20 g 흘러감)


def cup_low(cup_g, goal):
    """손목 J4 로 잰 컵 무게(컵 포함)로 자갈이 모자란지: 쏟을 양 + 10 g 보다 적으면 글, 아니면 None"""
    low = max(40.0, goal + 10.0) + CUP_G
    return None if cup_g >= low else f"자갈이 모자람 (손목으로 잰 컵 무게 {cup_g:.0f} g < {low:.0f} g, 컵 포함)"


HELD_MM = 40.0                    # 잡은 폭이 이보다 좁으면 컵을 못 잡았다고 봄 (컵을 잡으면 54~56 mm, 12-17 10:43 빈손 0.5 mm)


def no_cup(name, log):
    """컵을 못 잡은 것 같으면 그 이유 글, 아니면 None. 그런 실행은 저울 비교 줄을 남기지 않음
    (12-17 사용자: 10:43 빈손 줄 '저울 200 / 30 g' 이 B 고침값을 +66 g 으로 끌어올림)"""
    w = getattr(log, "grip", {}).get(name)
    raw = getattr(log, "robot_fixed", {}).get(name)
    if w is not None and w < HELD_MM:
        return f"잡은 폭 {w:.1f} mm"
    if raw is not None and raw < CUP_G + PRESENT_G:
        return f"들자마자 잰 값 {raw:.0f} g"
    return None


def start_weight(measured, goal):
    """컵+자갈 무게 (컵 포함 g) 를 정함. 든 직후 로봇이 잰 값(measured)만 씀 (12-16 사용자: 입력값·기본값 없앰).
    그 값이 없거나 말이 안 되면(쏟을 양보다 10 g 넘게 안 들었거나 너무 무거움) 무게는 None: 기본값으로 대신하지 않고 붓지 않음 (12-16 사용자).
    -> (무게 또는 None, 어디서 왔나 또는 왜 못 쓰나 글)"""
    low = PRESENT_G + CUP_G         # 12-17 사용자: 자갈이 모자란지는 손목 J4 로 (cup_low). 여기서는 컵이 있는지만
    if measured is not None and low <= measured <= CUP_TOP:
        return measured, "로봇이 든 직후 잰 값"
    if measured is None and os.environ.get("LABPER_VIRTUAL_DEMO") == "1":     # 12-17 GIF 용: 가상 로봇은 힘을 못 읽어서 시연 값 (실제 값 아님). 환경변수 없으면 아래대로
        return low + 30.0, "가상 시연 값 (잰 값 아님)"
    why = "못 잼" if measured is None else f"잰 값 {measured:.0f} g 이 {low:.0f}~{CUP_TOP:.0f} g 밖"
    return None, f"컵 무게를 모름 ({why}, 컵 포함)"


def run_full(node, auto, log, goals, hold=False, scale=None, **move_kw):
    """통합 실행의 붓기: goals = {"A": 쏟을 자갈 g, "B": ...}. 컵 무게는 손목 J4 로 잰 값 (scale 이면 들자마자 잰 값도 비교). 묻지 않고 관절 값으로만 판단.
    한 컵이라도 목표만큼 못 부으면 컵을 제자리에 놓은 뒤 오류를 내서 다음(뚜껑 닫기)으로 안 넘어감
    hold: 붓는 위치에 세운 채 멈춰 기다리고, Enter 를 누르면 붓지 않고 제자리에 놓음 (12-16 사용자: 위치 확인용)
    scale: 저울 확인 (12-16 사용자: 더 정확한 측정). {"A": 시작 전 저울로 잰 컵 무게(컵 포함) 또는 None}. 붓는 동작은 같고,
           기울일 때마다 받는 병 저울 값을 물어 로봇 값과 비교·기록함 (cup_pour 따로 돌릴 때와 같은 방식). 컵 무게도 로봇 값과 비교해 cup_weigh.csv 에 남김"""
    log.cups = {}

    def probe(**kw):
        name = log.cur["bottle"]
        if hold:
            x = [float(v) for v in kw["dr"].get_current_posx(kw["dr"].DR_BASE)[0]]
            print(f"\n   {name} 컵: 붓는 위치에서 멈춤. 지금 손끝 X {x[0]:.1f}, Y {x[1]:.1f}, Z {x[2]:.1f} | 자세 {x[3]:.1f}, {x[4]:.1f}, {x[5]:.1f} "
                  f"(목표 {', '.join(f'{v:.1f}' for v in kw['pos'][:3])})", flush=True)
            collision.wait_answer(f"{name} 컵을 붓는 위치에 세우고 멈춤", "   Enter: 붓지 않고 컵을 제자리에 놓음  (Ctrl+C: 컵을 든 채 여기서 끝냄) ")
            return
        done = {k: v for k, v in log.cups.items() if k != name}
        if any(not v["ok"] for v in done.values()):
            print("   앞 컵을 다 못 부어서 이 컵은 붓지 않고 제자리로", flush=True)
            return
        if name not in log.cups:
            before = sum(v["est"] for v in done.values())
            if os.environ.get("LABPER_VIRTUAL_DEMO") != "1":
                # 평소·scale 모두 (12-17 사용자, scale 은 20:40 부터): 들자마자 안 잼 (저울 20 번: 들자마자 rms 10 g, 손목 J4 4.7 g). 컵이 있는지는 잡은 폭으로, 컵 무게는 손목 J4 로만 (make_probe 가 기준을 잰 뒤 정함)
                miss = no_cup(name, log)
                if miss:
                    print(f"   !! {name} 컵을 못 잡은 것 같음 ({miss}). 붓지 않고 제자리로", flush=True)
                    log.cups[name] = new_state(site=name, ok=False, before=before, why=f"컵을 못 잡은 것 같음 ({miss})")
                    return
                log.cups[name] = new_state(cup=None, site=name, ok=False, before=before, scale_cup=None if scale is None else scale.get(name),
                                           **getattr(log, "empty_ref", {}).get(name, {}))
        if name not in log.cups:
            w, src = start_weight(lift_weight(name, log), goals[name])
            if w is None:
                print(f"   !! {name} {src}. 붓지 않고 제자리로. 컵에 담은 양을 확인할 것", flush=True)
                log.cups[name] = new_state(site=name, ok=False, before=before, why=src)
                return
            print(f"   {name} 컵 무게(컵 포함) {w:.0f} g: {src}", flush=True)
            miss = no_cup(name, log)
            if miss and scale is not None and scale.get(name) is not None:
                print(f"   컵을 못 잡은 것 같아 ({miss}) 저울 비교를 남기지 않음", flush=True)
            if not miss and scale is not None and scale.get(name) is not None:
                d = w - scale[name]
                print(f"   비교 (컵 포함): 저울 {scale[name]:.0f} g | 로봇 {w:.0f} g | 차이 {d:+.0f} g ({'목표 안' if abs(d) <= GOAL_ERR else '목표 벗어남'}, 목표 ±{GOAL_ERR:g})", flush=True)
                append_csv("cup_weigh.csv", {"실행ID": log.id, "자리": name, "저울(g)": r2(scale[name]), "로봇(g)": r2(w), "차이(g)": r2(d),
                                             "자갈 목표(g)": goals[name], "시각": time.strftime("%Y-%m-%d %H:%M:%S")})
                dtq = getattr(log, "robot_dtq", {}).get(name)       # 컵 무게 재는 방법을 고르려고: 빈손 -> 든 뒤 관절 토크 변화 (12-16 사용자)
                if dtq:
                    append_csv("cup_weigh2.csv", {"실행ID": log.id, "자리": name, "저울(g)": r2(scale[name]), "로봇(g)": r2(w),
                                                  **{f"J{k + 1} 변화(mNm)": r2(dtq[k]) for k in range(6)}, "시각": time.strftime("%Y-%m-%d %H:%M:%S"),
                                                  "원래(g)": r2(getattr(log, "robot_fixed", {}).get(name))})
            log.cups[name] = new_state(cup=w - CUP_G, site=name, ok=False, before=before,
                                       scale_cup=None if scale is None else scale.get(name), **getattr(log, "empty_ref", {}).get(name, {}))
        st = log.cups[name]
        if "cup" not in st:                                      # 무게를 못 재서 안 붓기로 한 컵 (충돌 복구로 다시 불려도 같음)
            return
        print(f"   {name} 컵: 자갈 {goals[name]:g} g 쏟기 (받는 병 {EMPTY_G + st['before']:.0f} -> {EMPTY_G + st['before'] + goals[name]:.0f} g, 병 포함)", flush=True)
        make_probe(node, log, goals[name], st, GRIP_TO_LIP, alone=scale is None)(**kw)
        st["ok"] = not st["why"] and st["est"] >= goals[name] - TOL

    def empty(name, **kw):
        """빈손 기준 (손목 J4 컵 무게): 잡기 전에 붓기 자세에서 잼 -> log.empty_ref[name]"""
        ref = {}
        make_probe(node, log, goals[name], ref, GRIP_TO_LIP, alone=scale is None)(empty=True, **kw)
        log.empty_ref = getattr(log, "empty_ref", {})
        log.empty_ref[name] = {k: ref[k] for k in ("t_empty", "q_empty", "twice") if k in ref}
        if "t_empty" in ref:
            log.empty_at = time.time()

    def empty_reuse(name):
        """두 번째 컵부터: 앞 컵의 빈손 기준을 다시 씀 (12-17 21:3x 사용자). 같은 붓기 자세라 관절 차이 0.00°.
        EMPTY_REUSE_S 넘게 지났으면 새로 잼 (관절이 식거나 데워지면 값이 바뀜: 3~5 분 간격 0~3 g, 16 분 쉬면 7 g)"""
        if WP:                        # workpiece 비교 때는 컵마다 빈손에서 reset 함
            return False
        old, at = getattr(log, "empty_ref", {}), getattr(log, "empty_at", None)
        prev = next((v for v in reversed(list(old.values())) if "t_empty" in v), None)
        if prev is None or at is None or time.time() - at > EMPTY_REUSE_S:
            return False
        old[name] = dict(prev)
        print(f"   빈손 기준: 앞 컵에서 잰 값 다시 씀 ({time.time() - at:.0f} 초 전, 같은 자세)", flush=True)
        return True

    empty.reuse = empty_reuse

    with full_coords():
        pour_move.run(node, auto, log, bottles="".join(goals), tilt_probe=probe, lift_zero=True, lift_weigh=False,   # 들자마자 재기 안 함 (12-17 20:40 사용자: scale 에서도 뺌)
                      empty_probe=None if hold else empty, **move_kw)
    if hold:
        print("   위치 확인 끝: 붓지 않았음", flush=True)
        return
    total = EMPTY_G + sum(v["est"] for v in log.cups.values())
    print("   컵 붓기 끝: " + ", ".join(f"{k} {v['est']:.0f}/{goals[k]:g} g ({v['n']} 번)" for k, v in log.cups.items())
          + f" | 관절로 잰 받는 병 약 {total:.0f} g (병 포함)", flush=True)
    print(end_table(log.cups, goals, total), flush=True)
    bad = [f"{k}: {log.cups[k]['why'] or '목표에 못 미침'}" if k in log.cups else f"{k}: 안 부음" for k in goals if k not in log.cups or not log.cups[k]["ok"]]
    if bad:
        raise RuntimeError("컵 붓기를 다 못 함 (" + ", ".join(bad) + "). 컵은 제자리에 놓음")


def make_probe(node, log, goal, st, length, check=0, alone=False):
    """pour_move.run 의 붓기 단계 대신 부르는 함수를 만듦. st: 이어서 할 때 쓰는 값 (충돌 복구로 다시 불릴 수 있음)
    st["before"]: 이 컵을 붓기 전에 받는 병에 이미 들어간 자갈 (g, 통합 실행에서 두 번째 컵). st["site"]: 컵 자리
    alone: True 면 묻지 않고 관절 값으로만 끝까지 (통합 실행). 안전장치·미끄러짐·못 읽음이면 그 컵은 거기서 그만둠"""
    def probe(dr, line, force, pos, tilted, real, log, empty=False):
        from DR_common2 import posx
        pos = list(pos)
        tare = EMPTY_G + st.get("before", 0.0)                   # 받는 병 + 먼저 부은 자갈
        rg = pour_move.Gripper() if real else None

        def fz():
            try:
                f = dr.get_tool_force(dr.DR_BASE)
                return float(f[2]) / G * 1000.0
            except Exception:
                return None

        def move(x, rot, lin, what, guard=False, soft=False):
            """직선 이동하고 도착 확인. guard 면 Fz 가 GUARD 넘게 늘 때 멈추고 True"""
            if dr.amovel(posx(x), vel=[lin, rot], acc=[lin, rot] if soft else [lin * 2, rot * 3], ref=dr.DR_BASE) != 0:
                raise RuntimeError(f"{what} 이동 명령 실패")
            t0, base, vals, done, cut = time.monotonic(), None, [], 0, False
            while dr.check_motion() == 0 and time.monotonic() - t0 < 2.0:
                time.sleep(0.02)
            t0 = time.monotonic()
            while done < 3:
                if dr.check_motion() == 0:
                    done += 1
                    time.sleep(0.05)
                    continue
                done = 0
                if guard and real and not cut:
                    v, now = fz(), time.monotonic() - t0
                    if v is not None and now >= 0.4:                # 출발 흔들림이 지난 뒤부터
                        vals.append((now, v))
                        new = [w for t, w in vals if t > now - 0.15]
                        old = [w for t, w in vals if now - GUARD_T - 0.15 < t <= now - GUARD_T]
                        first = [w for t, w in vals if t < 0.7]
                        if now >= 0.7 and len(new) >= 2:
                            v = sum(new) / len(new)
                            jump = v - sum(old) / len(old) if old else 0.0
                            base = sum(first) / len(first) if first else vals[0][1]
                            if jump >= GUARD or v - base >= GUARD_ALL:
                                cut = True
                                if not move_stop(node, 1):
                                    raise RuntimeError("움직이는 중 멈추기 실패")
                time.sleep(0.02)
            if dr.get_robot_state() != 1:
                raise RuntimeError(f"{what} 중 로봇이 멈춤: 펜던트 알람 확인")
            if not cut:
                now_x = dr.get_current_posx(dr.DR_BASE)[0]
                gp, gr = pos_gap(now_x, x), rot_gap(now_x, x)
                if guard and gp <= NEAR and gr <= NEAR and (gp > POS_TOL or gr > ROT_TOL):
                    print(f"   목표 조금 앞에서 멈춤 ({gp:.1f} mm, {gr:.1f}°) -> 그대로 진행", flush=True)
                elif gp > POS_TOL or gr > ROT_TOL:
                    line(x, [lin, rot])
            if vals:                                             # 힘이 어떻게 변했는지 남김 (안전장치 기준을 다시 볼 때 씀)
                step = max(1, len(vals) // 60)
                for t, w in vals[::step]:
                    append_csv("cup_force.csv", {"실행ID": log.id, "단계": st["n"], "이동": what, "시각(s)": r2(t), "Fz(g)": r2(w), "멈춤": "예" if cut else "아니오"})
            return cut

        def angle():
            return rot_gap(dr.get_current_posx(dr.DR_BASE)[0], pos)

        def back():
            """지금 기울기에서 세움. 60° 한 곳만 들름 (12-16 사용자: 90·77.8·60° 마다 멈칫거림. 바로 와도 계산상 간격 12~13 mm 로 같음).
            60° 는 무게 기준을 잴 때와 같은 길로 멈추려고 남김"""
            c = angle()
            for v in (SLOW_FROM, PRE):
                if c > v + 0.5:
                    slow = angle() > SLOW_FROM + 0.5
                    move(cup_pose(pos, v, length), SLOW_V if slow else RET_V, SLOW_LIN if slow else RET_LIN, f"{v:g}° 로 돌아오기", soft=True)
            now_x = dr.get_current_posx(dr.DR_BASE)[0]
            if pos_gap(now_x, pos) > POS_TOL or rot_gap(now_x, pos) > ROT_TOL:
                move(pos, MOVE_V, LIN_MOVE, "세우기")

        def torque():
            """세운 채 멈춰서 값이 안정될 때까지 기다린 뒤 관절 토크 6 개 (mNm)를 읽음. DIP 이 0 이면 움직이지 않음. 못 읽으면 None"""
            if DIP > 0:
                move(pos[:2] + [pos[2] + DIP] + pos[3:], MOVE_V, LIN_MOVE, f"{DIP:g} mm 위로")
                move(pos, MOVE_V, DIP_V, f"{DIP:g} mm 똑바로 내려오기 (재기 전)", soft=True)
            def read():
                try:
                    v = [1000.0 * float(x) for x in dr.get_joint_torque()[:6]]
                    return v if len(v) == 6 else None
                except Exception:
                    return None

            time.sleep(WAIT)
            t0, seen, calm = time.monotonic(), [], False
            while not calm and time.monotonic() - t0 < CALM_MAX:
                v, now = read(), time.monotonic()
                if v:
                    seen.append((now, v[3] * SCALE[0] + v[4] * SCALE[1]))
                new, old = [x for t, x in seen if t > now - 0.5], [x for t, x in seen if now - 1.0 < t <= now - 0.5]
                if now - t0 >= 1.0 and len(new) >= 3 and len(old) >= 3:
                    calm = abs(sum(new) / len(new) - sum(old) / len(old)) <= CALM
                time.sleep(0.05)
            waited = WAIT + time.monotonic() - t0
            print(f"   {'안정됨' if calm else '!! 다 안정되지 않았지만 그대로 잼'} ({waited:.1f} 초 기다림) -> {MEAS:g} 초 재는 중", flush=True)
            vals, start = [], time.monotonic()
            end = start + MEAS
            while time.monotonic() < end:
                v = read()
                if v:
                    vals.append(v)
                time.sleep(0.05)
            out = [trim_mean(list(v)) for v in zip(*vals)] if vals else None
            rt_compare(st, log, out, len(vals), start, time.monotonic())
            return out

        def twice(what):
            """기준을 잼. 두 번 재면 평균 (실행마다 공통으로 틀리는 부분이 기준 한 번에서 옴, 12-17 분석: 실행 평균 sd 3.0 g / 실행 안 2.3 g)"""
            a = torque()
            # 컵 든 기준은 늘 두 번 (12-17 19:26 사용자: 다시 켜기. 한 번만 재던 18:53~ 11 번은 로봇 - 저울 평균 +2.8, rms 4.8 g.
            # 원인인지는 확인 안 됨: double_meas.csv 의 차이로 한 번만 썼을 때와 비교할 것). 빈손 기준은 scale 일 때만 두 번
            b = torque() if (empty and TWICE and not alone) or (not empty and REF != "1") else None
            if a is None or b is None:
                return a or b
            d = (b[3] - a[3]) * coef[0] + (b[4] - a[4]) * coef[1]
            first = not empty and REF == "wait"
            print(f"   {what} 두 번 잰 차이 {d:+.1f} g -> " + ("첫 값만 씀 (ref=wait)" if first else "평균"), flush=True)
            st.setdefault("twice", {})[what] = d
            append_csv("double_meas.csv", {"실행ID": log.id, "자리": st.get("site"), "무엇": what, "차이(g)": r2(d), "시각": time.strftime("%Y-%m-%d %H:%M:%S")})
            return a if first else [(x + y) / 2 for x, y in zip(a, b)]

        def slipped():
            w0 = log.grip.get(st.get("site", SITE))
            if not real or w0 is None:
                return False
            w = rg.width()
            print(f"   잡은 폭 {w:.1f} mm (잡을 때 {w0:.1f})", flush=True)
            return abs(w - w0) > SLIP

        def joints():
            try:
                return [float(v) for v in dr.get_current_posj()[:6]]
            except Exception:
                return None

        rows = records()
        coef, err, num = fit_scale(rows)                         # twice() 가 씀 (빈손 기준에서도)
        if empty:
            # 손목으로 컵 무게 재기 (12-16 사용자): 빈손으로 컵을 들고 잴 때와 똑같이 60° 기울였다 세우고 잼
            print("   빈손 기준 재기 (손목 J4 컵 무게용): 60° 까지 기울였다 세움", flush=True)
            move(cup_pose(pos, PRE, length), MOVE_V, LIN_MOVE, f"{PRE:g}° 들르기")
            move(pos, MOVE_V, LIN_MOVE, "세우기")
            st["t_empty"], st["q_empty"] = twice("빈손 기준"), joints()
            wp = wp_of(node, log)
            if wp is not None:
                ok = wp.reset()
                time.sleep(0.5)
                v, sp = wp.read()
                st["wp_empty"] = v
                print(f"   workpiece 빈손: reset {'됨' if ok else '안 됨'}, 값 {v} (흔들림 {sp})", flush=True)
                wp_row(log, st.get("site"), "빈손 (reset 뒤)", v, sp, None, None, None)
            return

        back()
        top, bad = reach(dr, pos, length)
        if bad:
            print(f"   길 검사: {top:g}° 까지만 감 ({bad})", flush=True)
        else:
            print(f"   길 검사 통과: {top:g}° 까지", flush=True)
        if top < FIRST + 5.0:
            print("   !! 부을 수 있는 각도까지 못 가서 기울이지 않고 컵을 되돌려 놓음", flush=True)
            st["why"] = f"길 검사 실패: {bad}"
            return
        print(f"   관절 -> 저울 환산: 짝 {num} 개로 맞춤, 평균 오차 ±{err:.0f} g", flush=True)
        if check:
            got = []
            for i in range(1, check + 1):
                move(cup_pose(pos, PRE, length), MOVE_V, LIN_MOVE, f"{PRE:g}° 들르기")
                move(pos, MOVE_V, LIN_MOVE, "세우기")
                t = torque()
                if t is None:
                    print(f"   {i}/{check} 못 읽음", flush=True)
                    continue
                got.append(t[3] * coef[0] + t[4] * coef[1])
                print(f"   {i}/{check} 첫 번째보다 {got[-1] - got[0]:+.1f} g", flush=True)
                append_csv("cup_check.csv", {"실행ID": log.id, "번호": i, **{f"J{k + 1}(mNm)": r2(t[k]) for k in range(6)}, "첫 번째보다(g)": r2(got[-1] - got[0])})
            if len(got) >= 3:
                m = sum(got) / len(got)
                sd = math.sqrt(sum((v - m) ** 2 for v in got) / (len(got) - 1))
                lim = 2.0 * math.sqrt(2.0) * sd                     # 나온 양은 두 번 잰 값의 차이라 흔들림이 1.4 배, 95 % 범위
                print(f"   흔들림: 가장 큰 차이 {max(got) - min(got):.1f} g, 표준편차 {sd:.1f} g -> 나온 양은 대략 ±{lim:.0f} g 까지 틀릴 수 있음 "
                      f"(목표 ±{GOAL_ERR:g} g: {'될 만함' if lim <= GOAL_ERR else '이대로는 모자람'})", flush=True)
            st["why"] = "무게 반복 재기 끝 (붓지 않음)"
            print("   컵을 제자리로", flush=True)
            return
        if st.get("t0") is None:
            # 부은 뒤와 똑같이 60° 에서 세우며 멈춘 상태로 기준을 잼 (관절 마찰 조건을 맞춤). 처음 한 번만. 12-16 09:52 안 들렀더니 -11 g 로 읽음
            print("   기준 무게 재기: 60° 까지 한 번 기울였다 세움 (처음 한 번만)", flush=True)
            move(cup_pose(pos, PRE, length), MOVE_V, LIN_MOVE, f"{PRE:g}° 들르기")
            move(pos, MOVE_V, LIN_MOVE, "세우기")
            st["t0"] = twice("기준")
            wrist_weigh(st, coef, joints(), log)
            wp = wp_of(node, log)
            if wp is not None:
                v, sp = wp.read()
                st["wp_cup"] = v
                j4 = None if st.get("cup") is None or st.get("cup_src") != "J4" else st["cup"] + CUP_G
                sc = st.get("scale_cup")
                print(f"   workpiece 컵 든 값 {v} (빈손 {st.get('wp_empty')}, 흔들림 {sp}) | 손목 J4 "
                      + ("-" if j4 is None else f"{j4:.0f} g") + " | 저울 " + ("-" if sc is None else f"{sc:.0f} g") + " (컵 포함)", flush=True)
                wp_row(log, st.get("site"), "컵 든 처음 (컵 포함 g 비교)", v, sp, st.get("wp_empty"), j4, sc)
            if st.get("cup") is not None and st["cup"] + CUP_G > CUP_TOP:
                st["cup"] = None
            low = None if st.get("cup") is None else cup_low(st["cup"] + CUP_G, goal)       # 손목 J4 를 못 썼으면 들자마자 잰 값으로 (예전처럼)
            if low:
                print(f"   !! {low}. 붓지 않고 제자리로", flush=True)
                st["why"] = low
                return
        if "cup" in st and st["cup"] is None:             # 평소에는 들자마자 잰 값이 없음 -> 손목 값을 못 쓰면 짐작하지 않고 안 부음
            print("   !! 손목으로 컵 무게를 재지 못함. 붓지 않고 제자리로", flush=True)
            st["why"] = "컵 무게를 모름 (손목 J4 로 못 잼)"
            return
        model, cup = learn(rows), st.get("cup", CUP_STD)
        table = pour_table(rows)
        print(f"   각도 식: 첫 붓기 기록 {model['n1']} 개, 그다음 붓기 기록 {model['n2']} 개로 고침 | 컵 {cup + CUP_G:.0f} g (컵 포함)", flush=True)
        while st["est"] < goal - TOL:
            n = st["n"] + 1
            if alone and n > ALONE_MAX:
                st["why"] = f"{ALONE_MAX} 번 부어도 목표에 못 미침"
                break
            hi = min(top, max(FIRST_MAX, st["deep"] + STEP_MAX))
            rem = goal - st["est"]
            if n == 1:
                extra = site_extra(rows, st.get("site"))
                want = max(5.0, rem - max(SHORT_MIN, SHORT * rem) - extra)
                t = table_first(cup, want, goal, table)
                how = f"표 (비슷한 컵 첫 붓기 {sum(abs(x[0] - cup) <= NEAR_CUP for x in table['first'])} 번)"
                if t is None:               # 12-17 사용자: 예전 식은 잘 안 됨 -> 비슷한 컵 기록이 모자라면 모든 컵 첫 붓기 기록으로
                    t = table_first(cup, want, goal, table, near=1e9)
                    how = f"표 (모든 컵 첫 붓기 {len(table['first'])} 번)"
                rec = recommend(n, st["pick"], st["gain"], rem, cup, model) if t is None else t   # 기록이 거의 없을 때만 (예전 식)
                how = "예전 식" if t is None else how
                if extra >= 0.5 and t is not None:
                    how += f", {st.get('site')} 는 첫 번에 더 나오는 편이라 {extra:.0f} g 적게 겨냥"
            else:
                part, cap = next((p, c) for lo, p, c in STAGES if rem > lo)
                info = {}
                rec = table_next(st["deep"], part * rem, table, rem, (st["pick"], st["gain"]), cup - st["est"], info)
                big = after_big(part * rem, table) if st["gain"] >= AFTER_BIG and rem > SMALL_REM else None
                if big is not None:         # 앞에서 많이 쏟아졌으면 더 기울이는 각도를 줄이기만 함 (늘리지 않음)
                    rec = min(rec, st["deep"] + big)
                rec = min(rec, st["deep"] + max(STEP_MIN, cap * (NEAR_CAP if info.get("near") and cup - st["est"] >= HEAVY_LEFT else 1.0)))   # 남은 양에 따른 한 번 최대 (12-16 21:10 남은 24 g 에 +2.2° 해서 40 g 쏟아짐). 비슷한 컵 기록이면 넉넉히   # 남은 양에 따른 한 번 최대 (12-16 21:10 남은 24 g 에 +2.2° 해서 40 g 쏟아짐)
                how = (f"비슷한 컵 기록 {info['near']} 번, " if info.get("near") else "") + f"표 (가장 많이 기울인 {st['deep']:.1f}° 보다 {rec - st['deep']:+.1f}°" + (", 앞에서 많이 나와 조금 덜" if rec < st["deep"] else ", 남은 양이 적어 같은 각도" if rec == st["deep"] else ", 앞에서 거의 안 나와 조금 더" if rem <= SMALL_REM else "") + ")"
            rec = max(PRE + 1, min(hi, rec))
            c = round(rec, 1)                                   # 각도는 묻지 않고 알아서 (12-16 사용자)
            guess = predict(n, c, st["pick"], st["gain"], max(0.0, cup - st["est"]), cup, model)
            print(f"   [{n}번째 붓기] 받는 병 {st['est'] + tare:.0f} -> 목표 {goal + tare:.0f} g (병 포함), 컵 {max(0.0, cup - st['est']) + CUP_G:.0f} g (컵 포함) -> {c:g}° 로 기울임 [{how}], 부은 뒤 예상 {st['est'] + guess + tare:.0f} g" + (f" (지난번 {st['pick']:.1f}° 에서 {st['gain']:+.0f} g)" if n > 1 else "")
                  + ("" if alone else f". {GO:g} 초 뒤 움직임, 손 떼기 (Ctrl+C = 멈춤)"), flush=True)
            time.sleep(0.0 if alone else GO)
            st["n"] = n
            cut, steps = False, way(pos, c, length)
            for i, (v, x) in enumerate(steps):
                first = i == 0
                rot, lin = (MOVE_V, LIN_MOVE) if first else (SLOW_V, SLOW_LIN) if v > SLOW_FROM + 0.5 else (TILT_V, LIN_V)
                cut = move(x, rot, lin, f"{v:g}° 로 기울이기", guard=not first)
                if cut:
                    print(f"   안전장치: {angle():.0f}° 에서 힘이 갑자기 바뀜 -> 돌아옴. 컵이 받는 통에 닿았거나 한꺼번에 나온 것. 닿았으면 q 로 끝내고 up= 을 올릴 것", flush=True)
                    break
            a = angle()
            slip = slipped()
            back()
            t = torque()
            robot = None if t is None or st["t0"] is None else (t[3] - st["t0"][3]) * coef[0] + (t[4] - st["t0"][4]) * coef[1] + coef[2]
            wp = wp_of(node, log)
            st["wp_now"] = wp.read() if wp is not None else (None, None)
            st["once"] = None
            if TWICE and robot is not None and robot >= goal - TOL - FINAL_BAND:   # 멈출지 정하는 측정은 한 번 더 재서 평균 (12-17 사용자)
                t2 = torque()
                if t2 is not None:
                    st["once"] = robot
                    t = [(x + y) / 2 for x, y in zip(t, t2)]
                    robot = (t[3] - st["t0"][3]) * coef[0] + (t[4] - st["t0"][4]) * coef[1] + coef[2]
                    print(f"   목표 근처라 한 번 더 잼: {st['once'] + tare:.0f} -> 평균 {robot + tare:.0f} g (병 포함)", flush=True)
            print(f"   {n}번 {a:.1f}° | 로봇이 잰 받는 병 무게 (병 포함): " + ("못 읽음" if robot is None else f"약 {robot + tare:.0f} g (±{err:.0f})"), flush=True)
            sc, s = None, "r"
            if alone and not real:
                robot = st["est"] + (max(guess, 30.0) if os.environ.get("LABPER_VIRTUAL_DEMO") == "1" else guess)   # 가상 로봇은 힘 값이 없어서 예상대로 나온 것으로 봄 (12-17 GIF 시연: 한 번에 30 g 이상)
            if alone and (cut or robot is None or robot < -5.0):
                s, st["why"] = "q", "안전장치가 멈춤" if cut else "관절 값을 쓸 수 없음"
            while not slip and not alone:
                s = input("      받는 병을 재고 제자리에 놓은 뒤, 병까지 잰 값 넣고 Enter -> 바로 다음 붓기 (r = 관절 값으로, q = 끝): ").strip().lower()
                if s == "r" and (robot is None or robot < -5.0):
                    print("   관절 값을 쓸 수 없음 (못 읽었거나 마이너스). 무게를 넣거나 q", flush=True)
                    continue
                if s in ("r", "q"):
                    break
                if s == "":
                    print(f"   무게를 넣어야 다음으로 감 (안 나왔으면 빈 병 무게 {tare:g})", flush=True)
                    continue
                kind = s[0] if s[0] in "bg" else ""
                try:
                    v = float(s[len(kind):])
                except ValueError:
                    print("   숫자, r, q 중 하나로", flush=True)
                    continue
                if not 0.0 <= v <= 400.0:
                    print("   0~400 사이로", flush=True)
                    continue
                last = st.get("sc", tare) - tare              # 지난번 저울 자갈. 빠진 자갈은 줄지 않음
                fit = [v - tare] if max(-5.0, last - 10.0) <= v - tare <= 300.0 and (robot is None or abs(v - tare - robot) <= 45.0) else []
                if kind:
                    fit = [v if kind == "g" else v - tare]
                    if not -5.0 <= fit[0] <= 300.0:
                        fit = []
                if not fit:                                     # 병을 안 더한 값이나 잘못 친 값으로 기울이지 않게 다시 물음
                    print(f"   병까지 잰 값이 {v:g} g 이면 자갈 {v - tare:.0f} g 인데 관절 값·지난번 무게와 너무 다름. "
                          f"맞으면 b{v:g}, 자갈만 잰 값이면 g{v:g} 로 넣기", flush=True)
                    continue
                sc = max(0.0, fit[0]) + tare
                print(f"   병 포함 {sc:.0f} g 으로 기록 (자갈 {sc - tare:.0f} g, {'자갈만 잰 값' if kind == 'g' else f'병 {tare:g} g 뺌'})", flush=True)
                break
            now = sc - tare if sc is not None else None if robot is None else max(st["est"], robot)   # 지금까지 나온 양: 저울 값이 있으면 저울, 없으면 로봇
            gain = None if now is None else now - st["est"]
            row = {"실행ID": log.id, "자리": st.get("site", SITE), "단계": n, "목표(g)": goal, "컵 처음(g)": r2(cup), "붓기 전 컵(g)": r2(cup - st["est"]), "추천(deg)": r2(rec), "예상 양(g)": r2(guess), "고른 각도(deg)": r2(c),
                                        "실제 각도(deg)": r2(a), "안전장치": "예" if cut else "아니오", "미끄러짐": "예" if slip else "아니오",
                                        "로봇 누적(g)": r2(robot), **{f"J{k + 1} 변화(mNm)": None if robot is None else r2(t[k] - st["t0"][k]) for k in range(6)}, "저울 총(g)": r2(None if sc is None else sc - st.get("before", 0.0)), "이번에 나온 양(g)": r2(gain), "판단": "저울" if sc is not None else "로봇", "잡는 힘(N)": GRIP_N,
                                        "up": LIP_UP, "back": LIP_BACK}
            if real or not alone:                                   # 가상 로봇의 통합 실행은 기록에 섞지 않음
                append_csv("cup_pour6.csv", row)
                save_db(row, st, real=int(real))
            if wp is not None:
                v, sp = st["wp_now"]
                print(f"   workpiece {n}번 뒤 {v} (컵 든 처음 {st.get('wp_cup')}, 차이 "
                      + ("-" if v is None or st.get("wp_cup") is None else f"{v - st['wp_cup']:+.5f}") + ") | 로봇 나온 양 "
                      + ("-" if robot is None else f"{robot:.0f} g") + " | 저울 나온 양 " + ("-" if sc is None else f"{sc - tare:.0f} g"), flush=True)
                wp_row(log, st.get("site"), f"{n}번 붓기 뒤 (나온 양 g 비교)", v, sp, st.get("wp_cup"), robot, None if sc is None else sc - tare)
            st["last"] = (row, robot) if sc is None and robot is not None else None   # 관절 값으로만 끝나면 마지막에 저울로 확인
            if sc is not None:
                print(f"   예상 (병 포함): {st['est'] + guess + tare:.0f} g | 실제 {sc:.0f} g | 차이 {gain - guess:+.0f} g, 남은 컵 무게 (컵 포함) {max(0.0, cup - now) + CUP_G:.0f} g", flush=True)
            st.update(pick=c, gain=gain or 0.0, deep=max(st["deep"], a))
            if now is not None:
                st["est"] = now
                try:                                                # 로봇이 계산한 받는 병 무게(병 포함)를 그대로 알림. 웹은 이 값을 받기만 함 (cup_pour6 줄에 칸을 더하면 옛 파일 머리줄과 어긋나서 따로 보냄)
                    from labper import record_pub
                    record_pub.publish("row", {"실행ID": log.id, "단계": n, "받는 병(g)": round(tare + now), "부은 양(g)": round(tare - EMPTY_G + now)}, "cup_bottle")
                except Exception:
                    pass
            if sc is not None:
                st["sc"] = sc
                prev = st.get("tbl_last", tare)
                if not st.get("tbl"):
                    st["tbl"] = True
                    print(TABLE_HEAD, flush=True)
                print(table_row(n, a, sc - prev, sc, None if robot is None else robot + tare), flush=True)
                st["tbl_last"] = sc
                if robot is not None:
                    print(f"   비교 (병 포함): 저울 {sc:.0f} g | 관절 {robot + tare:.0f} g | 차이 {robot - now:+.0f} g ({'목표 안' if abs(robot - now) <= GOAL_ERR else '목표 벗어남'}, 목표 ±{GOAL_ERR:g} g)", flush=True)
            elif now is not None:                                   # 저울 없이: 로봇 값으로 표 (12-17 사용자)
                prev = st.get("rtbl_last", 0.0)
                if not st.get("rtbl"):
                    st["rtbl"] = True
                    print(ROBOT_HEAD, flush=True)
                print(robot_row(n, a, guess, now - prev, now + tare), flush=True)
                st["rtbl_last"] = now
            if slip:
                st["why"] = "잡은 폭이 바뀜 (컵이 움직인 것으로 보임)"
                break
            if sc is None and s == "q":
                st["why"] = st["why"] if alone else f"사용자가 {n} 번째 뒤 끝냄"
                break
        print(f"   붓기 끝: {st['why'] or ('목표 도달' if st['est'] <= goal + GOAL_ERR else f"목표보다 {st['est'] - goal:.0f} g 넘음")} (받는 병 약 {st['est'] + tare:.0f} g (병 포함)). 컵을 제자리로", flush=True)

    return probe


def check_start(node):
    """움직이기 전 검사. 12-15 21:40: 놓기 전에 그리퍼가 잠겨 컵을 문 채 B 자리에 남은 로봇이
    다음 실행 첫 동작(시작좌표로 관절 이동)에서 충돌(알람 7060) -> 그런 상태면 움직이지 않고 멈춤"""
    import DSR_ROBOT2 as dr
    link.guard(node, dr)                     # 답이 안 오면 끝없이 기다리지 않게 (12-17 18:42 실제: 여기서 160 초 멈춤)
    for c in (dr._ros2_get_current_posj, dr._ros2_get_robot_system):
        while not c.wait_for_service(timeout_sec=2.0):
            print(f"기다리는 중: {c.srv_name} (로봇 브링업이 켜져 있는지 확인)", flush=True)
    if dr.get_robot_system() == 0:                              # 실제 로봇
        pour_move.Gripper().status()                            # 잠겼으면 여기서 오류
    q = [float(v) for v in dr.get_current_posj()]
    if any(max(abs(a - b) for a, b in zip(q, j)) < 12.0 for j in (GRAB_J, GRAB_C_J, pour_move.A_J)):
        raise RuntimeError("로봇이 A, B, C 자리에 내려가 있음 (이대로 시작하면 부딪힘). 그리퍼를 벌리고 펜던트로 똑바로 위로 240 mm 올린 뒤 다시 실행")


def method_name():
    """무게 재는 방법 이름 -> cup_pours.method. 재는 방법을 바꾸면 여기 이름도 새로 정할 것 (12-17 사용자: 방법별로 비교)
    "dip+기준1번": 컵 든 기준을 한 번만 잼 (12-17 18:53 ~ 19:26 무렵). 예전 "dip" 과는 목표 근처에서 한 번 더 재는 것이 다름
    예전 기록: "dip 없음" (~12-16 19:18), "dip" (~12-17 10:57), "dip+기준2번" (12-17 11:06~)"""
    dip = "dip 없음" if DIP <= 0 else "dip" if DIP == 10.0 else f"dip{DIP:g}"
    return dip + REFS[REF] + ("" if TWICE else "+끝1번")      # 12-17 20:55: 끝1번 = 빈손·목표 근처도 한 번만


def save_db(row, st, **more):
    """붓기 한 줄을 pour.db 의 cup_pours 에도 남김. 실패하면 알리기만 하고 계속 (CSV 에는 남아 있음)"""
    if st.get("t0"):                                            # 붓기 전 기준 토크 (DB 에만)
        more.update({f"base_j{k + 1}_mnm": r2(st["t0"][k]) for k in range(6)})
    more["method"] = method_name()
    _, err = pour_db.save_cup(row, st.get("site", SITE), at=time.strftime("%Y-%m-%d %H:%M:%S"), **more)
    if err:
        print(f"   !! DB 저장 실패 (CSV 에는 남음): {err}", flush=True)


def check_scale(st):
    """관절 값(r)으로만 부었으면 다 끝난 뒤 저울 값을 한 번 받아 비교하고 기록 (다음 실행부터 환산에 쓰임). 로봇은 안 움직임"""
    if not st.get("last"):
        return
    row, robot = st["last"]
    while True:
        s = input("받는 병을 재서 넣기 (병 포함, 그냥 Enter = 안 재고 끝): ").strip()
        if not s:
            return
        try:
            v = float(s)
        except ValueError:
            print("   숫자로", flush=True)
            continue
        if abs(v - EMPTY_G - robot) <= 60.0:
            break
        print(f"   관절 값 {robot + EMPTY_G:.0f} g 과 너무 다름. 병까지 잰 값인지 보고 다시", flush=True)
    diff = robot + EMPTY_G - v
    row = {**row, "저울 총(g)": r2(v), "판단": "끝나고 저울"}
    append_csv("cup_pour6.csv", row)
    save_db(row, st)                            # 같은 붓기 줄에 저울 값만 채워짐
    print(f"마지막 비교 (병 포함): 저울 {v:.0f} g | 관절 {robot + EMPTY_G:.0f} g | 차이 {diff:+.0f} g ({'목표 안' if abs(diff) <= GOAL_ERR else '목표 벗어남'}, 목표 ±{GOAL_ERR:g} g)", flush=True)


def main():
    global DIP
    opts = dict(a.split("=", 1) for a in sys.argv[1:] if "=" in a)
    usage = "쓰는 법: cup_pour [target=180] [up=42] [back=0] [stand=235] [check=10] [site=a] [dip=10]  (target = 다 부은 뒤 받는 병 무게 g, 병 80 g 포함, 90~230. site = 컵을 꽂은 자리 a, b, c, 기본 b)"
    if any("=" not in a for a in sys.argv[1:]) or set(opts) - {"target", "up", "back", "stand", "check", "site", "dip"}:
        sys.exit(usage)
    try:
        target = float(opts.get("target", 100 + EMPTY_G)) - EMPTY_G   # 넣는 값은 병 포함, 안에서는 자갈만 (12-16 사용자)
        back = float(opts.get("back", LIP_BACK))
        check = int(opts.get("check", 0))
        up = float(opts.get("up", LIP_UP))
        stand_z = float(opts.get("stand", STAND_Z))
        dip = float(opts.get("dip", DIP))
    except ValueError:
        sys.exit(usage)
    if not 10 <= target <= 150 or ("check" in opts and not 3 <= check <= 30) or not -20 <= up <= 60 or not -20 <= back <= 60 or not 205 <= stand_z <= 300 or not 0 <= dip <= 20:
        sys.exit(usage)
    DIP = dip

    site = opts.get("site", SITE).upper()
    if site not in ("A", "B", "C"):
        sys.exit(usage)
    globals()["SITE"] = site                    # 컵을 꽂은 자리 (12-16 사용자: A 자리로도)
    globals()["STAND_Z"] = stand_z
    globals()["LIP_BACK"] = back
    globals()["LIP_UP"] = up                    # cup_pose 가 읽음

    from labper.run_log import Log
    old = os.environ.get("LABPER_RECORD")      # 실행 신호는 아래 RunSignal 하나만 냄 (pour_test 와 같은 방식)
    os.environ["LABPER_RECORD"] = "0"
    run_log = Log("cup_pour")
    if old is None:
        del os.environ["LABPER_RECORD"]
    else:
        os.environ["LABPER_RECORD"] = old

    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    node = rclpy.create_node("cup_pour", namespace=ROBOT_ID)
    DR_init.__dsr__node = node
    sig = run_signal.RunSignal("cup_pour").start()
    log = RunLog(True, prefix="cup_")
    st = new_state(site=SITE)
    result, code = "오류", 1
    print(f"컵 붓기: {SITE} 자리 컵, 잡는 높이 Z {pour_move.B_X[2] - GRIP_DOWN:.1f}, {GRIP_N:g} N | 목표 받는 병 {target + EMPTY_G:g} g (병 포함, 자갈 {target:g} g) | "
          f"입구 높이 병 때보다 {up:+g} mm, 가운데보다 {back:g} mm 뒤", flush=True)
    try:
        while not check:
            s = input(f"자갈을 담은 컵 무게 (컵까지, 빈 컵 {CUP_G:g} g) 넣고 Enter: ").strip()
            try:
                cup = float(s) - CUP_G
            except ValueError:
                print("   숫자로", flush=True)
                continue
            if not 40.0 <= cup <= 300.0:
                print(f"   컵 포함 {40 + CUP_G:.0f}~{300 + CUP_G:.0f} g 사이여야 함", flush=True)
            elif cup < target + 10.0:
                print(f"   컵 포함 {cup + CUP_G:.0f} g 으로는 모자람. 컵 포함 {target + 10.0 + CUP_G:.0f} g 넘게 담아 주세요", flush=True)
            else:
                st["cup"] = cup
                print(f"   컵 포함 {cup + CUP_G:.0f} g (자갈 {cup:.0f} g)", flush=True)
                break
        if site == "A":
            print("   !! A 자리에서 옮길 때 B 자리 위를 낮게 지나감: B 자리에 병이 없는지 확인", flush=True)
        input("로봇이 움직입니다. 비상정지에 손을 두고 Enter (취소 Ctrl+C): ")
        check_start(node)
        with cup_coords():
            pour_move.run(node, True, log, bottles=SITE, tilt_probe=make_probe(node, log, target, st, GRIP_TO_LIP, check), lift_zero=True, lift_weigh=False)
        result, code = "완료", 0
        check_scale(st)
    except (KeyboardInterrupt, EOFError):
        print("\n중단", flush=True)
        result = "중단"
        stop_robot(node)
    except Exception as e:
        print(f"\n오류로 멈춤: {e}", flush=True)
        run_log.error(e)
        stop_robot(node)
    finally:
        log.end(result)
        sig.stop(result)
        print(f"결과: {result} | 붓기 {st['n']} 번, 받는 병 약 {st['est'] + EMPTY_G:.0f} g (병 포함) | 기록 {pour_move.LOG_DIR}/cup_pour6.csv", flush=True)
        run_log.close(result)
        node.destroy_node()
        rclpy.shutdown()
    sys.exit(code)


if __name__ == "__main__":
    main()
