# -*- coding: utf-8 -*-
# ============================================================
# wipe_move: 걸레질 (2026-12-15 사용자 요청)
#   (2,0) 에 놓인 납작한 걸레를 잡아, 병이 있는 칸 (1,3) (0,1) (0,0) 을 뺀 나머지 칸을 지그재그로 문지르고
#   걸레를 (2,0) 에 다시 놓은 뒤 시작좌표로.
#   걸레 잡기: 그리퍼를 벌린 채 순응제어로 천천히 내려가 손끝이 바닥에 닿으면 멈춤 -> 아래로 GRIP_PRESS N 누른 채 그리퍼를 닫음
#              (손끝이 바닥을 따라 오므라들며 걸레를 집음. 닫는 동안 손끝 높이가 바뀌어도 순응제어라 팔이 따라감)
#   문지르기: 순응제어 + 아래로 press N (set_desired_force) 를 건 채 직선 이동. 바닥을 따라 갈 수 있는 곳은 들지 않고 이어서 감.
#             못 이어 가는 곳은 힘을 풀고 LOW_Z (바닥 + 60 mm) 로 들어 받침을 옆으로 돌아 옮긴 뒤 다시 내려가 누름
#             (12-15 가상 ikin: 앞쪽은 병 위 높이까지 못 들어서 병 위로 넘지 않음). 끝나면 같은 방법으로 걸레 자리로 돌아감.
#   기울기: 손끝 위치는 그대로, 그리퍼를 x 에 따라 기울임 (로봇 쪽 x<=300 안쪽 tilt°, 가운데 0°, 앞쪽 x>=658 바깥 tilt°).
#   지그재그: 칸(격자 간격 150 mm) 9 개를 이어 붙인 넓이를 Y 방향 줄로 나누고 pitch mm 마다 한 줄씩 왕복.
#             받침(75 mm 정사각형)에서 TCP 가 clear mm 안으로는 안 들어가게 줄을 끊음. 바깥 테두리는 edge mm 안쪽까지만.
#   좌표: 사진에 적힌 칸 좌표 (DR_BASE). 바닥 Z 25.77 (사용자 알림, 손끝이 바닥에 닿는 TCP Z),
#         받침 높이 40·폭 75, 병 높이 190·폭 65 (사용자 알림). 병 꼭대기 = 바닥 + 40 + 190 으로 넉넉히 잡음.
#   자세: 그리퍼가 아래를 보는 자세. lid_close 의 PLACE_X (뚜껑을 바닥 근처에 내려놓는 자세, 실제 로봇에서 쓰는 값) 와 같은 방향.
#   경로 검사: 움직이기 전에 지나는 모든 점을 ikin 으로 확인 (pour_move 와 같은 검사: 도달·관절 한계·손목 특이점·팔 모양).
#     병·받침 충돌: 그리퍼·손목(link_5, 6) 모양으로 계획·경로 검사에서 COLLIDE_MARGIN(20 mm) 안으로 안 가게 함 (12-15).
#     !! 팔뚝(link_4)·들고 옮길 때 매달린 걸레는 계획에서 못 봄 -> 처음에는 dry 로 걸레 없이 띄워서 지나가 보며 눈으로 확인 !!
# !! 로봇과 그리퍼가 움직임. 비상정지 버튼에 손을 두고 실행할 것 !!
#
# [준비] pour_move 와 같음. 걸레는 (2,0) 가운데에 평평하게
# [실행]
#   ros2 run labper wipe_viz                    RViz 에 책상·받침·병·걸레·경로를 띄우고 wipe_move 가 가는 곳을 따라 그림 (가상 로봇과 같이)
#   ros2 run labper wipe_move plan              로봇 없이 경로만 계산해 보여 주고 logs/wipe_plan.png 로 그림 저장
#   ros2 run labper wipe_move check             움직이지 않고 ikin 으로만: 각 칸·칸 끝·로봇 쪽 한 줄(x 268)에 아래 보는 자세로 닿는지 표로
#   ros2 run labper wipe_move grab              걸레 집기만 시험: 내려가 닿으면 누른 채 집고 grab_lift(50) mm 들어 보여 줌 -> Enter -> 다시 놓고 복귀
#   ros2 run labper wipe_move dry               걸레 없이, 바닥에서 dry_z(30) mm 띄워 같은 길을 감 (힘·그리퍼 안 씀). 처음엔 이걸로
#   ros2 run labper wipe_move                   걸레 잡고 문지르기. 무리(줄 묶음)마다 Enter
#   ros2 run labper wipe_move auto              Enter 없이 끝까지 (출발 전 1 초 알림)
#   옵션: press=10 (N, 문지르는 힘) pitch=60 (줄 간격 mm, 걸레 25 cm 라 12-15 30 -> 60 으로 경로 절반) clear=45 (받침과 TCP 거리 mm) edge=15 (바깥 테두리 mm) tilt=20 (deg)
#         m13=50 (병 (1,3) 만 그리퍼·손목과 띄우는 거리 mm, 카메라 때문. 나머지는 20. 12-15 사용자: 실제 로봇에서 끝까지 된 50 을 기본으로)
#         vel=70 (문지르는 속도 mm/s, 2026-12-15 사용자 요청 40 -> 70) open=60 (걸레 잡기 전 그리퍼 폭 mm) dry_z=30 grab_lift=50 (grab 에서 드는 높이 mm)
#   -> 처음에는 sodvir(가상 로봇)로 끝까지 도는지 확인할 것 (가상은 그리퍼·힘을 건너뛰고 움직이기만 함)
# [중단] Ctrl+C : 그 자리에서 멈추고 힘 제어를 풀고 종료 (걸레는 잡은 채)
# [충돌] 제어기가 충돌 감지 등으로 로봇을 세우면 (12-18 사용자): 끝내지 않고 까닭을 보여 줌 -> 사람이 확인하고 Enter (웹은 이어 하기)
#        -> 복구(서보 켜기·안전 정지 해제, 자동 모드) -> 남은 누르는 힘·순응제어를 끄고 이어서 함 (collision, 뚜껑·붓기와 같음)
#        이동은 같은 목표를 다시 보내고, 그 밖의 단계는 처음부터 다시 함. 문지르기는 멈춘 자리에서 들었다 다시 내려와 남은 줄부터
#        옆 힘·높이 기준으로 이 프로그램이 스스로 멈춘 것은 예전처럼 오류로 끝냄 (로봇이 멈춘 상태가 아니므로)
# [기록] labper/logs/wipe_move.csv  : 문지르는 동안 읽은 값 (묶음, 줄, X Y Z, Fx Fy Fz)
#        labper/logs/wipe_runs.csv  : 실행 1 번당 1 줄
#        labper/logs/wipe_steps.csv : 단계마다 1 줄 (pour_move 의 RunLog)
# ============================================================
import contextlib
import datetime
import math
import os
import sys
import time

# --- 바닥·병 (사진의 칸 좌표, DR_BASE mm) ---
TABLE_Z = 25.77                    # 손끝이 바닥에 닿는 TCP Z (사용자가 펜던트로 잰 값)
ROW_X = {0: 718.0, 1: 568.0, 2: 418.0, 3: 268.0}   # 3 = 로봇 쪽 한 줄 더 (2026-12-15 사용자 알림, x 는 2 줄에서 150 mm 로봇 쪽으로 어림)
COL_Y = {0: 221.0, 1: 71.0, 2: -79.0, 3: -229.0}
CELL = 150.0                       # 칸 간격
BOTTLES = {(1, 3): (571.0, -225.0), (0, 1): (718.0, 71.0), (0, 0): (718.0, 221.0)}   # 병(받침) 가운데
NO_WIPE = {(0, 1), (0, 2), (0, 3), (1, 3)}   # 병이 없어도 안 닦는 칸 (2026-12-16 사용자 요청: (0,1)(0,2)(0,3)(1,3) 빼고 닦음. (0,0) 은 병이라 원래 빠짐)
RAG_CELL = (2, 0)                  # 걸레가 놓인 칸, 끝나면 여기에 다시 놓음
HOLDER_W, HOLDER_H = 75.0, 40.0    # 초록 받침 폭·높이
BOTTLE_W, BOTTLE_H = 65.0, 190.0   # 병 폭·높이
TOP_Z = TABLE_Z + HOLDER_H + BOTTLE_H   # 병 꼭대기 (병 바닥이 받침 윗면에 있다고 보고 넉넉히)
SAFE_Z = TOP_Z + 60.0              # 걸레 자리(로봇 가까운 쪽) 위로 들어 옮기는 높이. 앞쪽(x 568 바깥, x 658 이상)은 이 높이에 못 감 (가상 ikin 12-15)
LOW_Z = TABLE_Z + 60.0             # 문지르는 중 들어서 옮길 때 높이: 받침(40) 보다 높고 앞쪽에서도 닿는 높이. 병 위로는 안 지나고 옆으로 돌아감
J3_MIN = 15.0                      # 경로 검사: J3 가 이보다 작으면 팔이 거의 다 펴진 것 -> 출발 안 함
                                   # (12-15 실제 로봇: (760,-223) 에서 Z 86 으로 들다 J3 14.4° 에서 목표 1.4~2.2 mm 앞에 멈춤)
LIFT_ZONE = (700.0, -150.0)        # x 이상·y 이보다 작은 곳((0,3) 끝)에서는 들거나 내리지 않음: 바닥에 댄 채 y -150 까지 와서 듦
REACH_CUT = (700.0, -225.0)        # x 이상에서 y 이보다 작으면 안 감: TILT_03 12° 로 x 760 y -237 J3 13°, -247 J3 8°, -257 이하 못 감 (가상 ikin 12-15)
FRONT_X = 760.0                    # 맨 앞 줄 x 상한 (778 은 (0,3) 쪽에서 팔이 거의 다 펴짐, 가상 ikin 12-15)
TILT_03, TILT_03_Y = 12.0, (-40.0, -90.0)   # (0,3) 근처 바깥 기울기 상한 (deg) 과 줄이기 시작·끝 y (가상 ikin + 충돌 모형 12-15:
                                   # x 735~760 은 5~12° 로 y -250 까지 닿고 안 부딪힘. 20° 는 손목이 병 (1,3) 쪽으로 가서 부딪힘)
TILT_IN_X, TILT_OUT_X = (300.0, 418.0), (568.0, 658.0)   # 그리퍼 기울기: x <= 300 안쪽 tilt°, 418~568 0°, >= 658 바깥 tilt°, 사이는 고르게
                                   # (가상 ikin 12-15: 0° 로는 x 718 의 가장자리·x 748 이상, x 208~268 가운데를 못 감. 20° 면 다 닿음)
APPROACH = 20.0                    # 이 높이(바닥 위 mm)까지는 보통 이동, 그 아래는 닿으면 멈추며 내려감

# --- 힘·속도 ---
DOWN_VEL, TOUCH_N, TOUCH_LOW = 10.0, 6.0, 20.0  # 내려가는 속도 mm/s, 닿은 것으로 보는 힘 N, 목표 = 바닥보다 이만큼 아래
                                                 # (순응제어 강성 1000 N/m 라 바닥에 막히면 목표까지 남은 mm 만큼 N 이 걸림: 20 mm 면 최대 약 20 N)
GRIP_PRESS = 5.0                   # 걸레를 집는 동안 아래로 누르는 힘 (N)
RAG_MIN_W = 0.5                    # 닫은 폭이 이보다 작으면 걸레를 못 집은 것 (손가락끼리 맞닿음)
SIM_OPEN_RAD, SIM_CLOSED_RAD = -0.558505, 0.785398   # 가상 그리퍼(gripper_virtual_node) 손가락 관절: 벌림 / 닫힘 (URDF 한계)
SIM_RAG_W = 5.0                    # 가상 로봇에서 걸레를 집었을 때 보여 줄 폭 (mm, 그림용)
DOWN_STIFF = [1000.0, 1000.0, 1000.0, 200.0, 200.0, 200.0]   # lid_close 의 DOWN_STIFF 와 같음
WIPE_STIFF = [3000.0, 3000.0, 500.0, 200.0, 200.0, 200.0]    # 문지를 때: 옆으로는 단단히(길을 따라), 위아래는 부드럽게
SIDE_N, SIDE_N_FAST, FAST_RUB = 30.0, 40.0, 250.0   # 문지르는 동안 옆 힘이 이보다 크면 걸린 것으로 보고 멈춤 (N). 문지르는 속도가 FAST_RUB 보다 빠르면 옆 힘 기준 40 N (12-16 사용자: 36 -> 40). 12-16 350 mm/s 에서 묶음 1 줄 4 가 늘 26~31 N (걸린 것 없이 18:23 에 31 N 으로 멈춤)
RISE_MAX, SINK_MAX = 15.0, 8.0     # 문지르는 동안 바닥보다 이만큼 위로 뜨거나 아래로 들어가면 멈춤 (mm)
POLL = 0.15                        # 문지르는 동안 읽는 간격 (s). 힘과 위치를 번갈아 읽어 각각 약 3 번/s
FAST, SLOW = 120.0, 50.0           # 빈 공간 직선 이동 / 바닥·받침 근처 (mm/s). pour_move 의 FAST·SLOW 와 같음 (12-15 80/30 에서 올림)
WIPE_ACC_K, WIPE_ACC_MIN = 2.0, 200.0   # 문지를 때 가속도 = max(속도 x 2, 200) mm/s². 예전엔 가속도 = 속도라 70 mm/s 까지 1 초 걸려
                                        # 30 mm 옆 이동은 최고 속도에 못 닿고 평균 34 mm/s 였음 (가상 12-15)
SIM_TIP = 28.1                     # 가상 로봇: pour_move 의 TCP_SIM 끝보다 손가락 모형(inner_finger) 끝이 이만큼 더 아래 (wipe_viz 로 잰 값 12-15)
SIM_TIP_HALF = 13.0                # 가상 로봇: 닫은 손끝 반폭 (mm, 모형 12 + 여유). 기울이면 모서리가 손끝보다 반폭 x sin(기울기) 내려가
                                   # 책상을 뚫어서 (12-15 2.2 mm), 바닥 근처 목표를 그만큼 올림. 0° 인 곳은 그대로.
                                   # 실제 로봇은 힘제어로 바닥에 닿은 만큼만 누르므로 해당 없음
TCP_WIPE_SIM = "GripperDA_v1_wipe_sim"   # 그래서 가상 걸레질은 TCP 를 손가락 끝까지 내린 것으로 씀 -> Z 25.77 이면 모형 손끝이 책상 면에 닿음
# --- 병·받침과 부딪히는지 (경로 검사에서 모든 점을 봄, 실제·가상 같음) ---
# 그리퍼 몸통: 손끝 TCP 좌표계(z = 손끝 방향, 0 = 닫은 손끝) 에서 높이별 상자 (z0, z1, x0, x1, y0, y1) mm.
# 가상 모형(rg2 STL + TF) 을 벌림 60 mm·닫힘 5 mm 두 상태로 재서 합친 것 (12-15). x = 손가락이 벌어지는 방향
GRIP_BOXES = [
    (-233, -220, -39, 34, -39, 38), (-220, -200, -42, 37, -38, 39), (-200, -180, -40, 37, -19, 24),
    (-180, -160, -40, 36, -19, 23), (-160, -140, -11, 20, -16, 21), (-140, -120, -32, 28, -17, 21),
    (-120, -100, -36, 32, -17, 21), (-100, -80, -50, 45, -17, 21), (-80, -60, -63, 59, -10, 13),
    (-60, -40, -56, 51, -10, 13), (-40, -20, -50, 46, -10, 13), (-20, 0.5, -50, 46, -10, 13),
]
# 플랜지 위 손목: 로봇 메쉬(MF0609_6_0, 5_0 collision dae) 를 TF 로 재서 (12-15). 툴 z 축을 축으로 하는 원통 (z0, z1, 반지름) mm.
# link_5 는 J6 로 돌아가므로 둘레 전체(반지름). 원통은 10 mm 원판으로 쌓아 봄 (12-15 상자로 보던 것을 원통으로: 모서리만큼 과하게 막던 것)
GRIP_CYLS = [
    (-292, -233, 48.0),                    # link_6
    (-300, -292, 48.0),                    # link_5 아래 목
    (-420, -300, 96.0),                    # link_5 몸통 (옆으로 튀어나온 관절 덮개 포함, 반지름 96)
    (-465, -420, 46.0),                    # link_5 위
]                                          # link_4(팔뚝) 는 J5 에 따라 바뀌어 여기서는 못 봄 -> 가상 실행 때 wipe_viz 가 TF 로 확인
CYL_STEP = 10.0
_CYL_PTS = None


def _cyl_points():
    """GRIP_CYLS 를 툴 좌표의 점들로: 높이 CYL_STEP 마다 원판 (가운데 + 반지름 1/3, 2/3, 1 의 원, 바깥 원은 24 점).
    받침·병 상자는 여유를 더하면 가장 작은 쪽 폭도 100 mm 넘어서 점 사이로 빠져나갈 틈이 없음 (테두리 사이 오차 1 mm 아래)"""
    global _CYL_PTS
    if _CYL_PTS is None:
        import numpy as np
        pts = []
        for z0, z1, r in GRIP_CYLS:
            n = max(1, math.ceil((z1 - z0) / CYL_STEP))
            for k in range(n + 1):
                z = z0 + (z1 - z0) * k / n
                pts.append((0.0, 0.0, z))
                for frac, m in ((1 / 3, 8), (2 / 3, 16), (1.0, 24)):
                    for j in range(m):
                        a = 2 * math.pi * j / m
                        pts.append((r * frac * math.cos(a), r * frac * math.sin(a), z))
        _CYL_PTS = np.array(pts)
    return _CYL_PTS
EXTRA_MARGIN = {(1, 3): 30.0}      # 병·받침마다 COLLIDE_MARGIN 에 옆(수평)으로만 더하는 여유 (mm). (1,3): 로봇에 단 카메라가 모형에 없고
                                   # (1,2) -> (1,3) 쪽을 지날 때 걸림 (12-15 사용자 알림) -> 총 50 mm (12-15 사용자: 40 -> 50 기본). 옵션 m13=(총 여유 mm) 로 바꿈
                                   # 위아래는 COLLIDE_MARGIN 만 (카메라는 옆으로 튀어나옴, 12-15 사용자 요청)
COLLIDE_MARGIN = 20.0              # 병·받침 상자를 이만큼 키워서 봄 (mm). 이 안에 그리퍼가 들어가면 경로 검사에서 멈춤
FAR_GAP = 400.0                    # 받침에서 이보다 멀면 충돌 계산 건너뜀: 손목 위 끝(465 mm)·기울기 30° 면 233 + 상자 대각 136 + 여유
CAP_H = 20.0                       # 병 뚜껑 높이 어림


def obstacles():
    """(이름, 가운데 xyz, 반 크기 xyz, 더할 여유 mm) : 받침·병(뚜껑 포함)"""
    out = []
    for (r, c), (bx, by) in BOTTLES.items():
        ex = EXTRA_MARGIN.get((r, c), 0.0)
        out.append((f"받침({r},{c})", (bx, by, TABLE_Z + HOLDER_H / 2), (HOLDER_W / 2, HOLDER_W / 2, HOLDER_H / 2), ex))
        h = BOTTLE_H + CAP_H
        out.append((f"병({r},{c})", (bx, by, TABLE_Z + HOLDER_H + h / 2), (BOTTLE_W / 2, BOTTLE_W / 2, h / 2), ex))
    return out


def tool_rot(p):
    """posx [x,y,z,a,b,c] (ZYZ, 도) -> 3x3 회전 (열 = 툴 x, y, z 축)"""
    a, b, c = (math.radians(v) for v in p[3:6])
    ca, sa, cb, sb, cc, sc = math.cos(a), math.sin(a), math.cos(b), math.sin(b), math.cos(c), math.sin(c)
    return [[ca * cb * cc - sa * sc, -ca * cb * sc - sa * cc, ca * sb],
            [sa * cb * cc + ca * sc, -sa * cb * sc + ca * cc, sa * sb],
            [-sb * cc, sb * sc, cb]]


def _overlap(c, u, e, b, h):
    """회전 상자(가운데 c, 축 u[i], 반 크기 e) 와 축 나란한 상자(가운데 b, 반 크기 h) 가 겹치는지 (분리축 15 개)"""
    d = [c[i] - b[i] for i in range(3)]
    axes = [(1, 0, 0), (0, 1, 0), (0, 0, 1)] + [tuple(v) for v in u]
    for i in range(3):
        for j in range(3):
            a, w = axes[i], u[j]
            x = (a[1] * w[2] - a[2] * w[1], a[2] * w[0] - a[0] * w[2], a[0] * w[1] - a[1] * w[0])
            if sum(v * v for v in x) > 1e-9:
                axes.append(x)
    for a in axes:
        ra = sum(e[k] * abs(sum(u[k][m] * a[m] for m in range(3))) for k in range(3))
        rb = sum(h[m] * abs(a[m]) for m in range(3))
        if abs(sum(d[m] * a[m] for m in range(3))) > ra + rb:
            return False
    return True


def collide(p, margin=COLLIDE_MARGIN):
    """손끝 자세 p 에서 그리퍼·손목이 병·받침과 겹치면 그 이름, 아니면 None.
    병·받침 상자를 옆으로 margin + EXTRA_MARGIN, 위아래로 margin 만큼 키워서 봄"""
    R = tool_rot(p)
    u = [[R[0][k], R[1][k], R[2][k]] for k in range(3)]          # 툴 x, y, z 축 (베이스 기준)
    obs = [(name, b, (h[0] + margin + ex, h[1] + margin + ex, h[2] + margin)) for name, b, h, ex in obstacles()]
    for z0, z1, x0, x1, y0, y1 in GRIP_BOXES:                   # 그리퍼: 회전 상자
        lc = ((x0 + x1) / 2, (y0 + y1) / 2, (z0 + z1) / 2)
        c = [p[i] + sum(u[k][i] * lc[k] for k in range(3)) for i in range(3)]
        e = ((x1 - x0) / 2, (y1 - y0) / 2, (z1 - z0) / 2)
        rad = math.sqrt(e[0] ** 2 + e[1] ** 2 + e[2] ** 2)
        for name, b, h in obs:
            gap = math.sqrt(sum(max(0.0, abs(c[i] - b[i]) - h[i]) ** 2 for i in range(3)))
            if gap > rad:                                          # 외접구가 안 닿으면 볼 필요 없음
                continue
            if _overlap(c, u, e, b, h):
                return name + " (그리퍼)"
    import numpy as np
    W = _cyl_points() @ np.array(R).T + np.array(p[:3])          # 손목 원통 위 점들 (베이스 mm)
    for name, b, h in obs:
        if (np.abs(W - np.array(b)) <= np.array(h)).all(axis=1).any():
            return name + " (손목)"
    return None


LIFT_COST = 120.0                  # 순서 고를 때 들고 내리기 1 번의 비용 (mm 로 셈: 위아래 60 mm 씩)
ORDER_MAX, FLIP_MAX = 7, 6         # 덩어리가 이 수 이하면 순서를 모두 / 시작 쪽까지 모두 해 봄
TRIM = 2.0                         # 줄 끝을 이만큼 안쪽으로 (경계 바로 위 점이 검사에서 걸리지 않게)
SAMPLE = 5.0                       # 이어 가도 되는지 볼 때 선 위를 이 간격(mm)으로 확인


# ============================================================
# 경로 계획 (로봇 없이 계산)
# ============================================================
def wipe_cells():
    return [(r, c) for r in ROW_X for c in COL_Y if (r, c) not in BOTTLES and (r, c) not in NO_WIPE]


def holder_gap(x, y):
    """(x, y) 에서 가장 가까운 받침 가장자리까지 거리 (받침 안이면 0)"""
    h = HOLDER_W / 2
    return min(math.hypot(max(0.0, abs(x - bx) - h), max(0.0, abs(y - by) - h)) for bx, by in BOTTLES.values())


def tilt_at(x, tilt, y=None):
    """(x, y) 에서 그리퍼 기울기 (deg). - 안쪽(손끝이 손목보다 로봇 쪽), + 바깥쪽.
    (0,3) 근처(바깥 기울기 구간에서 y <= TILT_03_Y[0]) 는 바깥 기울기를 TILT_03 까지 줄임 (손목이 병 (1,3) 쪽으로 기울어서)"""
    (i0, i1), (o0, o1) = TILT_IN_X, TILT_OUT_X
    if x <= i0:
        return -tilt
    if x < i1:
        return -tilt * (i1 - x) / (i1 - i0)
    if x <= o0:
        return 0.0
    t = tilt * (x - o0) / (o1 - o0) if x < o1 else tilt
    if y is not None and y < TILT_03_Y[0]:
        k = min(1.0, (TILT_03_Y[0] - y) / (TILT_03_Y[0] - TILT_03_Y[1]))   # y -40 -> -90 사이 고르게 (늦게 줄이면 y -80~-100 에서 손목이 병 (1,3) 에 걸림)
        t = min(t, tilt + (min(tilt, TILT_03) - tilt) * k)
    return t


def tool_pose(x, y, z, tilt):
    """손끝 (x, y, z) 의 자세 posx: 아래를 보고 x 에 따라 tilt° 기울임. 손가락 방향은 lid_close PLACE_X 와 같게 (run() 의 P 와 같음)"""
    from labper.lid_close import PLACE_X
    th = tilt_at(x, tilt, y)
    a = math.degrees(math.atan2(y, x)) + 180.0
    return [x, y, z, a, th - 180.0, a - (PLACE_X[3] - PLACE_X[5])]


def make_plan(pitch=60.0, clear=45.0, edge=15.0, tilt=20.0):
    """지그재그 줄과 순서. 반환: groups = [[(x, y), ...], ...] (한 묶음 = 바닥에 댄 채 이어 가는 점들), 넓이 정보
    손끝이 받침에서 clear 이상 떨어지고, 그 자세의 그리퍼·손목이 병·받침(+COLLIDE_MARGIN) 과 겹치지 않는 곳만 지나감"""
    cells = wipe_cells()
    hits = {}

    def body_ok(x, y, z):
        k = (round(x, 1), round(y, 1), z)
        if k not in hits:                                   # 받침에서 FAR_GAP 넘게 떨어지면 몸통(손목 포함)이 닿을 수 없음
            hits[k] = holder_gap(x, y) > FAR_GAP or collide(tool_pose(x, y, z, tilt)) is None
        return hits[k]
    half = CELL / 2
    tiles = [(ROW_X[r] - half, ROW_X[r] + half, COL_Y[c] - half, COL_Y[c] + half) for r, c in cells]
    x_lo, x_hi = min(t[0] for t in tiles) + edge, max(t[1] for t in tiles) - edge
    x_hi = min(x_hi, FRONT_X)                                # 맨 앞 줄 (x 778 은 (0,3) 쪽에서 팔이 거의 다 펴짐)
    y_lo, y_hi = min(t[2] for t in tiles) + edge, max(t[3] for t in tiles) - edge

    def inside(x, y):
        if not (x_lo - 1e-6 <= x <= x_hi + 1e-6 and y_lo - 1e-6 <= y <= y_hi + 1e-6):
            return False
        if not any(t[0] - 1e-6 <= x <= t[1] + 1e-6 and t[2] - 1e-6 <= y <= t[3] + 1e-6 for t in tiles):
            return False
        if x >= REACH_CUT[0] and y < REACH_CUT[1]:          # (0,3) 끝: 기울기를 줄여서 팔이 다 펴짐/못 감
            return False
        return holder_gap(x, y) >= clear - 1e-6 and body_ok(x, y, TABLE_Z)

    def free_line(p, q, z=None):
        """바닥(z=None) 이면 inside, 들어서 옮길 때(z) 는 그 높이에서 받침 거리·몸통 충돌"""
        n = max(1, math.ceil(math.dist(p, q) / SAMPLE))
        ok = inside if z is None else (lambda x, y: inside_xy(x, y) and holder_gap(x, y) >= clear - 1e-6 and body_ok(x, y, z))
        return all(ok(p[0] + (q[0] - p[0]) * i / n, p[1] + (q[1] - p[1]) * i / n) for i in range(n + 1))

    def inside_xy(x, y):
        return (x_lo - 1e-6 <= x <= x_hi + 1e-6 and y_lo - 1e-6 <= y <= y_hi + 1e-6
                and any(t[0] - 1e-6 <= x <= t[1] + 1e-6 and t[2] - 1e-6 <= y <= t[3] + 1e-6 for t in tiles))

    # Y 방향 줄: x 마다 inside 인 y 구간을 1 mm 간격으로 찾음
    n_line = max(1, math.ceil((x_hi - x_lo) / pitch))
    xs = [x_lo + (x_hi - x_lo) * i / n_line for i in range(n_line + 1)]
    segs = []
    for x in xs:
        run, y = None, y_lo
        while y <= y_hi + 1e-6:
            if inside(x, y):
                run = [y, y] if run is None else [run[0], y]
            elif run is not None:
                segs.append(((x, run[0]), (x, run[1])))
                run = None
            y += 1.0
        if run is not None:
            segs.append(((x, run[0]), (x, run[1])))
    segs = [((s[0][0], s[0][1] + TRIM), (s[1][0], s[1][1] - TRIM)) for s in segs]   # 끝은 1 mm 간격으로 찾은 경계라 조금 안쪽으로
    segs = [s for s in segs if s[1][1] - s[0][1] >= 10.0]

    # 순서: 줄을 X 순서로 보며, 바로 앞 줄의 구간과 Y 가 겹치는 구간을 한 덩어리로 묶음 (갈라지거나 합쳐지면 새 덩어리).
    #       덩어리 안에서는 줄마다 방향을 바꿔 왕복 (끝에서 다음 줄로 옆으로 한 칸. 곧장 못 가면 지금 줄을 따라 되돌아가서 옆으로).
    #       덩어리 사이는 바닥을 따라 곧장 갈 수 있으면 이어서, 아니면 들어서 옮김. 첫 덩어리는 걸레 자리를 품은 덩어리
    by_x = {}
    for s in segs:
        by_x.setdefault(round(s[0][0], 3), []).append((min(s[0][1], s[1][1]), max(s[0][1], s[1][1])))
    blocks, open_b = [], []                                  # 덩어리 = [(x, y0, y1), ...]
    for x in sorted(by_x):
        nxt = []
        for y0, y1 in sorted(by_x[x]):
            over = [b for b in open_b if b[-1][1] <= y1 and y0 <= b[-1][2]]
            if len(over) == 1 and sum(1 for yy0, yy1 in by_x[x] if over[0][-1][1] <= yy1 and yy0 <= over[0][-1][2]) == 1:
                over[0].append((x, y0, y1))
                nxt.append(over[0])
            else:
                b = [(x, y0, y1)]
                blocks.append(b)
                nxt.append(b)
        open_b = nxt
    rag = (ROW_X[RAG_CELL[0]], COL_Y[RAG_CELL[1]])

    def sweep(b, start):
        """덩어리 b 를 start 에 가까운 끝 줄·가까운 끝부터 왕복. 점 목록들 (바닥으로 옆 줄에 못 가면 거기서 끊어 새 목록)"""
        rows = b if math.dist(start, (b[0][0], b[0][1])) <= math.dist(start, (b[-1][0], b[-1][1])) or \
            math.dist(start, (b[0][0], b[0][2])) <= math.dist(start, (b[-1][0], b[-1][2])) else b[::-1]
        y = rows[0][1] if abs(start[1] - rows[0][1]) <= abs(start[1] - rows[0][2]) else rows[0][2]
        pieces, pts = [], []
        for x, y0, y1 in rows:
            a, e = (y0, y1) if abs(y - y0) <= abs(y - y1) else (y1, y0)
            if pts:
                if free_line(pts[-1], (x, a)):
                    pass
                else:                                          # 지금 줄을 따라 되돌아가 겹치는 곳에서 옆으로
                    yc = min(max(pts[-1][1], y0), y1)
                    if not (free_line(pts[-1], (pts[-1][0], yc)) and free_line((pts[-1][0], yc), (x, yc))):
                        pieces.append(pts)                     # 바닥으로 못 감 -> 끊고 들어서 옮김 (LOW_Z)
                        pts = [(x, a), (x, e)]
                        y = e
                        continue
                    pts += [(pts[-1][0], yc), (x, yc)]
                    a, e = (yc, y1) if abs(y1 - yc) >= abs(y0 - yc) else (yc, y0)
                    if abs(a - e) < 1.0:
                        continue
                    pts.append((x, e))
                    y = e
                    continue
            pts += [(x, a), (x, e)]
            y = e
        return [q for q in pieces + [pts] if len(q) >= 2]

    def route(p, q):
        """p -> q 를 LOW_Z 로 들어서, 받침에서 clear 이상·몸통이 안 부딪히게 가는 꺾은선 (곧장, 또는 p 의 X 에서 Y 로 -> X 로 -> Y 로). 없으면 None"""
        if free_line(p, q, LOW_Z):
            return [p, q]
        ys = sorted({round(y, 1) for y in COL_Y.values()} | {round((COL_Y[c] + COL_Y[c + 1]) / 2, 1) for c in range(3)},
                    key=lambda y: abs(y - p[1]) + abs(y - q[1]))
        for yc in ys:
            pts = [p, (p[0], yc), (q[0], yc), q]
            if all(free_line(a, b, LOW_Z) for a, b in zip(pts, pts[1:])):
                return pts
        return None

    def plen(r):
        return sum(math.dist(p, q) for p, q in zip(r, r[1:]))

    def build(order):
        """덩어리 순서 order = [(덩어리, 반대쪽에서 시작?), ...] 로 묶음·옮기는 길을 만들고 비용(옮기는 거리 mm). 안 되면 None.
        비용 = 바닥으로 잇는 거리 + 들어서 옮기는 거리 + 들고 내리기 1 번마다 LIFT_COST"""
        groups, here, cost = [], rag, 0.0
        for b, flip in order:
            far = max(((x, yy) for x, y0, y1 in (b[0], b[-1]) for yy in (y0, y1)), key=lambda q: math.dist(here, q))
            for pts in sweep(b, far if flip else here):
                if not groups:
                    if not free_line(rag, pts[0]):                 # 첫 묶음은 걸레 자리에서 바닥으로 이어져야 함
                        return None
                    cost += math.dist(rag, pts[0])
                    groups.append([rag] + pts)
                elif free_line(here, pts[0]) and math.dist(here, pts[0]) <= 3 * pitch:
                    cost += math.dist(here, pts[0])
                    groups[-1] += pts
                else:
                    groups.append(pts)
                here = pts[-1]
        links = []                                          # 묶음 사이 / 끝 -> 걸레 자리: LOW_Z 로 들어서 가는 꺾은선
        for g0, g1 in zip(groups, groups[1:]):
            r = route(g0[-1], g1[0])
            if r is None:
                return None
            links.append(r)
            cost += plen(r) + LIFT_COST
        back = route(groups[-1][-1], rag)
        if back is None:
            return None
        cost += plen(back) + LIFT_COST
        return cost, groups, links, back

    # 순서: 덩어리가 적으면 순서·시작 쪽을 모두 해 보고 옮기는 거리가 가장 짧은 것 (12-15: 가까운 것부터 고르면 멀리 날아다님)
    import itertools
    best = None
    if len(blocks) <= ORDER_MAX:
        flips = list(itertools.product((False, True), repeat=len(blocks))) if len(blocks) <= FLIP_MAX else [(False,) * len(blocks)]
        for perm in itertools.permutations(blocks):
            for fl in flips:
                r = build(list(zip(perm, fl)))
                if r and (best is None or r[0] < best[0]):
                    best = r
    if best is None:                                       # 많거나 다 안 되면 예전처럼 가까운 것부터
        left, here, order = list(blocks), rag, []
        first = min(left, key=lambda b: min(math.dist(rag, (x, yy)) for x, y0, y1 in b for yy in (y0, y1)))
        while left:
            b = first if first in left else min(left, key=lambda b: min(math.dist(here, (x, yy)) for x, y0, y1 in (b[0], b[-1]) for yy in (y0, y1)))
            left.remove(b)
            order.append((b, False))
            here = (b[-1][0], b[-1][1])
        best = build(order)
        if best is None:
            raise RuntimeError("계획 오류: 걸레 자리에서 이어 가거나 받침을 피해 옮길 길이 없음")
    move_cost, groups, links, back = best

    def in_lift_zone(p):
        return p[0] >= LIFT_ZONE[0] and p[1] < LIFT_ZONE[1]

    def to_safe(p):
        """(0,3) 끝 점 p 에서 같은 x 로 바닥을 따라 y = LIFT_ZONE[1] 까지 (못 가면 None)"""
        q = (p[0], LIFT_ZONE[1])
        return q if free_line(p, q) else None

    changed = False
    for k, g in enumerate(groups):
        if in_lift_zone(g[-1]):                            # 끝에서 들어야 함 -> 바닥으로 빠져나와서 듦
            q = to_safe(g[-1])
            if q is None:
                raise RuntimeError(f"계획 오류: {g[-1]} 에서 들 수 없고 바닥으로 빠져나올 길도 없음")
            g.append(q)
            changed = True
        if k > 0 and in_lift_zone(g[0]):                   # 들어서 와 내려놓는 곳 -> 바깥에서 내려 바닥으로 들어감
            q = to_safe(g[0])
            if q is None:
                raise RuntimeError(f"계획 오류: {g[0]} 에 내려놓을 수 없고 바닥으로 들어갈 길도 없음")
            g.insert(0, q)
            changed = True
    if changed:                                            # 들어 옮기는 길을 바뀐 끝에 맞춰 다시
        links = []
        for g0, g1 in zip(groups, groups[1:]):
            r = route(g0[-1], g1[0])
            if r is None:
                raise RuntimeError(f"계획 오류: 묶음 사이 {g0[-1]} -> {g1[0]} 를 받침을 피해 갈 길이 없음")
            links.append(r)
        back = route(groups[-1][-1], rag)
        if back is None:
            raise RuntimeError(f"계획 오류: 끝 {groups[-1][-1]} -> 걸레 자리 로 받침을 피해 갈 길이 없음")
    info = {"links": links, "back": back, "rag": rag, "move": move_cost, "blocks": len(blocks), "lines": len(segs), "x": (x_lo, x_hi), "y": (y_lo, y_hi), "tiles": tiles,
            "length": sum(math.dist(g[i], g[i + 1]) for g in groups for i in range(len(g) - 1)),
            "min_gap": min(holder_gap(*p) for g in groups for p in g)}
    # 로봇은 선의 두 끝 자세 사이를 고르게 바꾸며 감 (기울기를 점마다 새로 정하지 않음) -> 그렇게 가도 안 부딪히는지 보고,
    # 걸리면 가운데에 점을 넣어 나눔 (12-15: 기울기가 바뀌는 곳에서 실행 전 검사에 걸렸던 것)
    def lerp_ok(p, q, z):
        a, b = tool_pose(*p, z, tilt), tool_pose(*q, z, tilt)
        n = max(1, math.ceil(max(math.dist(p, q) / SAMPLE, max(abs(u - v) for u, v in zip(a[3:], b[3:])))))
        return all(collide([u + (v - u) * i / n for u, v in zip(a, b)]) is None for i in range(n + 1))

    def densify(pts, z, depth=0):
        out = [pts[0]]
        for p, q in zip(pts, pts[1:]):
            if lerp_ok(p, q, z):
                out.append(q)
            elif depth < 4 and math.dist(p, q) > 2 * SAMPLE:
                m = ((p[0] + q[0]) / 2, (p[1] + q[1]) / 2)
                out += densify([p, m, q], z, depth + 1)[1:]
            else:
                raise RuntimeError(f"계획 오류: {p} -> {q} 를 자세를 바꾸며 가면 병·받침에 걸림")
        return out
    groups = [densify(g, TABLE_Z) for g in groups]
    info["links"] = [densify(r, LOW_Z) for r in info["links"]]
    info["back"] = densify(info["back"], LOW_Z)
    for g in groups:                                       # 이어지는 선도 받침과 거리 확인
        for p, q in zip(g, g[1:]):
            if not free_line(p, q):
                raise RuntimeError(f"계획 오류: {p} -> {q} 가 받침에 너무 가까움")
    return groups, info


def show_plan(groups, info, path=None):
    print(f"지그재그 줄 {info['lines']} 개, 묶음 {len(groups)} 개 (묶음 사이·끝난 뒤는 Z {LOW_Z:.0f} 로 들어 받침을 피해 옮김), 문지르는 길이 약 {info['length'] / 1000:.1f} m, "
          f"받침과 가장 가까운 거리 {info['min_gap']:.0f} mm", flush=True)
    print(f"  넓이 X {info['x'][0]:.0f}~{info['x'][1]:.0f}, Y {info['y'][0]:.0f}~{info['y'][1]:.0f} | "
          f"병 꼭대기 Z {TOP_Z:.0f} (넉넉히), 들어서 옮기는 높이 Z {SAFE_Z:.0f}", flush=True)
    for k, g in enumerate(groups, 1):
        print(f"  묶음 {k}: 점 {len(g)} 개, ({g[0][0]:.0f}, {g[0][1]:.0f}) -> ({g[-1][0]:.0f}, {g[-1][1]:.0f})", flush=True)
    if not path:
        return
    try:
        import matplotlib
        matplotlib.use("Agg")
        import matplotlib.pyplot as plt
        from matplotlib.patches import Rectangle
    except ImportError:
        print("  (matplotlib 이 없어 그림은 안 만듦)", flush=True)
        return
    fig, ax = plt.subplots(figsize=(7, 8))
    for t in info["tiles"]:
        ax.add_patch(Rectangle((t[2], t[0]), t[3] - t[2], t[1] - t[0], fill=False, ec="#bbbbbb", lw=0.8))
    for (r, c), (bx, by) in BOTTLES.items():
        h = HOLDER_W / 2
        ax.add_patch(Rectangle((by - h, bx - h), HOLDER_W, HOLDER_W, color="#2e8b57", alpha=0.8))
        ax.text(by, bx, f"({r},{c})", ha="center", va="center", color="white", fontsize=8)
    for r, c in NO_WIPE:                                    # 안 닦는 칸: 빗금
        ax.add_patch(Rectangle((COL_Y[c] - CELL / 2, ROW_X[r] - CELL / 2), CELL, CELL, fill=False, ec="#cc8888", hatch="//", lw=0))
    for r in ROW_X:
        for c in COL_Y:
            if (r, c) not in BOTTLES:
                ax.text(COL_Y[c], ROW_X[r], f"({r},{c})\nx{ROW_X[r]:.0f} y{COL_Y[c]:.0f}", ha="center", va="center",
                        color="#666666", fontsize=7)
    colors = ["#1f77b4", "#d62728", "#9467bd", "#ff7f0e", "#17becf", "#8c564b"]
    for r in info["links"] + [info["back"]]:
        ax.plot([p[1] for p in r], [p[0] for p in r], ls=":", color="#555555", lw=1.2)
    for k, g in enumerate(groups):
        col = colors[k % len(colors)]
        ax.plot([p[1] for p in g], [p[0] for p in g], color=col, lw=1.2, label=f"group {k + 1}")
        ax.plot(g[0][1], g[0][0], "o", color=col, ms=5)
    rag = (ROW_X[RAG_CELL[0]], COL_Y[RAG_CELL[1]])
    ax.plot(rag[1], rag[0], "s", color="#e6a700", ms=9, label="rag")
    ax.set_xlim(COL_Y[3] - CELL, COL_Y[0] + CELL)          # 사진과 같이: +Y 가 오른쪽 (로봇 기준 왼쪽)
    ax.set_ylim(ROW_X[0] + CELL, -80)                      # 사진과 같이: 로봇(작은 X)이 위, X(앞쪽)는 아래로. 로봇 바닥(0,0)까지 보임
    ax.plot(0, 0, "k^", ms=12)
    ax.text(12, -40, "robot base (0,0)", fontsize=8)
    top = 60
    ax.annotate("", xy=(COL_Y[3] - CELL + 20, top + 70), xytext=(COL_Y[3] - CELL + 20, top), arrowprops=dict(arrowstyle="->"))
    ax.text(COL_Y[3] - CELL + 28, top + 60, "+X (front)", fontsize=8)
    ax.annotate("", xy=(COL_Y[3] - CELL + 90, top), xytext=(COL_Y[3] - CELL + 20, top), arrowprops=dict(arrowstyle="->"))
    ax.text(COL_Y[3] - CELL + 60, top - 8, "+Y (robot's left)", fontsize=8)
    ax.legend(loc="lower left", fontsize=7)
    ax.set_aspect("equal")
    ax.set_xlabel("Y (mm)")
    ax.set_ylabel("X (mm)")
    ax.set_title(f"wipe plan (dotted = lifted to Z {LOW_Z:.0f}, around holders)")
    fig.tight_layout()
    fig.savefig(path, dpi=110)
    print(f"  그림: {path}", flush=True)


# ============================================================
# 로봇 동작
# ============================================================
def run(node, auto, log, groups, opt, out):
    import DSR_ROBOT2 as dr
    from DR_common2 import posj, posx
    from labper.pour_move import (ACC_J, GRIP_FORCE, JOINT_LIMIT, JOINT_TOL, JUMP_LIMIT, OPEN_FORCE, PATH_DEG, PATH_MM,
                                  POS_TOL, ROT_TOL, SIM_JOINT_TOL, SIM_POS_TOL, START_J, STEP_JUMP, TCP, TCP_SIM,
                                  TCP_SIM_POS, TOOL, VEL_J, WRIST_MIN, Gripper, pos_gap, rot_gap)
    from labper.robot_common import append_csv, dsr_set_mode, dsr_set_tcp, dsr_set_tool
    from labper.lid_close import PLACE_J, PLACE_X
    from labper import collision, link
    link.guard(node, dr)                     # 통신이 막히면 멈춰 있지 않고 까닭을 알리고 끝냄 (12-17: 여기만 빠져 있어 part=wipe 가 끝없이 굳음)
    dry, press, vel = opt["dry"], opt["press"], opt["vel"]
    wacc = max(vel * WIPE_ACC_K, WIPE_ACC_MIN)

    for c in (dr._ros2_get_robot_state, dr._ros2_get_robot_system, dr._ros2_set_current_tool,
              dr._ros2_set_current_tcp, dr._ros2_movej, dr._ros2_movel, dr._ros2_fkin, dr._ros2_ikin,
              dr._ros2_get_solution_space, dr._ros2_check_motion,
              dr._ros2_get_current_posj, dr._ros2_get_current_posx):
        while not c.wait_for_service(timeout_sec=2.0):
            print(f"기다리는 중: {c.srv_name}", flush=True)
    for _ in range(15):
        state = dr.get_robot_state()
        if state == 1:
            break
        time.sleep(0.2)
    else:
        raise RuntimeError(f"로봇이 대기 상태가 아님 (상태 {state}): 펜던트 확인")
    real = dr.get_robot_system() == 0
    log.mode = "실제" if real else "가상"
    out["real"] = real
    touch_on = real and not dry                            # 힘·그리퍼를 쓰는지

    # 툴/TCP (pour_move 와 같음)
    tcp = TCP
    dsr_set_mode(node, 0)
    if not real:
        for c in (dr._ros2_config_create_tcp, dr._ros2_config_delete_tcp):
            while not c.wait_for_service(timeout_sec=2.0):
                print(f"기다리는 중: {c.srv_name}", flush=True)
        dr.del_tcp(TCP_SIM)
        if dr.add_tcp(TCP_SIM, TCP_SIM_POS) != 0:
            dsr_set_mode(node, 1)
            raise RuntimeError(f"가상 로봇 TCP {TCP_SIM} 등록 실패")
        tcp = TCP_SIM
    for attempt in range(3):
        failed = [k for k, ok in (("툴", dsr_set_tool(node, TOOL) == 0), ("TCP", dsr_set_tcp(node, tcp) == 0),
                                  ("자동 모드", dsr_set_mode(node, 1) == 0)) if not ok]
        if not failed:
            break
        print(f"   !! {', '.join(failed)} 설정 실패 -> 다시 시도 ({attempt + 1}/2)", flush=True)
        time.sleep(1.0)
        dsr_set_mode(node, 0)
    else:
        raise RuntimeError(f"{', '.join(failed)} 설정 실패")
    print(f"툴 {TOOL} / TCP {tcp}", flush=True)
    gap = pos_gap(dr.fkin(posj(PLACE_J), dr.DR_BASE), PLACE_X)
    if gap > (5.0 if real else 10.0):                     # 실제 5 mm: PLACE_J 가 12-16 부터 계산값이라 실제 로봇에서 2.9 mm 차이 (lid_open, lid_close 의 허용과 같게). 가상 로봇 TCP 는 역산한 근사값이라 몇 mm 어긋남 (pour_move 의 SIM 허용과 같은 이유)
        raise RuntimeError(f"lid_close 의 PLACE 좌표와 관절값이 {gap:.1f} mm 다름: TCP 설정 확인")
    if not real:                                           # PLACE 확인은 pour_move 와 같은 TCP 로 하고, 걸레질은 손가락 끝 TCP 로
        tip_pos = TCP_SIM_POS[:2] + [TCP_SIM_POS[2] + SIM_TIP] + TCP_SIM_POS[3:]
        dsr_set_mode(node, 0)
        dr.del_tcp(TCP_WIPE_SIM)
        ok = dr.add_tcp(TCP_WIPE_SIM, tip_pos) == 0 and dsr_set_tcp(node, TCP_WIPE_SIM) == 0
        dsr_set_mode(node, 1)
        if not ok:
            raise RuntimeError(f"가상 로봇 TCP {TCP_WIPE_SIM} 설정 실패")
        tcp = TCP_WIPE_SIM
        print(f"가상 걸레질 TCP {tcp} (오프셋 {[round(v, 2) for v in tip_pos[:3]]}): 모형 손끝이 바닥 Z 에 닿게", flush=True)
    sol = int(dr.get_solution_space(posj(PLACE_J)))
    D = PLACE_X[3] - PLACE_X[5]                            # 아래 볼 때 손가락 방향 (b≈180 에서는 a-c 로 정해짐): PLACE_X 와 같게
    floor = TABLE_Z + (opt["dry_z"] if dry else 0.0)       # 문지르는 높이 (dry 면 띄움)

    def P(x, y, z):
        """손끝 (x, y, z), 그리퍼는 아래를 보고 x 에 따라 로봇 쪽/바깥으로 tilt_at° 기울임 (손끝 위치는 그대로)"""
        th = tilt_at(x, opt["tilt"], y)
        a = math.degrees(math.atan2(y, x)) + 180.0
        if not real:                                       # 가상: 기울인 손가락 모서리가 책상을 안 뚫게 (SIM_TIP_HALF 설명)
            z = max(z, TABLE_Z + SIM_TIP_HALF * math.sin(math.radians(abs(th))))
        return [x, y, z, a, th - 180.0, a - D]

    from std_msgs.msg import String
    import json
    wpub = node.create_publisher(String, "/labper/wipe", 50)

    def tell(name, xyz=None, **kw):
        """wipe_viz 가 RViz 에 그리게 알림: 지금 목표·단계, 걸레를 집었는지(rag=held/down). 받는 쪽이 없으면 아무 일 없음"""
        d = {"phase": name, **kw}
        if xyz is not None:
            d["target"] = [round(v, 1) for v in xyz[:3]]
        try:
            wpub.publish(String(data=json.dumps(d, ensure_ascii=False)))
        except Exception:
            pass

    # --- 경로 검사 ---
    def solve(target, ref_j, name, jump_limit=JUMP_LIMIT):
        q = [float(v) for v in dr.ikin(posx(target), sol, dr.DR_BASE)]
        q = [v + 360.0 * round((p - v) / 360.0) for v, p in zip(q, ref_j)]
        back = dr.fkin(posj(q), dr.DR_BASE)
        if pos_gap(back, target) > POS_TOL or rot_gap(back, target) > ROT_TOL:
            raise RuntimeError(f"{name} 에 도달할 수 없음: {[round(v, 1) for v in target[:3]]}")
        for k, (v, lim) in enumerate(zip(q, JOINT_LIMIT), 1):
            if abs(v) > lim:
                raise RuntimeError(f"{name}: J{k} {v:.1f}° 가 한계 ±{lim:g}° 를 넘음")
        if abs(q[4]) < WRIST_MIN:
            raise RuntimeError(f"{name} 이 손목 특이점 근처: J5 {q[4]:.1f}°")
        if abs(q[2]) < J3_MIN:
            raise RuntimeError(f"{name} 에서 팔이 거의 다 펴짐 (특이점 근처): J3 {q[2]:.1f}° < {J3_MIN:g}°")
        if max(abs(v - p) for v, p in zip(q, ref_j)) > jump_limit:
            raise RuntimeError(f"{name} 관절값이 기준과 크게 다름 (팔 모양이 바뀜): {[round(v, 1) for v in q]}")
        return q

    def joint_hit(q0, q1, name, n=30):
        """관절 이동 q0 -> q1 중간 자세가 병·받침 여유 안으로 가거나 책상 가까이(LOW_Z 아래) 지나면 그 까닭, 아니면 None.
        팔뚝(link_4)은 못 봄 (collide 설명)"""
        for i in range(n + 1):
            p = [float(v) for v in dr.fkin(posj([a + (b - a) * i / n for a, b in zip(q0, q1)]), dr.DR_BASE)]
            hit = collide(p)
            if hit:
                return f"{name} ({i * 100 / n:.0f}% 지점): 그리퍼가 {hit} 와 가까움"
            if p[2] < LOW_Z:
                return f"{name} ({i * 100 / n:.0f}% 지점): 손끝 Z {p[2]:.0f} 가 책상 가까이 (Z {LOW_Z:.0f} 아래)"
        return None

    def path(p0, p1, ref_j, name):
        k = max(2, math.ceil(pos_gap(p0, p1) / PATH_MM), math.ceil(rot_gap(p0, p1) / PATH_DEG))
        kc = max(1, math.ceil(pos_gap(p0, p1) / SAMPLE), math.ceil(rot_gap(p0, p1) / 1.0))   # 충돌은 5 mm·1° 마다
        for i in range(kc + 1):
            t = i / kc
            hit = collide([a + (b - a) * t for a, b in zip(p0, p1)])
            if hit:
                raise RuntimeError(f"{name} ({t * 100:.0f}% 지점): 그리퍼가 {hit} 와 여유 거리 안으로 가까워짐 -> 출발 안 함")
        q = ref_j
        for i in range(k + 1):
            t = i / k
            q = solve([a + (b - a) * t for a, b in zip(p0, p1)], q, f"{name} ({t * 100:.0f}% 지점)", STEP_JUMP if i else JUMP_LIMIT)
        return q

    if opt["check"]:
        # 움직이지 않음: 칸 가운데·칸 끝·로봇 쪽 한 줄 더(x 268) 에서 아래 보는 자세(90°)로 바닥·SAFE_Z 에 닿는지 ikin 으로만 확인
        xs = [ROW_X[2] - CELL - CELL / 2 + 15, ROW_X[2] - CELL, ROW_X[2] - CELL / 2 + 15, ROW_X[2], ROW_X[1], ROW_X[0],
              ROW_X[0] + CELL / 2 - 15]
        ys = [COL_Y[0] + CELL / 2 - 15, COL_Y[0], COL_Y[1], COL_Y[2], COL_Y[3], COL_Y[3] - CELL / 2 + 15]
        for z, zname in ((TABLE_Z, "바닥"), (SAFE_Z, "들어 옮기는 높이")):
            print(f"\n--- {zname} Z {z:.0f}: 칸 = J3/J5 (닿음), x = 못 감 (이유는 아래)", flush=True)
            print("        " + "".join(f"y{y:7.0f}      " for y in ys), flush=True)
            why = []
            for x in xs:
                cells = []
                for y in ys:
                    try:
                        q = solve(P(x, y, z), PLACE_J, f"({x:.0f},{y:.0f})")
                        cells.append(f"{q[2]:6.1f}/{q[4]:5.1f}  ")
                    except Exception as e:
                        cells.append("     x        ")
                        why.append(str(e))
                print(f"x{x:5.0f}  " + "".join(cells), flush=True)
            for w in why:
                print("   " + w, flush=True)
        print(f"\n(참고: 실제 로봇은 J3 약 133° 넘으면 NOT REACHABLE 이 났음 (pour_move 기록), J3 {15:g}° 아래는 팔이 다 펴져 특이점 근처)", flush=True)
        return
    rag = (ROW_X[RAG_CELL[0]], COL_Y[RAG_CELL[1]])
    rag_safe, rag_near, rag_low = P(*rag, SAFE_Z), P(*rag, TABLE_Z + APPROACH), P(*rag, TABLE_Z)
    links, back = opt["links"], opt["back"]
    print("경로 검사 중 (ikin)...", flush=True)
    t0 = time.monotonic()
    safe_j = solve(rag_safe, PLACE_J, "걸레 위")
    via_start = None                                       # from_here 인데 바로 못 가면 거치는 길: (시작좌표 위 관절값, 시작좌표 posx)
    if opt["from_here"]:
        # full_process (12-15 사용자: 쓸데없는 궤적 빼기): 시작좌표에 안 들르고 지금 자리(섞기 끝이면 통 위 높은 곳, 아니면 시작좌표 등)에서 걸레 위로 관절 이동.
        # 관절 이동은 관절값을 고르게 바꾸며 가므로 중간 관절값을 fkin 해서 지나는 자세마다 병·받침 충돌과 높이를 봄
        here_j = [float(v) for v in dr.get_current_posj()]
        hit = joint_hit(here_j, safe_j, "지금 자리 -> 걸레 위")
        if hit:
            # 섞기의 원래 돌아가는 길(시작좌표 위 Z START_UP_Z -> 똑바로 내려와 시작좌표)을 거친 뒤 예전처럼 시작좌표 -> 걸레 위
            from labper.shake_move import START_UP_Z
            start_x = [float(v) for v in dr.fkin(posj(START_J), dr.DR_BASE)]
            start_up = start_x[:2] + [START_UP_Z] + start_x[3:]
            sol_s = int(dr.get_solution_space(posj(START_J)))
            up_j = [float(v) for v in dr.ikin(posx(start_up), sol_s, dr.DR_BASE)]
            up_j = [v + 360.0 * round((p - v) / 360.0) for v, p in zip(up_j, START_J)]
            if pos_gap(dr.fkin(posj(up_j), dr.DR_BASE), start_up) > POS_TOL:
                raise RuntimeError(f"{hit} 이고, 시작좌표 위(Z {START_UP_Z:g}) 도 못 감")
            via_start = (up_j, start_x)
            print(f"   {hit} -> 시작좌표 위(Z {START_UP_Z:g})·시작좌표를 거쳐 감", flush=True)
        else:
            print("   지금 자리 -> 걸레 위: 바로 관절 이동 (시작좌표 안 들름)", flush=True)
    q = path(rag_safe, rag_near, safe_j, "걸레 위 -> 바닥 근처")
    q = path(rag_near, rag_low, q, "바닥 근처 -> 바닥")
    path(rag_low, P(*rag, TABLE_Z + opt["grab_lift"]), q, "걸레 들기")
    here = rag_low
    for k, g in enumerate([] if opt["grab"] else groups, 1):
        start = P(*g[0], floor)
        if k > 1:                                          # 들어서 옮기기: LOW_Z 로 위로 -> 받침을 피하는 꺾은선 -> 아래로
            lk = [P(*p, LOW_Z) for p in links[k - 2]]
            q = path(here, lk[0], q, f"묶음 {k} 전 위로")
            for a, b in zip(lk, lk[1:]):
                q = path(a, b, q, f"묶음 {k} 로 옮기기")
            q = path(lk[-1], start, q, f"묶음 {k} 로 내려가기")
        else:
            q = path(here, start, q, "걸레 자리 -> 첫 점")
        for i in range(len(g) - 1):
            q = path(P(*g[i], floor), P(*g[i + 1], floor), q, f"묶음 {k} 줄 {i + 1}")
        here = P(*g[-1], floor)
    if not opt["grab"]:
        bk = [P(*p, LOW_Z) for p in back]
        q = path(here, bk[0], q, "끝 -> 위로")
        for a, b in zip(bk, bk[1:]):
            q = path(a, b, q, "걸레 자리로 돌아가기")
        q = path(bk[-1], rag_near, q, "걸레 자리 바닥 근처로")
        q = path(rag_near, rag_safe, q, "걸레 자리 위로")
    print(f"경로 검사 통과 ({time.monotonic() - t0:.1f} s)", flush=True)
    log.check_s = time.monotonic() - t0

    ptol, jtol = (POS_TOL, JOINT_TOL) if real else (SIM_POS_TOL, SIM_JOINT_TOL)

    def where():
        return [float(v) for v in dr.get_current_posx(dr.DR_BASE)[0]]

    def finish(what):
        t0 = time.monotonic()
        while dr.check_motion() == 0 and time.monotonic() - t0 < 2.0:
            time.sleep(0.02)
        done = 0
        while done < 3:
            done = done + 1 if dr.check_motion() == 0 else 0
            time.sleep(0.05)
        time.sleep(0.3)
        if collision.check(node, dr, what):
            return False   # 충돌 등으로 멈췄다가 복구함: 같은 목표를 다시 보내야 함
        if dr.get_robot_state() != 1:
            raise RuntimeError(f"{what} 중 로봇이 멈춤: 펜던트 알람 확인")
        return True

    def move(send, gap_fn, tol, what):
        for attempt in range(3):
            if attempt and log.cur:
                log.cur["retry"] += 1
            collision.check(node, dr, what)
            if send() != 0:
                raise RuntimeError(f"{what} 실패")
            while not finish(what):                     # 멈췄다가 복구했으면 같은 목표를 다시 보냄 (재시도 횟수에 안 셈)
                if send() != 0:
                    raise RuntimeError(f"{what} 실패")
            t0 = time.monotonic()
            while gap_fn() > tol:
                if dr.check_motion() != 0:
                    t0 = time.monotonic()
                elif time.monotonic() - t0 > 3.0:
                    break
                time.sleep(0.1)
            else:
                return
            if attempt == 2:
                raise RuntimeError(f"{what}: 목표에 도착하지 못함 (차이 {gap_fn():.1f})")
            print(f"   !! 목표 {gap_fn():.1f} 앞에서 멈춤 -> 같은 목표로 다시 보냄 ({attempt + 1}/2)", flush=True)

    def joint(target):
        move(lambda: dr.amovej(posj(target), vel=VEL_J, acc=ACC_J),
             lambda: max(abs(a - b) for a, b in zip([float(v) for v in dr.get_current_posj()], target)), jtol, "관절 이동")

    def line(target, v, name=None):
        def gap_fn():
            now = where()
            return max(pos_gap(now, target), rot_gap(now, target) * ptol / ROT_TOL)
        tell(name or (log.cur["name"] if log.cur else ""), target)
        move(lambda: dr.amovel(posx(target), vel=v, acc=v, ref=dr.DR_BASE), gap_fn, ptol, "직선 이동")
        if log.cur:
            now = where()
            log.cur["pos"], log.cur["rot"] = pos_gap(now, target), rot_gap(now, target)

    # --- 힘 제어 (lid_close 의 soft / down 과 같은 방식) ---
    if touch_on:
        from dsr_msgs2.srv import MoveStop
        import rclpy
        stop = node.create_client(MoveStop, "dsr_controller2/motion/move_stop")
        for c in (stop, dr._ros2_task_compliance_ctrl, dr._ros2_set_desired_force, dr._ros2_release_force,
                  dr._ros2_release_compliance_ctrl, dr._ros2_get_tool_force):
            if not c.wait_for_service(timeout_sec=2.0):
                raise RuntimeError(f"서비스가 없음: {c.srv_name}")

    def force():
        f = dr.get_tool_force(dr.DR_BASE)
        if not isinstance(f, (list, tuple)) or len(f) < 6:
            raise RuntimeError("힘 값을 읽지 못함")
        return [float(v) for v in f]

    def rest_force():
        fs = []
        for _ in range(5):
            fs.append(force())
            time.sleep(0.1)
        return [sum(v) / len(fs) for v in zip(*fs)]

    def halt():
        rclpy.spin_until_future_complete(node, stop.call_async(MoveStop.Request(stop_mode=2)), timeout_sec=2.0)
        t0 = time.monotonic()
        while dr.check_motion() != 0:
            if time.monotonic() - t0 > 3.0:
                raise RuntimeError("로봇이 멈추지 않음: 비상정지")
            time.sleep(0.05)

    @contextlib.contextmanager
    def soft(stiff, push=0.0):
        """with 안에서만 순응제어. push(N) 가 있으면 아래로 누름. 오류나 Ctrl+C 여도 나갈 때 반드시 끔 (lid_close 와 같음)"""
        pressed = released = False
        try:
            if dr.task_compliance_ctrl(stiff, 0.5) != 0:
                raise RuntimeError("순응제어를 켜지 못함")
            time.sleep(0.6)
            if push:
                pressed = True
                if dr.set_desired_force([0.0, 0.0, -push, 0.0, 0.0, 0.0], [0, 0, 1, 0, 0, 0], 0.5, dr.DR_FC_MOD_REL) != 0:
                    raise RuntimeError("누르는 힘을 걸지 못함")
                time.sleep(0.6)
            yield
        finally:
            if collision.stopped(dr):
                # 충돌 등으로 제어기가 로봇을 세운 상태 (12-18 12:05 걸레질 실제): 이때 정지·힘 풀기 명령을 보내면 제어기가 답하지 않고
                # 다른 명령까지 막힘 (move_stop 이 95 초 막혀 release_force 가 15 초 넘게 기다림 -> 통신 끊김으로 끝나 이어 하기 못 함).
                # 그래서 여기서는 아무것도 보내지 않고, 복구한 뒤 unsoft 가 끔
                print("   (로봇이 멈춘 상태라 누르는 힘·순응제어는 복구한 뒤에 끔)", flush=True)
                released = True
            else:
                try:
                    halt()
                finally:
                    ok = not pressed or dr.release_force(0.3) == 0
                    time.sleep(0.4)
                    released = dr.release_compliance_ctrl() == 0 and ok
                    time.sleep(0.3)
                    if not released:
                        print("!! 순응제어를 끄지 못함: 펜던트 확인 !!", flush=True)
        if not released:
            raise RuntimeError("순응제어를 끄지 못해 멈춤")

    def touch_down(xy):
        """바닥 근처에서 순응제어로 천천히 내려가 닿으면 멈춤. 가상·dry 면 그 높이까지 그냥 감"""
        if not touch_on:
            line(P(*xy, floor), SLOW)
            return
        hit = None
        with soft(DOWN_STIFF):
            rest = rest_force()
            if dr.amovel(posx(P(*xy, TABLE_Z - TOUCH_LOW)), vel=DOWN_VEL, acc=DOWN_VEL, ref=dr.DR_BASE) != 0:
                raise RuntimeError("내려가는 동작 실패")
            time.sleep(0.2)
            over = 0
            while dr.check_motion() != 0:
                push = math.dist(force()[:3], rest[:3])
                over = over + 1 if push > TOUCH_N else 0
                if over >= 2:
                    halt()
                    hit = push
                    break
                time.sleep(0.1)
            if dr.get_robot_state() != 1:
                raise RuntimeError("내려가는 중 로봇이 멈춤: 펜던트 알람 확인")
            if hit is None:                                # 움직임이 끝났는데 누르고 있으면 그것도 닿은 것
                push = math.dist(rest_force()[:3], rest[:3])
                if push > TOUCH_N / 2:
                    hit = push
        z = where()[2]
        print(f"   {f'{hit:.0f} N 으로 닿아서 멈춤' if hit else '끝까지 내려감'}: Z {z:.1f} (바닥 {TABLE_Z:g} 보다 {z - TABLE_Z:+.1f} mm)", flush=True)
        if hit is None:
            raise RuntimeError(f"바닥보다 {TOUCH_LOW:g} mm 아래까지 가도 안 닿음: 바닥 Z 확인")
        if z - TABLE_Z > 10.0:
            raise RuntimeError(f"바닥보다 {z - TABLE_Z:.0f} mm 위에서 닿음: 무언가에 걸렸는지 확인")

    rg = Gripper() if touch_on else None
    sim_grip = None
    if not real:                                           # 가상 로봇: 브링업의 가상 그리퍼(RViz 에 손가락이 움직임)에 같은 폭을 보냄
        from onrobot_rg_msgs.srv import SetCommand
        import rclpy
        sim_grip = node.create_client(SetCommand, "/onrobot/sendCommand")
        if not sim_grip.wait_for_service(timeout_sec=3.0):
            print("   (가상 그리퍼 /onrobot/sendCommand 가 없어 그리퍼는 그림에서 안 움직임)", flush=True)
            sim_grip = None

    def sim_width(w):
        """가상 그리퍼를 폭 w(mm) 로. 손가락 관절 -0.5585 rad(110 mm) ~ 0.7854 rad(0 mm) 를 고르게 나눈 어림"""
        if sim_grip is None:
            return
        from onrobot_rg_msgs.srv import SetCommand
        rad = SIM_OPEN_RAD + (SIM_CLOSED_RAD - SIM_OPEN_RAD) * (110.0 - max(0.0, min(110.0, w))) / 110.0
        fut = sim_grip.call_async(SetCommand.Request(command=f"{rad:.4f}"))
        rclpy.spin_until_future_complete(node, fut, timeout_sec=5.0)
        print(f"   (가상 그리퍼 폭 {w:g} mm)", flush=True)
        if log.cur:
            log.cur["width"] = w

    def open_to(w):
        if touch_on:
            if rg.move(w, OPEN_FORCE) and rg.width() < w - 20:
                raise RuntimeError("그리퍼가 벌어지다 무언가에 닿음")
            print(f"   그리퍼 폭 {rg.width():.1f} mm", flush=True)
        elif not real:
            sim_width(w)
        tell("그리퍼 벌림", rag="down")

    def grab_rag():
        """아래로 GRIP_PRESS N 누른 채 그리퍼를 닫아 걸레를 집음"""
        if not touch_on:
            if not real:
                sim_width(SIM_RAG_W)                       # 가상: 걸레 두께만큼 남기고 닫힌 모습
                tell("걸레 집음", rag="held")
            return
        with soft(DOWN_STIFF, GRIP_PRESS):
            rg.move(0.0, GRIP_FORCE)
            w = rg.width()
        print(f"   닫은 폭 {w:.1f} mm", flush=True)
        if log.cur:
            log.cur["width"] = w
        if w < RAG_MIN_W:
            raise RuntimeError(f"닫은 폭 {w:.1f} mm: 손가락끼리 맞닿음 (걸레를 못 집음)")
        out["rag_w"] = w
        tell("걸레 집음", rag="held")

    prog = {}      # 묶음 -> 끝낸 줄 번호 (충돌 복구 뒤 남은 줄부터 하려고)

    def wipe(k, g, base=0):
        """묶음 k: 아래로 press N 누른 채 점들을 차례로 직선 이동. 옆 힘·높이를 보며 이상하면 멈춤.
        base: 앞에서 이미 끝낸 줄 수 (복구 뒤 이어 할 때). 줄 하나 끝날 때마다 prog[k] 에 남김"""
        if not touch_on:
            for i in range(1, len(g)):
                tell(f"[{k}] 문지르기 {i}/{len(g) - 1}", P(*g[i], floor))
                if dr.amovel(posx(P(*g[i], floor)), vel=[vel, 30], acc=[wacc, 60], ref=dr.DR_BASE) != 0:
                    raise RuntimeError(f"묶음 {k} 줄 {i} 이동 실패")
                t0 = time.monotonic()                      # 줄 사이에서는 멈춤만 확인 (도착 뒤 0.3 초 쉬기·위치 다시 보내기 없음)
                while dr.check_motion() == 0 and time.monotonic() - t0 < 1.0:
                    time.sleep(0.02)
                while dr.check_motion() != 0:
                    time.sleep(0.03)
                if dr.get_robot_state() != 1:
                    raise RuntimeError(f"묶음 {k} 줄 {i} 중 로봇이 멈춤: 펜던트 알람 확인")
                out["lines"] += 1
                prog[k] = base + i
            return
        with soft(WIPE_STIFF, press):
            rest = rest_force()
            for i in range(1, len(g)):
                tell(f"[{k}] 문지르기 {i}/{len(g) - 1}", P(*g[i], TABLE_Z))
                if dr.amovel(posx(P(*g[i], TABLE_Z)), vel=[vel, 30], acc=[wacc, 60], ref=dr.DR_BASE) != 0:
                    raise RuntimeError(f"묶음 {k} 줄 {i} 이동 실패")
                t0 = time.monotonic()
                while dr.check_motion() == 0 and time.monotonic() - t0 < 1.0:
                    time.sleep(0.02)
                turn = 0
                while dr.check_motion() != 0:
                    turn += 1
                    if turn % 2:
                        f = force()
                        side = math.hypot(f[0] - rest[0], f[1] - rest[1])
                        append_csv("wipe_move.csv", {"실행ID": log.id, "시각": datetime.datetime.now().strftime("%H:%M:%S.%f")[:-3],
                                                     "묶음": k, "줄": i, "Fx(N)": round(f[0], 2), "Fy(N)": round(f[1], 2),
                                                     "Fz(N)": round(f[2], 2), "옆 힘(N)": round(side, 2)})
                        if side > (SIDE_N_FAST if vel > FAST_RUB else SIDE_N):
                            halt()
                            raise RuntimeError(f"옆 힘 {side:.0f} N: 어딘가에 걸림 (묶음 {k} 줄 {i})")
                    else:
                        z = where()[2]
                        if z - TABLE_Z > RISE_MAX or TABLE_Z - z > SINK_MAX:
                            halt()
                            raise RuntimeError(f"높이 Z {z:.1f}: 바닥({TABLE_Z:g})에서 벗어남 (묶음 {k} 줄 {i})")
                    time.sleep(POLL)
                if dr.get_robot_state() != 1:
                    raise RuntimeError(f"묶음 {k} 줄 {i} 중 로봇이 멈춤: 펜던트 알람 확인")
                out["lines"] += 1
                prog[k] = base + i

    def wipe_from(k, g):
        """묶음 k 문지르기. 충돌로 멈췄다가 복구해서 다시 불리면, 멈춘 자리에서 바로 위로 들었다가 다시 내려와 남은 줄부터"""
        if k not in prog:
            prog[k] = 0
            return wipe(k, g)
        i = prog[k]
        xy = where()[:2]
        print(f"   [{k}] 멈춘 자리 ({xy[0]:.0f}, {xy[1]:.0f}) 에서 {APPROACH:g} mm 들었다 다시 내려와 줄 {i + 1} 부터", flush=True)
        line(P(*xy, TABLE_Z + APPROACH), SLOW)
        if not dry:
            touch_down(xy)
        else:
            line(P(*xy, floor), SLOW)
        rest = g[i + 1:]
        if rest:
            wipe(k, [xy] + rest, base=i)

    def unsoft():
        """충돌로 멈췄다가 복구한 뒤: 남아 있을 수 있는 누르는 힘·순응제어를 끔 (lid_open 과 같음)"""
        if not touch_on:
            return
        dr.release_force(0.3)
        time.sleep(0.4)
        dr.release_compliance_ctrl()
        time.sleep(0.3)

    no = [0]

    def step(name, kind, action):
        no[0] += 1
        log.begin(no[0], name, "걸레", kind, 0.0)
        res = collision.step(node, dr, name, action, after=unsoft)   # 로봇이 멈춰 오류가 나면 복구 -> 이 단계를 다시
        log.end("완료", [float(v) for v in dr.get_current_posj()])
        return res

    what = ("걸레 집기 시험" if opt["grab"] else "dry (걸레 없이 띄워서)" if dry else f"걸레질 {press:g} N")
    print(f"\n{'실제 로봇' if real else '가상 로봇 (힘 동작은 건너뜀, 그리퍼는 가상 그리퍼로 그림에서만 움직임)'} | {what} | 묶음 {len(groups)} 개 | Ctrl+C = 멈춤", flush=True)
    if auto:
        print("auto: 바로 출발 (Ctrl+C = 멈춤)", flush=True)
    else:
        input(("걸레 위로 갑니다" if opt["from_here"] else "시작좌표로 갑니다") + " - Enter 를 누르면 진행")
    if not opt["from_here"]:
        step("시작좌표로 이동", "준비", lambda: joint(START_J))
    elif via_start:
        step("시작좌표 위로 이동", "준비", lambda: joint(via_start[0]))
        step("똑바로 내려와 시작좌표로", "준비", lambda: line(via_start[1], FAST))
    step(f"그리퍼 {opt['open']:g} mm 로 벌리기", "준비", lambda: open_to(opt["open"]))
    step(f"걸레 {RAG_CELL} 위 Z {SAFE_Z:.0f} 로", "접근", lambda: joint(safe_j))
    step(f"바닥 위 {APPROACH:g} mm 로 내려가기", "접근", lambda: line(rag_near, FAST))
    if not dry:
        step("닿을 때까지 천천히 내려가기", "잡기", lambda: touch_down(rag))
        step(f"{GRIP_PRESS:g} N 누른 채 걸레 집기", "잡기", grab_rag)
    else:
        step(f"바닥 위 {opt['dry_z']:g} mm 로", "접근", lambda: line(P(*rag, floor), SLOW))
    if opt["grab"]:
        lift = P(*rag, TABLE_Z + opt["grab_lift"])
        step(f"걸레 든 채 {opt['grab_lift']:g} mm 들기", "시험", lambda: line(lift, SLOW))
        if touch_on:
            w = rg.width()
            print(f"   든 뒤 그리퍼 폭 {w:.1f} mm (집을 때 {out['rag_w']:.1f} mm)", flush=True)
            out["lift_w"] = w
        input("   걸레가 잘 잡혔는지 보고 Enter = 다시 내려놓기 (Ctrl+C = 그 자리에서 멈춤)")
        step(f"바닥 위 {APPROACH:g} mm 로", "놓기", lambda: line(rag_near, SLOW))
        if touch_on:
            step("닿을 때까지 내려가기", "놓기", lambda: touch_down(rag))
        step(f"걸레 놓기 (그리퍼 {opt['open']:g} mm)", "놓기", lambda: open_to(opt["open"]))
        step(f"위로 Z {SAFE_Z:.0f}", "돌아가기", lambda: line(rag_safe, FAST))
        step("시작좌표로 복귀", "복귀", lambda: joint(START_J))
        print("완료", flush=True)
        return
    here = rag
    for k, g in enumerate(groups, 1):
        if not auto:
            input(f"[묶음 {k}/{len(groups)}] ({g[0][0]:.0f}, {g[0][1]:.0f}) 부터 점 {len(g)} 개 - Enter 를 누르면 진행")
        if k > 1:
            lk = links[k - 2]
            step(f"[{k}] 위로 Z {LOW_Z:.0f}", "옮기기", lambda: line(P(*lk[0], LOW_Z), SLOW))
            for p in lk[1:]:
                step(f"[{k}] 받침을 피해 ({p[0]:.0f}, {p[1]:.0f}) 로", "옮기기", lambda: line(P(*p, LOW_Z), SLOW))
            step(f"[{k}] 바닥 위 {APPROACH:g} mm 로", "옮기기", lambda: line(P(*g[0], TABLE_Z + APPROACH), SLOW))
            if not dry:
                step(f"[{k}] 닿을 때까지 내려가기", "옮기기", lambda: touch_down(g[0]))
            else:
                step(f"[{k}] 바닥 위 {opt['dry_z']:g} mm 로", "옮기기", lambda: line(P(*g[0], floor), SLOW))
        elif math.dist(here, g[0]) > 0.5:
            g = [here] + g
        step(f"[{k}] 문지르기 (점 {len(g)} 개)", "문지르기", lambda: wipe_from(k, g))
        out["groups"] = k
        here = g[-1]
    step(f"위로 Z {LOW_Z:.0f}", "돌아가기", lambda: line(P(*back[0], LOW_Z), SLOW))
    for p in back[1:]:
        step(f"받침을 피해 ({p[0]:.0f}, {p[1]:.0f}) 로", "돌아가기", lambda: line(P(*p, LOW_Z), SLOW))
    step(f"바닥 위 {APPROACH:g} mm 로", "놓기", lambda: line(rag_near, SLOW))
    if not dry:
        step("닿을 때까지 내려가기", "놓기", lambda: touch_down(rag))
        step(f"걸레 놓기 (그리퍼 {opt['open']:g} mm)", "놓기", lambda: open_to(opt["open"]))
    step(f"위로 Z {SAFE_Z:.0f}", "돌아가기", lambda: line(rag_safe, FAST))
    step("시작좌표로 복귀", "복귀", lambda: joint(START_J))
    print("완료", flush=True)


KEYS = ("press", "pitch", "clear", "edge", "vel", "open", "dry_z", "grab_lift", "tilt", "m13")   # 이름=값 옵션
USAGE = ("쓰는 법: wipe_move [plan|check|grab|dry] [auto] [press=10] [pitch=60] [clear=45] [edge=15] [vel=70] [open=60] [dry_z=30] [grab_lift=50] [tilt=20] [m13=50]")


def parse_opts(opts, flags=()):
    """opts(dict, 문자열 값) -> opt. 잘못되면 ValueError(이유). full_process 도 이것을 씀"""
    try:
        opt = {"press": float(opts.get("press", 10)), "pitch": float(opts.get("pitch", 60)), "clear": float(opts.get("clear", 45)), "tilt": float(opts.get("tilt", 20)),
               "edge": float(opts.get("edge", 15)), "vel": float(opts.get("vel", 70)), "open": float(opts.get("open", 60)),
               "dry_z": float(opts.get("dry_z", 30)), "dry": "dry" in flags, "grab": "grab" in flags, "check": "check" in flags,
               "grab_lift": float(opts.get("grab_lift", 50)), "m13": float(opts.get("m13", COLLIDE_MARGIN + EXTRA_MARGIN[(1, 3)])),
               "from_here": False}
    except ValueError:
        raise ValueError("숫자로")
    if not (2 <= opt["press"] <= 30 and 10 <= opt["pitch"] <= 100 and 30 <= opt["clear"] <= 150 and 0 <= opt["edge"] <= 60
            and 5 <= opt["vel"] <= 450 and 20 <= opt["open"] <= 110 and 10 <= opt["dry_z"] <= 100 and 10 <= opt["grab_lift"] <= 150 and 0 <= opt["tilt"] <= 30 and 20 <= opt["m13"] <= 60):
        raise ValueError("m13 20~60, tilt 0~30, grab_lift 10~150, press 2~30 N, pitch 10~100, clear 30~150, edge 0~60, vel 5~450, open 20~110, dry_z 10~100")
    return opt


PLAN_FILE = os.path.join(os.path.expanduser("~"), ".cache", "labper", "wipe_plan.pkl")


def saved_plan(*args):
    """make_plan 은 5 초쯤 걸려서 결과를 저장해 두고 다시 씀 (12-16 사용자: 명령을 치면 바로 시작).
    옵션, 병·안 닦는 칸, 여유, 이 파일이나 lid_close (자세 기준) 가 하나라도 바뀌면 새로 계산함. 저장·읽기가 안 되면 그냥 계산"""
    import hashlib
    import pickle
    from labper import lid_close
    key = hashlib.sha256(repr((args, sorted(BOTTLES.items()), sorted(NO_WIPE), sorted(EXTRA_MARGIN.items()), lid_close.PLACE_X)).encode())
    for path in (__file__, lid_close.__file__):
        with open(path, "rb") as f:
            key.update(f.read())
    key = key.hexdigest()
    try:
        with open(PLAN_FILE, "rb") as f:
            old, result = pickle.load(f)
        if old == key:
            return result
    except Exception:
        pass
    result = make_plan(*args)
    try:
        os.makedirs(os.path.dirname(PLAN_FILE), exist_ok=True)
        with open(PLAN_FILE + ".tmp", "wb") as f:
            pickle.dump((key, result), f)
        os.replace(PLAN_FILE + ".tmp", PLAN_FILE)
    except Exception as e:
        print(f"   (걸레질 계획을 저장하지 못함: {e})", flush=True)
    return result


def plan(opt):
    """(1,3) 여유를 opt 대로 두고 경로 계획. 묶음 목록을 돌려주고 opt 에 links·back·info 를 넣음"""
    EXTRA_MARGIN[(1, 3)] = opt["m13"] - COLLIDE_MARGIN
    print(f"병·받침 여유 {COLLIDE_MARGIN:g} mm, (1,3) 만 {opt['m13']:g} mm (카메라)", flush=True)
    groups, info = saved_plan(opt["pitch"], opt["clear"], opt["edge"], opt["tilt"])
    opt["links"], opt["back"], opt["info"] = info["links"], info["back"], info
    return groups


def write_run(log, opt, groups, out, result, error, started_at, note=""):
    """wipe_runs.csv 에 실행 1 번당 1 줄"""
    from labper.robot_common import append_csv, r2
    append_csv("wipe_runs.csv", {
        "실행ID": log.id, "날짜": started_at, "로봇": log.mode, "결과": result, "오류": error + (f" ({note})" if note else ""),
        "방식": "check" if opt["check"] else "grab" if opt["grab"] else "dry" if opt["dry"] else "걸레질", "누르는 힘(N)": opt["press"], "줄 간격(mm)": opt["pitch"],
        "받침 거리(mm)": opt["clear"], "테두리(mm)": opt["edge"], "속도(mm/s)": opt["vel"], "묶음": f"{out['groups']}/{len(groups)}",
        "줄": out["lines"], "걸레 잡은 폭(mm)": r2(out["rag_w"]), "든 뒤 폭(mm)": r2(out["lift_w"]), "바닥 Z": TABLE_Z, "들어 옮기는 Z": round(SAFE_Z, 1),
        "경로 검사(s)": r2(log.check_s)})


def new_out():
    return {"real": None, "groups": 0, "lines": 0, "rag_w": None, "lift_w": None}


def run_full(node, auto, log, opt, from_here=False):
    """full_process 의 걸레질: 계획 -> run. from_here 면 시작좌표에 안 들르고 지금 자리(섞기 끝, 통 위 높은 곳)에서 바로 걸레 위로.
    끝나면(오류여도) wipe_runs.csv 에 1 줄 (full_process 의 write 가 log.wipe 로 씀)"""
    opt = dict(opt, from_here=from_here)
    groups = opt.get("groups") or plan(opt)                # full_process 가 시작할 때 계산해 둔 것 (계획에 약 6 초)
    show_plan(groups, opt["info"])
    out = new_out()
    log.wipe = (opt, groups, out, datetime.datetime.now().strftime("%Y-%m-%d %H:%M:%S"))
    run(node, auto, log, groups, opt, out)


def main():
    args = sys.argv[1:]
    flags = {a for a in args if "=" not in a}
    opts = dict(a.split("=", 1) for a in args if "=" in a)
    if flags - {"plan", "check", "grab", "dry", "auto"} or set(opts) - set(KEYS) or len(flags & {"plan", "check", "grab", "dry"}) > 1:
        sys.exit(USAGE)
    try:
        opt = parse_opts(opts, flags)
    except ValueError as e:
        sys.exit(USAGE + f"  ({e})")
    groups = plan(opt)
    info = opt["info"]
    if "plan" in flags:
        from labper.robot_common import LOG_DIR as plan_dir           # csv 기록과 같은 곳 (pour_move 는 위쪽에 표준 모듈만 불러옴)
        os.makedirs(plan_dir, exist_ok=True)
        show_plan(groups, info, os.path.join(plan_dir, "wipe_plan.png"))
        return
    if not (opt["grab"] or opt["check"]):
        show_plan(groups, info)

    import rclpy
    from rclpy.signals import SignalHandlerOptions
    import DR_init
    from labper import run_signal
    from labper.pour_move import RunLog
    from labper.robot_common import LOG_DIR, ROBOT_ID, stop_robot

    started_at = datetime.datetime.now().strftime("%Y-%m-%d %H:%M:%S")
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    node = rclpy.create_node("wipe_move", namespace=ROBOT_ID)
    DR_init.__dsr__node = node
    log = RunLog("auto" in flags, prefix="wipe_")
    sig = run_signal.RunSignal("wipe_move").start()
    out = new_out()
    result, error, code = "오류", "", 1
    try:
        run(node, "auto" in flags, log, groups, opt, out)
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
        print(f"결과: {result} {error} | 묶음 {out['groups']}/{len(groups)}, 줄 {out['lines']} | 기록: {LOG_DIR}/wipe_steps.csv (실행ID {log.id})", flush=True)
        write_run(log, opt, groups, out, result, error, started_at)
        node.destroy_node()
        rclpy.shutdown()
    sys.exit(code)


if __name__ == "__main__":
    main()
