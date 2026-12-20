# -*- coding: utf-8 -*-
# ============================================================
# shake_move: 격자 (3,1) 의 빈 통을 위에서 똑바로 내려가 세워 잡기 -> 잡은 자세 그대로 섞는 곳(높은 곳)으로 이동
#             -> J6 으로 옆으로 기울여 섞기: 세운 자세에서 시계방향 160° -> 세움 -> 반시계방향 160° -> 세움, 이걸 2번 (빠르게)
#             -> 같은 자리에 위에서 똑바로 내려놓기 -> 시작좌표
# [길] 시작좌표는 TCP 가 병 입구보다 낮음(Z 219). 거기서 바로 통 위로 관절 이동하면 그리퍼가 빈 통을 스침
#      (모델 계산: 중간에 통과 겹침). 그래서 시작좌표에서 먼저 똑바로 올라간 뒤(START_UP_Z) 통 위 높은 곳(HIGH_Z)으로
#      관절 이동하고, 거기서 똑바로 내려감. 돌아올 때도 같은 길을 거꾸로.
#      움직이기 전에 모든 이동 구간에서 그리퍼(손가락, 몸통)가 병과 CLEAR mm 이상 떨어지는지 검사함
#      (잡으러 내려가는/놓고 올라오는 구간의 빈 통만 예외: 손가락을 다 벌려도 한쪽 약 23 mm)
# (좌표, 그리퍼, 안전 검사는 pour_move 것을 그대로 씀)
# !! 로봇과 그리퍼가 움직임. 빠르게 휘두르는 동작이 있음. 주변을 비우고 비상정지 버튼에 손을 두고 실행할 것 !!
#
# [준비] 터미널 1 : pour_move 와 같음 (sodreal / 가상 로봇은 sodvir, 이때 그리퍼는 움직이지 않음)
# [실행] 터미널 2
#   ros2 run labper shake_move            동작마다 Enter 를 눌러야 진행 (처음에는 이걸로)
#   ros2 run labper shake_move auto       처음에 Enter 한 번만 누르고 끝까지 진행
# [중단] Ctrl+C : 그 자리에서 멈추고 종료 (잡은 물건은 놓지 않음)
# [기록] labper/logs/shake_runs.csv (실행 1번당 1줄), shake_steps.csv (단계 1개당 1줄)
#
# [방향] 잡은 자세에서 그리퍼(툴 Z)는 +X(로봇 반대쪽)를 봄. J6 + 는 로봇 쪽에서 그리퍼 끝을 바라볼 때 시계방향
#        통 축은 툴 Y, 손가락은 툴 X 방향으로 벌어짐
# ============================================================
import datetime
import math
import sys
import time

import rclpy
from rclpy.signals import SignalHandlerOptions
import DR_init

from labper import collision, run_signal

from labper.pour_move import (A_J, A_X, ACC_J, FAST, GRIP_FORCE, JOINT_LIMIT, JOINT_TOL, JUMP_LIMIT, LIFT, OPEN_FORCE,
                              OPEN_WIDTH, PATH_DEG, PATH_MM, POS_TOL, RELEASE_GAP, ROT_TOL, SIM_JOINT_TOL, SIM_POS_TOL, B_X,
                              MOUTH_Z, SLOW, START_J, STEP_JUMP, TCP, TCP_SIM, TCP_SIM_POS, TOOL, VEL_J, WRIST_MIN, Gripper,
                              RunLog, at, feel, pos_gap, rot_gap, rot_zyz)
from labper.robot_common import ROBOT_ID, append_csv, r2, stop_robot, dsr_set_mode, dsr_set_tcp, dsr_set_tool

# --- 빈 통 자리: 격자 (3,1) (lid_open 의 통 1번 자리). 높이와 그리퍼 각도는 pour_move 의 A/B 와 같음 ---
# A/B 처럼 -X 쪽 50 mm 앞에서 밀고 들어가면 몸통에 가까워 J3 136° (실제 로봇 한계 넘음).
# 그래서 LIFT(240 mm) 위에서 똑바로 내려가 잡고, 놓을 때도 똑바로 내려놓음 (lid_open 과 같은 방식)
BODY_X = [567.55, -228.62, A_X[2]] + A_X[3:]
# 잡는 곳의 J3 가 130.7° 라 이 프로그램만 J3 검사 한계를 132° 로 (실제 로봇: 131.4° 통과, 134.8° 거부)
LIMIT = JOINT_LIMIT[:2] + [132.0] + JOINT_LIMIT[3:]

# --- 섞는 곳: 잡은 자세 그대로 가는 TCP 위치 (mm) ---
# 통 바로 위에서 시작좌표 쪽으로 조금 옮긴 곳 (모델 계산: 가는 길 J3 120° 이하, |J5| 43° 이상).
# 높이 520 은 J6 160° 회전(통 끝이 TCP 에서 약 130 mm 까지 휘둘러짐) 때도 병 입구(Z 231)보다 한참 위
MIX_XYZ = [525.0, -200.0, 520.0]
HIGH_Z = 520.0         # 통 위 높은 곳: 시작좌표에서 여기로 관절 이동한 뒤 똑바로 내려감
START_UP_Z = 450.0     # 시작좌표에서 손목을 돌리기 전에 먼저 똑바로 올라가는 높이

TWIST_DEG = 160.0      # J6 을 돌리는 각도. 세운 자세에서 시계방향(+) 160 -> 세움 -> 반시계방향(-) 160 -> 세움
TWIST_REPEAT = 2       # 위 동작을 몇 번 할지
TWIST_VEL, TWIST_ACC = 220.0, 600.0   # J6 회전 속도 (deg/s, deg/s^2). M0609 J6 최대 225 deg/s (이전 150, 300)
# 빈손 이동 속도: 관절 deg/s, 직선 mm/s. 보통은 위와 같고 full_process speed= 만 올림. 물건을 들었을 때·자리에 내리고 올릴 때·무게 잴 때는 안 씀
FREE_J, FREE_LINE = VEL_J, FAST
LIFT_V = SLOW          # 통을 잡아 드는 속도 (mm/s). full_fast 만 올림
QUICK_PUT = 0          # full_fast 만 1: 컵·통을 들고 내려놓을 때 NEAR_UP 위까지는 든 이동 속도로, 나머지만 SLOW
NEAR_UP = 160.0        # speed= 로 빨리 내려가고 올라올 때, 자리에서 이 높이(mm) 안은 SLOW. 병 입구가 잡는 곳보다 약 126 mm 위

# --- 부딪힘 검사 ---
CLEAR = 30.0           # 이동하는 동안 그리퍼(와 잡은 통)가 병과 이만큼(mm) 이상 떨어져야 함
BOTTLE_R = 31.65       # 병 몸통 반지름 (지름 63.3)
# 실제로 놓여 있는 병: A(0,0), B(1,0), 빈 통(3,1). 다른 칸에 병을 놓으면 여기에 추가할 것
BOTTLES = [A_X[:2], B_X[:2], BODY_X[:2]]


def gripper_points(width):
    """그리퍼 겉모양을 점으로 (툴 좌표, mm). 손가락: 툴 X 로 width 만큼 벌어짐, TCP 근처 -75~+10.
    몸통: 플랜지(-205)~-75, 단면 80 x 44. RG2 치수를 넉넉하게 잡은 값"""
    pts = [(s * (width / 2 + 6), y, z) for s in (-1, 1) for y in (-12, 0, 12) for z in range(-75, 11, 7)]
    pts += [(x, y, z) for x in (-40, -20, 0, 20, 40) for y in (-22, 22) for z in range(-200, -74, 15)]
    pts += [(x, y, z) for x in (-40, 40) for y in (-11, 0, 11) for z in range(-200, -74, 15)]
    return pts


def bottle_gap(p, xy):
    """점 p 와 병(xy 에 서 있는 반지름 BOTTLE_R, 위끝 MOUTH_Z 원기둥)의 거리 (mm, 안이면 0 이하)"""
    rho = math.hypot(p[0] - xy[0], p[1] - xy[1]) - BOTTLE_R
    dz = p[2] - MOUTH_Z
    return rho if dz <= 0 else math.hypot(max(rho, 0.0), dz)


RISE_OK = 15.0       # 올라가기가 이만큼(mm) 안으로 모자라 멈추면 그 자리에서 다음으로 감
RISE_MARGIN = 30.0   # 닫기 끝에서 올라갈 때 '닿는 높이' 보다 이만큼(mm) 덜 올라감 (12-14 19:51 끝에서 3.3 mm 못 감)
WEIGH_PAUSE = 3.0        # 통 무게를 재려고 멈춰 있는 시간 (s)


def run(node, auto, log, from_here=False, check=None, short=None, to_home=True, keep=False, view=None, nowait=False, weigh=True):
    """check: dict 를 주면 통이 있는지만 봄 (full_process 시작 전): 섞기 때와 같은 길로 내려가 잡아 보고 바로 놓고 시작좌표로.
    check["통"] = 잡혔으면 True
    short: 통 확인(check)의 짧은 길 (full_process, 2026-12-15 사용자). 통 위 높은 곳(HIGH_Z)에 안 들름. 안 주면 예전 길 그대로
      {"above": True} 면 A/B 확인이 끝난 병 위에서 바로 통 위로 (시작좌표·그리퍼 벌리기·올라가기 뺌)
      {"stay": True}  면 시작좌표 위(START_UP_Z)에서 끝남 (다음이 뚜껑 열기). 통이 없는 것이 있으면 시작좌표로 내려옴
    to_home: False 면 섞기 끝에 통 위 높은 곳(HIGH_Z)에서 끝남 (full_process 에서 다음이 걸레질, 12-15 사용자). 시작좌표 위·시작좌표 안 들름
    keep: True 면 섞은 뒤 내려놓지 않고 통을 든 채 통 위 높은 곳(HIGH_Z)에서 끝남 (full_process 에서 다음이 사람에게 건네기, 12-16 사용자)
    view: 잡는 위치 보기 (grip_view, 12-17 사용자: 테이프 자리 표시). check 와 같은 길로 내려가 잡고, 잡은 채 멈춤
          view 초 (0 이면 Enter 를 누를 때까지) 뒤 벌리고 올라옴. check 에 dict 를 같이 줘야 함
    weigh: False 면 통 무게를 재려고 3 초씩 두 번 멈추는 것을 뺌 (full_process 의 평소 실행. 그 값은 로봇도 웹도 안 씀, 12-17 사용자)
    nowait: 첫 단계 Enter 도 안 기다림 (grip_view 가 출발 전에 따로 셈)"""
    import DSR_ROBOT2 as dr
    from DR_common2 import posj, posx
    from labper import link
    link.guard(node, dr)                     # 통신이 막히면 멈춰 있지 않고 까닭을 알리고 끝냄

    for c in (dr._ros2_get_robot_state, dr._ros2_get_robot_system, dr._ros2_set_current_tool,
              dr._ros2_set_current_tcp, dr._ros2_movej, dr._ros2_movel,
              dr._ros2_fkin, dr._ros2_ikin, dr._ros2_get_solution_space, dr._ros2_check_motion,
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

    # 툴/TCP 는 수동 모드(0)에서만 설정됨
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
        failed = [n for n, ok in (("툴", dsr_set_tool(node, TOOL) == 0), ("TCP", dsr_set_tcp(node, tcp) == 0),
                                  ("자동 모드", dsr_set_mode(node, 1) == 0)) if not ok]
        if not failed:
            break
        print(f"   !! {', '.join(failed)} 설정 실패 -> 다시 시도 ({attempt + 1}/2)", flush=True)
        time.sleep(1.0)
        dsr_set_mode(node, 0)
    else:
        raise RuntimeError(f"{', '.join(failed)} 설정 실패")
    print(f"툴 {TOOL} / TCP {tcp}", flush=True)

    f = dr.fkin(posj(A_J), dr.DR_BASE)
    gap = pos_gap(f, A_X)
    if gap > 2.0:
        raise RuntimeError(f"A 좌표와 관절값이 {gap:.1f} mm 다름: TCP 설정 확인")
    sol = int(dr.get_solution_space(posj(A_J)))

    def solve(target, ref_j, name, jump_limit=JUMP_LIMIT, space=None):
        """target 의 관절값 (도달 불가, 관절 한계, 손목 특이점, 팔 모양이 바뀌면 오류).
        space: 팔 모양 (없으면 A 자리와 같은 모양)"""
        q = [float(v) for v in dr.ikin(posx(target), sol if space is None else space, dr.DR_BASE)]
        q = [v + 360.0 * round((p - v) / 360.0) for v, p in zip(q, ref_j)]
        back = dr.fkin(posj(q), dr.DR_BASE)
        if pos_gap(back, target) > POS_TOL or rot_gap(back, target) > ROT_TOL:
            raise RuntimeError(f"{name} 에 도달할 수 없음: {[round(v, 1) for v in target]}")
        for k, (v, lim) in enumerate(zip(q, LIMIT), 1):
            if abs(v) > lim:
                raise RuntimeError(f"{name} 에 도달할 수 없음: J{k} {v:.1f}° 가 한계 ±{lim:g}° 를 넘음")
        if abs(q[4]) < WRIST_MIN:
            raise RuntimeError(f"{name} 이 손목 특이점 근처: J5 {q[4]:.1f}°")
        jump = max(abs(v - p) for v, p in zip(q, ref_j))
        if jump > jump_limit:
            raise RuntimeError(f"{name} 관절값이 기준과 {jump:.0f}° 다름 (팔 모양이 바뀜)")
        return q

    def path(p0, p1, ref_j, name, space=None):
        n = max(2, math.ceil(pos_gap(p0, p1) / PATH_MM), math.ceil(rot_gap(p0, p1) / PATH_DEG))
        q = ref_j
        for i in range(n + 1):
            t = i / n
            q = solve([a + (b - a) * t for a, b in zip(p0, p1)], q, f"{name} ({t * 100:.0f}% 지점)",
                      STEP_JUMP if i else JUMP_LIMIT, space)
        return q

    # --- 자세 계산 ---
    mix = MIX_XYZ + A_X[3:]                                      # 잡은 자세 그대로
    up = at(BODY_X, 0, 0, LIFT)                                  # 통 위 LIFT
    high = BODY_X[:2] + [HIGH_Z] + BODY_X[3:]                    # 통 위 높은 곳
    start_x = [float(v) for v in dr.fkin(posj(START_J), dr.DR_BASE)]
    start_up = start_x[:2] + [START_UP_Z] + start_x[3:]          # 시작좌표에서 똑바로 올라간 곳

    def gap_at(x, width, skip_body):
        """자세 x 에서 그리퍼와 병 사이 최소 거리. skip_body: 빈 통은 빼고 봄 (잡고 있을 때, 잡으러 내려갈 때)"""
        r = rot_zyz(*x[3:6])
        pts = [[x[k] + sum(r[k][m] * p[m] for m in range(3)) for k in range(3)] for p in gripper_points(width)]
        best = (1e9, None)
        for n, xy in zip(("A", "B", "빈 통", "C"), BOTTLES):
            if skip_body and n == "빈 통":
                continue
            d = min(bottle_gap(p, xy) for p in pts)
            if d < best[0]:
                best = (d, n)
        return best

    def check_clear(poses, width, skip_body, name):
        d, who = min(gap_at(x, width, skip_body) for x in poses)
        if d < CLEAR:
            raise RuntimeError(f"{name}: 그리퍼가 {who} 병과 {d:.0f} mm 까지 가까워짐 (기준 {CLEAR:g} mm)")
        return d

    def line_poses(p0, p1, n=12):
        return [[a + (b - a) * i / n for a, b in zip(p0, p1)] for i in range(n + 1)]

    def joint_poses(q0, q1, n=24):
        # 관절 이동은 관절값을 고르게 바꾸며 감 -> 중간 관절값을 fkin 해서 실제 지나가는 자세를 구함
        return [[float(v) for v in dr.fkin(posj([a + (b - a) * i / n for a, b in zip(q0, q1)]), dr.DR_BASE)]
                for i in range(n + 1)]

    print("경로 검사 중...", flush=True)
    t_check = time.monotonic()
    # 시작좌표는 그리퍼가 아래를 보는 다른 팔 모양 -> 그 모양 그대로 올라감
    start_up_j = path(start_x, start_up, START_J, "시작좌표 -> 위로", int(dr.get_solution_space(posj(START_J))))
    body_j = solve(BODY_X, A_J, "통 자리")
    up_j = path(BODY_X, up, body_j, f"통 자리 -> 위 {LIFT:g} mm")
    high_j = path(up, high, up_j, "통 위 -> 높은 곳")
    mix_j = path(high, mix, high_j, "통 위 높은 곳 -> 섞는 곳")
    if max(abs(a - b) for a, b in zip(path(up, mix, up_j, "통 위 -> 섞는 곳"), mix_j)) > 5.0:     # 들고 갈 때는 바로 감 (12-16 사용자)
        raise RuntimeError("통 위 -> 섞는 곳: 도착 관절값이 검사한 자세와 다름 (팔 모양이 바뀜)")
    twist_j = mix_j[:5] + [mix_j[5] + TWIST_DEG]      # 시계방향
    twist2_j = mix_j[:5] + [mix_j[5] - TWIST_DEG]     # 반시계방향
    for q6 in (twist_j[5], twist2_j[5]):
        if abs(q6) > LIMIT[5]:
            raise RuntimeError(f"J6 을 ±{TWIST_DEG:g}° 돌리면 {q6:.0f}° 로 한계를 넘음")
    # 부딪힘 검사 (빈손 = 다 벌린 폭, 잡았을 때 = 통 지름)
    gaps = [
        check_clear(line_poses(start_x, start_up), OPEN_WIDTH, False, "시작좌표 -> 위로"),
        check_clear(joint_poses(start_up_j, high_j), OPEN_WIDTH, False, "시작좌표 위 -> 통 위 높은 곳"),
        check_clear(line_poses(high, up), OPEN_WIDTH, False, "통 위 높은 곳 -> 통 위"),
        check_clear(line_poses(up, BODY_X), OPEN_WIDTH, True, "통 위 -> 잡는 곳 (빈 통 빼고)"),
        check_clear(line_poses(up, mix) + line_poses(mix, high) + line_poses(high, up), 2 * BOTTLE_R, True, "통 들고 섞는 곳으로, 돌아오기"),
        check_clear(joint_poses(high_j, start_up_j), OPEN_WIDTH, False, "통 위 높은 곳 -> 시작좌표 위"),
    ]
    if short is not None:
        # 새로 생긴 길도 같은 기준으로 검사
        gaps.append(check_clear(joint_poses(up_j, start_up_j), OPEN_WIDTH, False, "통 위 -> 시작좌표 위"))
        if short.get("above"):
            here_j = [float(v) for v in dr.get_current_posj()]
            here_x = [float(v) for v in dr.get_current_posx(dr.DR_BASE)[0]]
            # 높이 10 mm 까지: C 컵은 바닥이 높아 7 mm 위에서 끝남 (12-16). 지금 자리에서 가는 길은 아래에서 그대로 검사함
            if abs(here_x[2] - up[2]) > 10.0 or rot_gap(here_x, up) > 2.0:
                raise RuntimeError(f"병 위에서 통 위로 바로 가려는데 지금 자리가 병 위가 아님: {[round(v, 1) for v in here_x]}")
            q = path(here_x, up, here_j, "병 위 -> 통 위", int(dr.get_solution_space(posj(here_j))))
            if max(abs(a - b) for a, b in zip(q, up_j)) > 5.0:
                raise RuntimeError("병 위 -> 통 위: 도착 관절값이 검사한 자세와 다름 (팔 모양이 바뀜)")
            gaps.append(check_clear(line_poses(here_x, up), OPEN_WIDTH, False, "병 위 -> 통 위"))
    if from_here:
        # full_process 닫기 다음 (12-14 저녁 사용자): 시작좌표에 안 들름. 지금(통 위, 뚜껑 닫은 자세)에서 똑바로 위로 올라간 뒤
        # 관절 이동으로 통 위 높은 곳 자세로. 12-14 18:44 실제: 뚜껑 닫은 자세(J3 20°)는 팔이 거의 펴져 Z 323 도 못 감
        # -> 닿는 데까지만 올라감 (HIGH_Z 부터 10 mm 씩 낮춰 봄). 그 높이에서 통 위 높은 곳으로 바로 가는 길이 부딪힘 검사에
        #    걸리면 시작좌표 위(Z START_UP_Z)를 거쳐 감 (그 뒤는 원래 검사한 길)
        here_j = [float(v) for v in dr.get_current_posj()]
        here_x = [float(v) for v in dr.get_current_posx(dr.DR_BASE)[0]]
        here_sp = int(dr.get_solution_space(posj(here_j)))
        here_up, here_up_j = here_x, here_j
        z, q, ups = here_x[2], here_j, []
        while z < HIGH_Z:                                      # 10 mm 씩 올려 보며 닿는 데까지 (풀린 관절값을 이어 감)
            z = min(HIGH_Z, z + 10.0)
            tgt = here_x[:2] + [z] + here_x[3:]
            try:
                q = solve(tgt, q, f"지금 자리 -> 위로 (Z {z:.0f})", STEP_JUMP, here_sp)
            except RuntimeError:
                break
            ups.append((tgt, q))
        # 끝까지 가면 팔이 다 펴져 직선 이동이 못 따라감 (12-14 19:51 실제: Z 294 에서 3.3 mm 모자라 멈춤)
        # -> 닿는 높이보다 RISE_MARGIN 낮은 곳까지만 올라감. HIGH_Z 까지 다 풀리면(팔 여유 있음) 그대로
        if ups and ups[-1][0][2] < HIGH_Z:
            ups = [u for u in ups if u[0][2] <= ups[-1][0][2] - RISE_MARGIN]
        if ups and ups[-1][0][2] >= here_x[2] + 10.0:          # 10 mm 도 못 올라가면 올라가기는 건너뜀
            here_up, here_up_j = ups[-1]
        if here_up is not here_x:
            gaps.append(check_clear(line_poses(here_x, here_up), OPEN_WIDTH, True, "지금 자리 -> 위로 (빈 통 빼고, 똑바로 위)"))
        try:
            gaps.append(check_clear(joint_poses(here_up_j, high_j), OPEN_WIDTH, False, "지금 자리 위 -> 통 위 높은 곳"))
            via_start = False
        except RuntimeError as e:
            print(f"   ({e}) -> 시작좌표 위(Z {START_UP_Z:g})를 거쳐 감", flush=True)
            gaps.append(check_clear(joint_poses(here_up_j, start_up_j), OPEN_WIDTH, False, "지금 자리 위 -> 시작좌표 위"))
            via_start = True
        print(f"   닫기 끝 자리 Z {here_x[2]:.0f} -> 올라갈 수 있는 높이 Z {here_up[2]:.0f}"
              + (f" -> 시작좌표 위(Z {START_UP_Z:g})" if via_start else "") + f" -> 통 위 높은 곳(Z {HIGH_Z:g})", flush=True)
    log.check_s = time.monotonic() - t_check
    print(f"경로 검사 통과 | 병과 최소 간격 {min(gaps):.0f} mm (기준 {CLEAR:g}) | 섞는 곳 J {[round(v, 1) for v in mix_j]}",
          flush=True)

    # --- 움직이는 함수 (pour_move 와 같음) ---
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

    ptol, jtol = (POS_TOL, JOINT_TOL) if real else (SIM_POS_TOL, SIM_JOINT_TOL)

    def arrived(check, msg):
        t0 = time.monotonic()
        while not check():
            if dr.check_motion() != 0:
                t0 = time.monotonic()
            elif time.monotonic() - t0 > 3.0:
                raise RuntimeError(msg)
            time.sleep(0.1)

    def move(send, gap, tol, what, retry=True):
        for attempt in range(3 if retry else 1):
            if attempt and log.cur:
                log.cur["retry"] += 1
            collision.check(node, dr, what)
            if send() != 0:
                raise RuntimeError(f"{what} 실패")
            while not finish(what):   # 멈췄다가 복구했으면 같은 목표를 다시 보냄 (재시도 횟수에 안 셈)
                if send() != 0:
                    raise RuntimeError(f"{what} 실패")
            try:
                arrived(lambda: gap() <= tol, f"{what}: 목표에 도착하지 못함 (차이 {gap():.1f})")
                return
            except RuntimeError:
                if attempt == 2 or not retry:
                    raise
                print(f"   !! 목표 {gap():.1f} 앞에서 멈춤 -> 같은 목표로 다시 보냄 ({attempt + 1}/2)", flush=True)

    def now_j():
        return [float(v) for v in dr.get_current_posj()]

    def now_x():
        return dr.get_current_posx(dr.DR_BASE)[0]

    def joint(target, vel=VEL_J, acc=ACC_J, free=False):
        if free and FREE_J > VEL_J:
            vel, acc = FREE_J, 2 * FREE_J
        move(lambda: dr.amovej(posj(target), vel=vel, acc=acc),
             lambda: max(abs(a - b) for a, b in zip(now_j(), target)), jtol, "관절 이동")
        if log.cur:
            log.cur["jerr"] = max(abs(a - b) for a, b in zip(now_j(), target))

    def gap_to(target):
        x = now_x()
        return max(pos_gap(x, target), rot_gap(x, target) * ptol / ROT_TOL)

    def record(target):
        if log.cur:
            x = now_x()
            log.cur["pos"], log.cur["rot"] = pos_gap(x, target), rot_gap(x, target)

    def line(target, vel):
        move(lambda: dr.amovel(posx(target), vel=vel, acc=vel, ref=dr.DR_BASE),
             lambda: gap_to(target), ptol, "직선 이동")
        record(target)

    def drop(target):
        """빈손으로 자리까지 똑바로 내려가기. full_process speed= 일 때는 NEAR_UP 위까지 빠르게, 나머지는 SLOW"""
        if FREE_LINE > FAST:
            line(target[:2] + [target[2] + NEAR_UP] + target[3:], FREE_LINE)
        line(target, SLOW)

    def put_down(target):
        """들고 자리로 내려놓기. 보통은 전부 SLOW"""
        if QUICK_PUT:
            line(target[:2] + [target[2] + NEAR_UP] + target[3:], FAST)
        line(target, SLOW)

    def leave(low, top):
        """빈손으로 자리에서 똑바로 올라가기. full_process speed= 일 때는 NEAR_UP 까지 SLOW, 그 위는 빠르게"""
        if FREE_LINE > FAST:
            line(low[:2] + [low[2] + NEAR_UP] + low[3:], SLOW)
            line(top, FREE_LINE)
        else:
            line(top, SLOW)

    def rise(target):
        """닫기 끝에서 똑바로 올라가기. 팔 끝자리라 몇 mm 모자라 멈춰도(12-14 19:51 3.3 mm) 로봇이 정상이고
        RISE_OK mm 안이면 그 자리에서 다음(관절 이동)으로 감. 다음 관절 이동 길은 경로 검사를 했고 시작점이 몇 mm 다를 뿐"""
        try:
            line(target, FAST)
        except RuntimeError as e:
            g = gap_to(target)
            if dr.get_robot_state() != 1 or g > RISE_OK:
                raise
            print(f"   !! 올라가기 {g:.1f} mm 모자라 멈춤 ({e}) -> 로봇 정상, 이 자리에서 다음으로 감", flush=True)
            record(target)

    rg, held = Gripper(), [0.0]

    def open_first():
        if real:
            if rg.move(OPEN_WIDTH, OPEN_FORCE) and rg.width() < OPEN_WIDTH - 20:
                raise RuntimeError("그리퍼가 벌어지다(오므라들다) 무언가에 닿음")
            print(f"   폭 {rg.width():.1f} mm")
        else:
            print("   (가상 로봇: 그리퍼 건너뜀)")

    def grip():
        if real:
            if not rg.move(0.0, GRIP_FORCE):
                raise RuntimeError("실린더를 잡지 못함")
            held[0] = rg.width()
            print(f"   잡음: 폭 {held[0]:.1f} mm")
            log.cur["width"] = log.grip["통"] = held[0]
        else:
            print("   (가상 로봇: 그리퍼 건너뜀)")

    def still_held():
        if real and not rg.status() & rg.GRIPPED:
            raise RuntimeError("잡은 실린더를 놓침")

    def release():
        if real:
            rg.move(min(110.0, held[0] + RELEASE_GAP), OPEN_FORCE)
            w = rg.width()
            print(f"   놓음: 폭 {w:.1f} mm")
            log.cur["width"] = log.release["통"] = w
        else:
            print("   (가상 로봇: 그리퍼 건너뜀)")

    def twist(target):
        joint(target, TWIST_VEL, TWIST_ACC)
        still_held()

    def carry(target, vel):
        line(target, vel)
        still_held()

    mixing = []
    for n in range(1, TWIST_REPEAT + 1):
        mixing += [
            ("통", "섞기", f"[{n}/{TWIST_REPEAT}] J6 시계방향 {TWIST_DEG:g}° ({TWIST_VEL:g}°/s)", lambda: twist(twist_j)),
            ("통", "섞기", f"[{n}/{TWIST_REPEAT}] 세운 자세로", lambda: twist(mix_j)),
            ("통", "섞기", f"[{n}/{TWIST_REPEAT}] J6 반시계방향 {TWIST_DEG:g}°", lambda: twist(twist2_j)),
            ("통", "섞기", f"[{n}/{TWIST_REPEAT}] 세운 자세로", lambda: twist(mix_j)),
        ]
    def settle():
        """관제 PC 수집기가 힘을 읽어 통 무게를 낼 수 있게 멈춰 있기 (단계 이름의 '빈손 힘 재기'·'무게 재기' 를 보고 냄)"""
        if weigh:
            time.sleep(WEIGH_PAUSE)

    def try_grip():
        if view is not None:
            hold_view()
            return
        feel(rg, real, "통", check, log)

    def hold_view():
        """잡고 멈춰 있기: 손가락이 통에 닿은 자리를 보고 테이프를 두름"""
        w = None
        if real:
            ok = rg.move(0.0, GRIP_FORCE)
            w = rg.width()
            check["통"] = bool(ok and w > 10.0)
        else:
            check["통"] = True
        now = [round(float(v), 1) for v in dr.get_current_posx(dr.DR_BASE)[0]]
        print("   잡음" + ("" if w is None else f": 폭 {w:.1f} mm") + ("" if real else " (가상: 그리퍼는 안 움직임)")
              + f" | 잡는 TCP {now}", flush=True)
        if real and not check["통"]:
            print("   !! 통이 안 잡힘 (손가락끼리 맞닿음): 통이 받침에 꽂혀 있는지 확인", flush=True)
        print("   >> 손가락 패드의 위·아래 끝과, 손가락 끝이 통 옆면 어디까지 오는지 표시하세요", flush=True)
        if view > 0:
            for n in range(int(math.ceil(view)), 0, -1):
                print(f"   {n} 초 뒤 그리퍼를 벌림", flush=True)
                time.sleep(1.0)
        else:
            input("   표시가 끝나면 Enter (그리퍼를 벌리고 올라감)")
        if real:
            rg.move(OPEN_WIDTH, OPEN_FORCE)
            print(f"   벌림: 폭 {rg.width():.1f} mm", flush=True)
        if log.cur:
            log.cur["width"] = w

    if from_here:
        start = [("", "준비", f"그리퍼 {OPEN_WIDTH:g} mm 로 벌리기", open_first)]
        if here_up is not here_x:
            start.append(("통", "접근", f"지금 자리에서 똑바로 Z {here_up[2]:.0f} 까지 올라가기 (팔이 닿는 데까지)",
                          lambda: rise(here_up)))
        if via_start:
            start.append(("통", "접근", f"시작좌표 위(Z {START_UP_Z:g})로 관절 이동", lambda: joint(start_up_j, free=True)))
    else:
        start = [("", "준비", "시작좌표로 이동", lambda: joint(START_J, free=True)),
                 ("", "준비", f"그리퍼 {OPEN_WIDTH:g} mm 로 벌리기", open_first),
                 ("통", "접근", f"시작좌표에서 똑바로 Z {START_UP_Z:g} 까지 올라가기", lambda: line(start_up, FREE_LINE))]
    grip_label = "잡고 멈춰 있기 (테이프 자리 표시)" if view is not None else "통이 있는지 잡아 보고 바로 놓기 (들지 않음)"
    if check is not None and short is not None:
        steps = ([("통", "확인", f"병 위에서 바로 통 위 {LIFT:g} mm 로 이동", lambda: line(up, FREE_LINE))] if short.get("above")
                 else start + [("통", "확인", f"바로 통 위 {LIFT:g} mm 로 이동 (그리퍼 방향 맞추기)", lambda: joint(up_j, free=True))]) + [
            ("통", "확인", f"똑바로 {LIFT:g} mm 내려가기", lambda: drop(BODY_X)),
            ("통", "확인", grip_label, try_grip),
            ("통", "확인", f"빈손으로 똑바로 {LIFT:g} mm 올라오기", lambda: leave(BODY_X, up)),
            ("", "복귀", f"시작좌표 위(Z {START_UP_Z:g})로 이동", lambda: joint(start_up_j, free=True)),
        ]
        if not short.get("stay"):
            steps.append(("", "복귀", "똑바로 내려와 시작좌표로", lambda: line(start_x, FREE_LINE)))
    elif check is not None:
        steps = start + [
            ("통", "확인", f"통 위 높은 곳(Z {HIGH_Z:g})으로 이동 (그리퍼 방향 맞추기)", lambda: joint(high_j, free=True)),
            ("통", "확인", f"똑바로 통 위 {LIFT:g} mm 까지 내려가기", lambda: line(up, FREE_LINE)),
            ("통", "확인", f"똑바로 {LIFT:g} mm 내려가기", lambda: drop(BODY_X)),
            ("통", "확인", grip_label, try_grip),
            ("통", "확인", f"빈손으로 똑바로 {LIFT:g} mm 올라오기", lambda: leave(BODY_X, up)),
            ("통", "확인", f"똑바로 통 위 높은 곳(Z {HIGH_Z:g})까지 올라오기", lambda: line(high, FREE_LINE)),
            ("", "복귀", f"시작좌표 위(Z {START_UP_Z:g})로 이동", lambda: joint(start_up_j, free=True)),
            ("", "복귀", "똑바로 내려와 시작좌표로", lambda: line(start_x, FREE_LINE)),
        ]
    else:
        steps = start + [
        ("통", "접근", f"통 위 높은 곳(Z {HIGH_Z:g})으로 이동 (그리퍼 방향 맞추기)", lambda: joint(high_j, free=True)),
        ("통", "접근", f"똑바로 통 위 {LIFT:g} mm 까지 내려가기 (통 들 자세), 빈손 힘 재기" if weigh else f"똑바로 통 위 {LIFT:g} mm 까지 내려가기 (통 들 자세)", lambda: (line(up, min(FAST, 120)), settle())),
        ("통", "접근", f"똑바로 {LIFT:g} mm 내려가기", lambda: drop(BODY_X)),
        ("통", "잡기", "통 세워 잡기", grip),
        ("통", "옮기기", f"똑바로 {LIFT:g} mm 들기, 무게 재기" if weigh else f"똑바로 {LIFT:g} mm 들기", lambda: (carry(up, LIFT_V), settle())),
        ("통", "옮기기", f"잡은 자세 그대로 비스듬히 바로 섞는 곳으로 이동 {MIX_XYZ}", lambda: carry(mix, FAST)),   # 통 위 높은 곳에 안 들름 (12-16 사용자)
    ] + mixing + [
        ("통", "옮기기", "통 위 높은 곳으로 돌아가기", lambda: carry(high, FAST)),
        ("통", "옮기기", f"똑바로 통 위 {LIFT:g} mm 까지 내려가기", lambda: carry(up, FAST)),
        ("통", "내려놓기", f"똑바로 {LIFT:g} mm 내려놓기", lambda: put_down(BODY_X)),
        ("통", "놓기", "그리퍼 놓기", release),
        ("통", "물러나기", f"빈손으로 똑바로 {LIFT:g} mm 올라오기", lambda: leave(BODY_X, up)),
        ("통", "물러나기", f"똑바로 통 위 높은 곳(Z {HIGH_Z:g})까지 올라오기", lambda: line(high, FREE_LINE)),
    ] + ([
        ("", "복귀", f"시작좌표 위(Z {START_UP_Z:g})로 이동", lambda: joint(start_up_j, free=True)),
        ("", "복귀", "똑바로 내려와 시작좌표로", lambda: line(start_x, FREE_LINE)),
    ] if to_home else [])
    if keep and check is None:
        cut = next(i for i, st in enumerate(steps) if st[2] == "통 위 높은 곳으로 돌아가기")
        steps = steps[:cut + 1]                                  # 내려놓기부터는 안 함: 든 채 끝
    print(f"\n{'실제 로봇' if real else '가상 로봇 (그리퍼는 안 움직임)'} | 섞는 곳 {MIX_XYZ} | Ctrl+C = 멈춤")
    for i, (bottle, kind, name, action) in enumerate(steps, 1):
        t_wait = time.monotonic()
        if not auto or (i == 1 and not nowait):
            input(f"[{i}/{len(steps)}] {name}  - Enter 를 누르면 진행")
        else:
            print(f"[{i}/{len(steps)}] {name}", flush=True)
        log.begin(i, name, bottle, kind, time.monotonic() - t_wait, len(steps))
        collision.step(node, dr, name, action)
        log.end("완료", now_j())
    if check is not None and short is not None and short.get("stay") and not all(check.values()):
        print("통이 없어 작업을 안 하므로 시작좌표로 내려옴", flush=True)
        line(start_x, FAST)
    print("완료", flush=True)


def write_run(log, result, error, note):
    total = time.monotonic() - log.t0
    per = lambda kind: sum(r[2] for r in log.rows if r[1] == kind)
    row = {"실행ID": log.id, "날짜": datetime.datetime.now().strftime("%Y-%m-%d %H:%M:%S"),
           "로봇": log.mode, "auto": int(log.auto), "결과": result, "오류/중단 내용": error,
           "끝낸 단계 수": len(log.rows), "전체 시간(s)": r2(total),
           "로봇 동작 시간(s)": r2(sum(r[2] for r in log.rows)), "Enter 대기(s)": r2(sum(r[3] for r in log.rows)),
           "경로 검사(s)": r2(log.check_s), "섞기 시간(s)": r2(per("섞기")),
           "잡은 폭(mm)": r2(log.grip.get("통")), "놓은 폭(mm)": r2(log.release.get("통")),
           "최대 위치 오차(mm)": r2(log.pos_max), "최대 자세 오차(deg)": r2(log.rot_max),
           "재시도 합계": sum(r[4] for r in log.rows), "최대 |J3|(deg)": r2(log.j3_max),
           "J6 회전(deg)": TWIST_DEG, "J6 속도(deg/s)": TWIST_VEL, "J6 가속도(deg/s^2)": TWIST_ACC,
           "섞기 횟수": TWIST_REPEAT, "섞는 곳": " ".join(f"{v:g}" for v in MIX_XYZ), "메모": note}
    append_csv("shake_runs.csv", row)
    return row


def main():
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    node = rclpy.create_node("shake_move", namespace=ROBOT_ID)
    DR_init.__dsr__node = node
    code = 1
    log = RunLog("auto" in sys.argv[1:], prefix="shake_")
    sig = run_signal.RunSignal("shake_move").start()    # /labper/run 신호: 수집기가 그동안 녹화
    result, error = "오류", ""
    try:
        run(node, log.auto, log)
        code, result = 0, "완료"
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
        note = ""
        if result == "완료":
            try:
                note = input("메모 (관찰한 것. 없으면 Enter): ").strip()
            except (KeyboardInterrupt, EOFError):
                pass
        try:
            row = write_run(log, result, error, note)
            print(f"기록: shake_runs.csv, shake_steps.csv  (전체 {row['전체 시간(s)']} s)", flush=True)
        except OSError as e:
            print(f"기록 실패: {e}", flush=True)
        node.destroy_node()
        rclpy.shutdown()
    sys.exit(code)


if __name__ == "__main__":
    main()
