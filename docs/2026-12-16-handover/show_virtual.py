# -*- coding: utf-8 -*-
# show_virtual: 가상 로봇을 섞기 끝난 자리 -> (3,3) 위 전달 자세로 실제로 움직여 RViz 에서 눈으로 확인 (2026-12-16)
#   가상 로봇에서만 돎 (실제 로봇이면 바로 끝냄). 그리퍼·힘은 쓰지 않음
#   길: 시작좌표 -> 똑바로 위(Z 450) -> 관절 이동으로 통 위 높은 곳(Z 520, 섞기 끝난 자리)
#       -> Z 520 그대로 (3,3) 위로 직선 (그리퍼를 바닥 Z 축으로 yaw° 돌리며) -> 똑바로 내려가 전달 높이
# [실행] python3 show_virtual.py [z=350] [yaw=30] [back]   (back: 끝나면 같은 길로 시작좌표까지 돌아감)
#        python3 show_virtual.py loop [hold=3]             갔다 오기를 Ctrl+C 할 때까지 반복 (RViz 를 돌려 가며 보기)
#        python3 show_virtual.py repeat=5                  5 번 반복
import sys
import time

import rclpy
import DR_init

from labper.pour_move import (A_J, ROBOT_ID, START_J, TCP_SIM, TCP_SIM_POS, TOOL, dsr_set_mode, dsr_set_tcp,
                              dsr_set_tool)
from labper.shake_move import BODY_X, HIGH_Z, START_UP_Z

CELL_33 = (267.55, -228.62)


def main():
    opt = dict(a.split("=", 1) for a in sys.argv[1:] if "=" in a)
    z, yaw, back = float(opt.get("z", 350)), float(opt.get("yaw", 30)), "back" in sys.argv[1:]
    repeat = 0 if "loop" in sys.argv[1:] else int(opt.get("repeat", 1))   # 0 = Ctrl+C 할 때까지
    hold = float(opt.get("hold", 3))                                       # 전달 자세에서 멈추는 시간 (s)
    rclpy.init()
    node = rclpy.create_node("handover_show", namespace=ROBOT_ID)
    DR_init.__dsr__id, DR_init.__dsr__model, DR_init.__dsr__node = ROBOT_ID, "m0609", node
    import DSR_ROBOT2 as dr
    from DR_common2 import posj, posx

    for c in (dr._ros2_get_robot_system, dr._ros2_movej, dr._ros2_movel, dr._ros2_fkin,
              dr._ros2_config_create_tcp, dr._ros2_config_delete_tcp):
        while not c.wait_for_service(timeout_sec=2.0):
            print(f"기다리는 중: {c.srv_name}", flush=True)
    if dr.get_robot_system() == 0:
        raise SystemExit("실제 로봇에 붙어 있음: 이 스크립트는 가상 로봇에서만 돌림")
    dsr_set_mode(node, 0)
    dr.del_tcp(TCP_SIM)
    dr.add_tcp(TCP_SIM, TCP_SIM_POS)
    if dsr_set_tool(node, TOOL) != 0 or dsr_set_tcp(node, TCP_SIM) != 0 or dsr_set_mode(node, 1) != 0:
        raise SystemExit("툴/TCP/자동 모드 설정 실패")

    start_x = [float(v) for v in dr.fkin(posj(START_J), dr.DR_BASE)]
    start_up = start_x[:2] + [START_UP_Z] + start_x[3:]
    high = BODY_X[:2] + [HIGH_Z] + BODY_X[3:]
    above = [CELL_33[0], CELL_33[1], HIGH_Z, BODY_X[3] + yaw] + BODY_X[4:]
    hand = above[:2] + [z] + above[3:]
    sol = int(dr.get_solution_space(posj(A_J)))
    high_j = [float(v) for v in dr.ikin(posx(high), sol, dr.DR_BASE)]

    def step(msg, fn):
        print(f"-> {msg}", flush=True)
        fn()
        time.sleep(0.5)

    step("시작좌표", lambda: dr.movej(posj(START_J), vel=40, acc=80))
    n = 0
    try:
        while True:
            n += 1
            if repeat != 1:
                print(f"\n=== {n} 번째" + ("" if repeat == 0 else f" / {repeat}"), flush=True)
            step(f"똑바로 위 Z {START_UP_Z:g}", lambda: dr.movel(posx(start_up), vel=[150, 60], acc=[300, 120], ref=dr.DR_BASE))
            step(f"관절 이동: 통 위 높은 곳 Z {HIGH_Z:g} (섞기 끝난 자리)", lambda: dr.movej(posj(high_j), vel=40, acc=80))
            step(f"Z {HIGH_Z:g} 그대로 (3,3) 위로 직선, 그리퍼 {yaw:+g}°", lambda: dr.movel(posx(above), vel=[150, 60], acc=[300, 120], ref=dr.DR_BASE))
            step(f"똑바로 내려가 전달 높이 Z {z:g}", lambda: dr.movel(posx(hand), vel=[100, 60], acc=[200, 120], ref=dr.DR_BASE))
            q = [round(float(v), 1) for v in dr.get_current_posj()]
            print(f"도착: 관절 {q}  ({hold:g} 초 멈춤)", flush=True)
            if not (back or repeat != 1):
                break
            time.sleep(hold)
            step("다시 위로", lambda: dr.movel(posx(above), vel=[100, 60], acc=[200, 120], ref=dr.DR_BASE))
            step("높은 곳으로", lambda: dr.movel(posx(high), vel=[150, 60], acc=[300, 120], ref=dr.DR_BASE))
            step("시작좌표로", lambda: dr.movej(posj(START_J), vel=40, acc=80))
            if repeat and n >= repeat:
                break
    except KeyboardInterrupt:
        print("\n그만 (Ctrl+C)", flush=True)
    rclpy.shutdown()


if __name__ == "__main__":
    main()
