# -*- coding: utf-8 -*-
# reach_check: 섞은 통을 들고 (3,3) 위 전달 자세까지 막힘없이 가는지 계산으로만 확인 (2026-12-16)
#   로봇은 움직이지 않음. 툴/TCP/모드 설정과 ikin/fkin 서비스만 부름 (가상 로봇에서 실행)
#   검사 방법은 shake_move 와 같음: 역기구학 도달, 관절 한계(J3 132), 손목 특이점(|J5| >= 10), 팔 모양 바뀜,
#   직선 경로는 50 mm / 10° 마다 중간 지점 검사, 그리퍼·잡은 통이 다른 병(A, B)과 30 mm 이상 떨어지는지
# [실행] 가상 브링업을 켠 뒤 (같은 ROS_DOMAIN_ID)
#   python3 reach_check.py               기본 높이 300 350 400
#   python3 reach_check.py 250 300 350   전달 높이 (TCP Z, mm) 를 직접 줌
#   python3 reach_check.py 300 yaw=-60,-30,0,30   그리퍼를 바닥 Z 축으로 돌린 방향도 봄 (통은 세운 채, A 각도에 더함)
import math
import sys

import rclpy
import DR_init

from labper.pour_move import (A_J, A_X, JOINT_LIMIT, JUMP_LIMIT, LIFT, PATH_DEG, PATH_MM, POS_TOL, ROBOT_ID,
                              ROT_TOL, STEP_JUMP, TCP, TCP_SIM, TCP_SIM_POS, TOOL, WRIST_MIN, B_X,
                              at, pos_gap, rot_gap, rot_zyz, dsr_set_mode, dsr_set_tcp, dsr_set_tool)
from labper.shake_move import BODY_X, BOTTLE_R, CLEAR, HIGH_Z, MIX_XYZ, gripper_points, bottle_gap

LIMIT = JOINT_LIMIT[:2] + [132.0] + JOINT_LIMIT[3:]
CELL_33 = (717.55 - 3 * 150.0, 221.38 - 3 * 150.0)   # 격자 규칙으로 계산한 (3,3) = (267.55, -228.62)
OTHERS = {"A": A_X[:2], "B": B_X[:2]}                 # 통을 들고 있을 때 피해야 할 병 (빈 통 자리는 비어 있음)


def main():
    args = sys.argv[1:]
    yaws = [0.0]
    for a in args:
        if a.startswith("yaw="):
            yaws = [float(v) for v in a[4:].split(",")]
    heights = [float(v) for v in args if not v.startswith("yaw=")] or [300.0, 350.0, 400.0]
    rclpy.init()
    node = rclpy.create_node("handover_reach_check", namespace=ROBOT_ID)
    DR_init.__dsr__id, DR_init.__dsr__model, DR_init.__dsr__node = ROBOT_ID, "m0609", node
    import DSR_ROBOT2 as dr
    from DR_common2 import posj, posx

    for c in (dr._ros2_get_robot_system, dr._ros2_fkin, dr._ros2_ikin, dr._ros2_get_solution_space,
              dr._ros2_config_create_tcp, dr._ros2_config_delete_tcp):
        while not c.wait_for_service(timeout_sec=2.0):
            print(f"기다리는 중: {c.srv_name}", flush=True)
    real = dr.get_robot_system() == 0
    if real:
        raise SystemExit("실제 로봇에 붙어 있음: 이 검사는 가상 로봇에서만 돌림")
    dsr_set_mode(node, 0)
    dr.del_tcp(TCP_SIM)
    dr.add_tcp(TCP_SIM, TCP_SIM_POS)
    if dsr_set_tool(node, TOOL) != 0 or dsr_set_tcp(node, TCP_SIM) != 0:
        raise SystemExit("툴/TCP 설정 실패")
    gap = pos_gap(dr.fkin(posj(A_J), dr.DR_BASE), A_X)
    if gap > 2.0:
        raise SystemExit(f"A 좌표와 관절값이 {gap:.1f} mm 다름: TCP 설정 확인")
    sol = int(dr.get_solution_space(posj(A_J)))

    def solve(target, ref_j, name, jump_limit=JUMP_LIMIT):
        q = [float(v) for v in dr.ikin(posx(target), sol, dr.DR_BASE)]
        q = [v + 360.0 * round((p - v) / 360.0) for v, p in zip(q, ref_j)]
        back = dr.fkin(posj(q), dr.DR_BASE)
        if pos_gap(back, target) > POS_TOL or rot_gap(back, target) > ROT_TOL:
            raise RuntimeError(f"{name} 에 도달할 수 없음 {[round(v, 1) for v in target]}")
        for k, (v, lim) in enumerate(zip(q, LIMIT), 1):
            if abs(v) > lim:
                raise RuntimeError(f"{name}: J{k} {v:.1f}° 가 한계 ±{lim:g}° 를 넘음")
        if abs(q[4]) < WRIST_MIN:
            raise RuntimeError(f"{name}: 손목 특이점 근처 J5 {q[4]:.1f}°")
        jump = max(abs(v - p) for v, p in zip(q, ref_j))
        if jump > jump_limit:
            raise RuntimeError(f"{name}: 관절값이 {jump:.0f}° 바뀜 (팔 모양이 바뀜)")
        return q

    def path(p0, p1, ref_j, name):
        n = max(2, math.ceil(pos_gap(p0, p1) / PATH_MM), math.ceil(rot_gap(p0, p1) / PATH_DEG))
        q = ref_j
        for i in range(n + 1):
            t = i / n
            q = solve([a + (b - a) * t for a, b in zip(p0, p1)], q, f"{name} ({t * 100:.0f}% 지점)",
                      STEP_JUMP if i else JUMP_LIMIT)
        return q

    def min_gap(poses):
        best = (1e9, None)
        for x in poses:
            r = rot_zyz(*x[3:6])
            pts = [[x[k] + sum(r[k][m] * p[m] for m in range(3)) for k in range(3)] for p in gripper_points(2 * BOTTLE_R)]
            for n, xy in OTHERS.items():
                d = min(bottle_gap(p, xy) for p in pts)
                if d < best[0]:
                    best = (d, n)
        return best

    def line_poses(p0, p1, n=12):
        return [[a + (b - a) * i / n for a, b in zip(p0, p1)] for i in range(n + 1)]

    def joint_poses(q0, q1, n=24):
        return [[float(v) for v in dr.fkin(posj([a + (b - a) * i / n for a, b in zip(q0, q1)]), dr.DR_BASE)]
                for i in range(n + 1)]

    # 섞기가 끝난 자리: shake_move 는 섞은 뒤 통 위 높은 곳(Z 520)으로 돌아감 -> 여기서 출발
    body_j = solve(BODY_X, A_J, "통 자리")
    up_j = path(BODY_X, at(BODY_X, 0, 0, LIFT), body_j, "통 자리 -> 위")
    high = BODY_X[:2] + [HIGH_Z] + BODY_X[3:]
    high_j = path(at(BODY_X, 0, 0, LIFT), high, up_j, "통 위 -> 높은 곳")
    mix = MIX_XYZ + A_X[3:]
    path(high, mix, high_j, "높은 곳 -> 섞는 곳")
    print(f"출발 자세 (섞은 뒤 통 위 높은 곳) {[round(v, 1) for v in high]}  관절 {[round(v, 1) for v in high_j]}")
    print(f"(3,3) 계산 좌표 x {CELL_33[0]:.2f}  y {CELL_33[1]:.2f}  (로봇 바닥 중심에서 수평 {math.hypot(*CELL_33):.0f} mm)\n")

    rows = []
    for z, yaw in [(z, y) for z in heights for y in yaws]:
        hand = [CELL_33[0], CELL_33[1], z, BODY_X[3] + yaw] + BODY_X[4:]   # 잡은 자세에서 바닥 Z 축으로 yaw 만 돌림
        above = hand[:2] + [HIGH_Z] + hand[3:]                    # (3,3) 위 높은 곳
        res = {"z": z, "yaw": yaw}
        try:
            q_hand = solve(hand, high_j, "전달 자세")
            res["관절"] = [round(v, 1) for v in q_hand]
        except RuntimeError as e:
            res["전달 자세"] = f"불가: {e}"
            rows.append(res)
            continue
        # 길 1: 높은 곳에서 Z 520 그대로 (3,3) 위로 직선 -> 똑바로 내려가기
        try:
            q_above = path(high, above, high_j, "높은 곳 -> (3,3) 위 직선")
            path(above, hand, q_above, "(3,3) 위 -> 전달 높이 직선")
            d, who = min_gap(line_poses(high, above) + line_poses(above, hand))
            res["길1 직선"] = f"가능, 병과 최소 {d:.0f} mm ({who})" + ("" if d >= CLEAR else f"  !! 기준 {CLEAR:g} mm 미만")
        except RuntimeError as e:
            res["길1 직선"] = f"불가: {e}"
        # 길 2: 높은 곳에서 전달 자세로 관절 이동
        d, who = min_gap(joint_poses(high_j, q_hand))
        jump = max(abs(a - b) for a, b in zip(high_j, q_hand))
        res["길2 관절"] = f"관절 최대 변화 {jump:.0f}°, 병과 최소 {d:.0f} mm ({who})" + ("" if d >= CLEAR else f"  !! 기준 {CLEAR:g} mm 미만")
        rows.append(res)

    for r in rows:
        print(f"== 전달 높이 TCP Z {r['z']:g} mm, 그리퍼 방향 {r['yaw']:+g}°")
        for k, v in r.items():
            if k not in ("z", "yaw"):
                print(f"   {k}: {v}")
    rclpy.shutdown()


if __name__ == "__main__":
    main()
