# -*- coding: utf-8 -*-
"""뚜껑 열기(lid_open)와 닫기(lid_close)가 같이 쓰는 동작. 두 파일에 따로 있던 같은 함수를 합침 (2026-12-20, 동작은 그대로)
속도(FAST, SLOW 등)와 뚜껑 놓는 자리(PLACE_*)는 실행할 때 바뀌므로 여기 두지 않고 각 파일에 있음."""
import math
import time

from labper import settings

TURN = settings.LID.TURN
TURN_VEL = settings.LID.TURN_VEL
# 뚜껑을 잡고 돌릴 때의 직선 속도·가속도. full_fast 가 SLOW, ACC_J 를 올려도 돌리기는 그대로
TURN_LINE, TURN_ACC = settings.LID.SLOW, settings.LID.ACC_J
SLOW_MAX = settings.LID.SLOW_MAX
SHIFT_MAX = settings.LID.SHIFT_MAX
LID_CLOSE = settings.LID.LID_CLOSE
GRIP_TRY = settings.LID.GRIP_TRY
HOLD_GAP = settings.LID.HOLD_GAP
DOWN_STIFF = settings.LID.DOWN_STIFF
DOWN_VEL, DOWN_N, DOWN_GAP = settings.LID.DOWN_VEL, settings.LID.DOWN_N, settings.LID.DOWN_GAP
J3_MAX = settings.LID.J3_MAX
POLL = settings.LID.POLL


def same_pose(j):
    """J4 가 180 근처면, 손끝 자세는 같고 손목만 반대로 꺾인 관절값으로 바꿈.
    딴 값(J4=180)대로 가면 시작좌표(J4=0)에서 손목이 반 바퀴 뒤집히며 그리퍼가 크게 휘둘러짐.
    이 값은 J4=0 근처라 그럴 일이 없고, J6 이 +180 에서 시작해 왼쪽(-)으로 돌릴 여유도 생김"""
    if abs(j[3]) <= 90:
        return list(j)
    turn = math.copysign(180.0, j[3])
    j6 = j[5] + (180.0 if j[5] < 90.0 else -180.0)
    return [j[0], j[1], j[2], j[3] - turn, -j[4], j6]


def spun(j):
    """j 에서 뚜껑을 돌린 뒤의 관절값 (J6 만 TURN 만큼 왼쪽)"""
    return j[:5] + [j[5] - TURN]


def solver(dr):
    """좌표 -> 관절값 함수 (dr_controller 의 ikin 을 씀)"""
    from DR_common2 import posj, posx

    def solve(x, near, limit, what):
        """좌표 x 의 관절값. near 와 같은 팔 모양으로 풀고, limit(deg) 보다 다르면 오류"""
        sol = dr.get_solution_space(posj(near))
        q = [float(v) for v in dr.ikin(posx(x), int(sol), dr.DR_BASE)]
        q = [v + 360.0 * round((n - v) / 360.0) for v, n in zip(q, near)]
        if max(abs(v - n) for v, n in zip(q, near)) > limit:
            raise RuntimeError(f"{what}의 관절값이 이상함: {q}")
        if abs(q[2]) > J3_MAX:
            raise RuntimeError(f"{what}: 로봇에 너무 가까워 팔이 다 접힘 (J3 {q[2]:.0f}도)")
        return q

    return solve


def arrive(read, target, limit, what):
    """목표에 왔는지 확인하고 남은 차이를 돌려줌. 아직 움직이는 중이면 멈출 때까지 더 기다림"""
    now = read()
    while True:
        left = max(abs(a - b) for a, b in zip(now, target))
        if left <= limit:
            return left
        time.sleep(0.4)
        before, now = now, read()
        if max(abs(a - b) for a, b in zip(now, before)) < 0.1:
            raise RuntimeError(f"목표 {what}에 도착하지 못함 ({left:.1f} 남음): 다른 PC 가 멈췄는지 확인")


def holder(rg, real, held):
    """잡은 것을 놓쳤는지 보는 두 함수. held[0]: 잡았을 때의 그리퍼 폭"""
    def slipped():
        """잡은 뚜껑을 놓쳤는지"""
        return real and (not rg.status() & rg.GRIPPED or abs(rg.width() - held[0]) > HOLD_GAP)

    def still_held():
        if real:
            w = rg.width()
            if not rg.status() & rg.GRIPPED or abs(w - held[0]) > HOLD_GAP:
                raise RuntimeError(f"잡은 것을 놓침 (폭 {held[0]:.1f} -> {w:.1f} mm)")

    return slipped, still_held


def turner(dr, arm, speed):
    """순응제어 중에 돌리는 함수"""
    from DR_common2 import posx
    moving, halt, j6 = arm.moving, arm.halt, arm.j6

    def turn(total, done, every, rise=0.0):
        """순응제어 중에 total 도 돌림 (- 왼쪽, + 오른쪽). done() 이 True 면 거기서 멈추고 True. rise: 같이 올라가는 높이 (mm).
        순응제어 중에는 관절 이동이 안 되고 직선 이동은 한 번에 180도까지라, 직선 이동으로 90도씩 나눠 돌림"""
        k = min(speed, SLOW_MAX)
        left = abs(total)
        while left > 0.5:
            part_turn = math.copysign(min(90.0, left), total)
            before = j6()
            up = rise * abs(part_turn / total)      # 툴 Z 는 아래를 보므로 - 가 위
            if dr.amovel(posx([0.0, 0.0, -up, 0.0, 0.0, part_turn]), vel=[TURN_LINE, TURN_VEL * k],
                         acc=[TURN_LINE, TURN_ACC * k], ref=dr.DR_TOOL, mod=dr.DR_MV_MOD_REL) != 0:
                raise RuntimeError("돌리는 동작 실패")
            time.sleep(0.2)
            while moving():
                if done():
                    halt()
                    return True
                time.sleep(every)
            if dr.get_robot_state() != 1:
                raise RuntimeError("돌리는 중 로봇이 멈춤: 펜던트 알람 확인")
            if abs(j6() - before - part_turn) > 10.0:
                raise RuntimeError(f"{part_turn:g}도 돌리려 했는데 {j6() - before:.0f}도 돌아감")
            left -= abs(part_turn)
        return False

    return turn


def soft_gripper(rg, real, held, where, open_first, slipped):
    """순응제어 중에 뚜껑을 잡는 함수"""
    def grip_soft(a, power):
        """순응제어 중에 뚜껑 잡기. 한쪽 손가락이 먼저 닿으면 통을 미는 대신 팔이 따라감. 안 잡히면 벌렸다 다시 잡음"""
        b = where()
        if math.hypot(b[0] - a[0], b[1] - a[1]) > 3.0:
            raise RuntimeError("잡기 전인데 팔이 옆으로 흐름: 툴 무게 설정 확인")
        for n in range(1, GRIP_TRY + 1):
            ok = not real or rg.move(LID_CLOSE, power)
            if real:
                held[0] = rg.width()
                print(f"   {'잡음' if ok else '안 잡힘'}: 폭 {held[0]:.1f} mm", flush=True)
            time.sleep(0.5)
            if ok and not slipped():
                break
            if n == GRIP_TRY:
                raise RuntimeError(f"{n}번 해도 뚜껑이 안 잡힘")
            print(f"   벌렸다가 다시 잡음 ({n + 1}/{GRIP_TRY})", flush=True)
            open_first()
            time.sleep(0.5)
        b = where()
        shift = (b[0] - a[0], b[1] - a[1])
        print(f"   뚜껑을 따라 옆으로 X {shift[0]:+.1f}, Y {shift[1]:+.1f} mm 움직임", flush=True)
        if math.hypot(*shift) > SHIFT_MAX:
            raise RuntimeError("뚜껑이 너무 치우쳐 있음: 통 위치 확인")
        return b

    return grip_soft


def lowerer(dr, arm, still_held):
    """뚜껑을 든 채 내려가는 함수"""
    from DR_common2 import posx
    force, rest_force, halt, soft, moving, where = arm.force, arm.rest_force, arm.halt, arm.soft, arm.moving, arm.where

    def down(target):
        """뚜껑을 든 채 순응제어로 천천히 내려감. 일찍 닿으면 멈추고 물어봄"""
        still_held()
        hit, over = None, 0
        with soft(DOWN_STIFF):
            rest = rest_force()
            if dr.amovel(posx(target), vel=DOWN_VEL, acc=DOWN_VEL, ref=dr.DR_BASE) != 0:
                raise RuntimeError("내려가는 동작 실패")
            time.sleep(0.2)
            while moving():
                push = math.dist(force()[:3], rest[:3])
                over = over + 1 if push > DOWN_N else 0     # 순간적으로 튀는 값은 무시
                if over >= 2:
                    halt()
                    hit = push
                    break
                time.sleep(POLL)
            if dr.get_robot_state() != 1:
                raise RuntimeError("내려가는 중 로봇이 멈춤: 펜던트 알람 확인")
            gap = where()[2] - target[2]
        print(f"   {f'{hit:.0f} N 으로 닿아서 멈춤' if hit else '끝까지 내려감'} (목표보다 {gap:+.1f} mm)", flush=True)
        still_held()
        if gap > DOWN_GAP:
            input("   !! 목표보다 높은 곳에서 멈춤. 통이나 그리퍼가 닿았는지 확인 !!  "
                  "여기서 다음 단계로 가도 되면 Enter, 아니면 Ctrl+C (잡은 채 멈춤)")

    return down
