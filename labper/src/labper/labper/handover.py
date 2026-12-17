# -*- coding: utf-8 -*-
# ============================================================
# handover: 섞은 통을 옆(3번 열 바깥, -Y 쪽)에 선 사람에게 팔을 뻗어 내밀고 기다리다가, 사람이 잡고 들어 올리면 그리퍼를 놓음 (2026-12-16 사용자 요청)
#
# [놓는 판단] 들고 멈춘 뒤 수직 힘 Fz (베이스 기준, N) 기준값을 잡음. 통 무게는 아래로 걸려 Fz 가 음수.
#   사람이 받쳐 들면 Fz 가 0 쪽으로 오름 -> 받친 힘 = Fz - 기준.
#   받친 힘이 통 무게의 drop(50 %) 이상인 상태가 hold(0.4 초) 이어지면 놓음.
#   옆으로 툭 치거나 위에서 누르면 받친 힘이 짧거나 음수라 안 놓음. 놓는 순간에는 이미 사람이 무게를 받치고 있음.
#   timeout(30 초) 이 지나도 아무도 안 가져가면 알리고 계속 들고 기다림 (사용자 결정). Ctrl+C 로 끝냄.
# [main 06af0ea 기준, 12-16] 컵 자리 A (0,0), B (0,1), C (0,2) 와 그리퍼(잡은 통 포함)가 CLEAR(30 mm) 이상 떨어지는지 출발 전에
#   shake_move 의 그리퍼 모형으로 모든 길을 봄 (C 는 full_test 가 shake_move.BOTTLES 에 더하는 자리와 같음).
#   뚜껑 놓는 자리 (2,3) 은 이 길의 Z 520 아래. 섞기가 끝날 때는 뚜껑이 이미 닫혀 있어 비어 있음.
#   공정에 붙일 곳은 full_test (full_process 는 main 에서 지워짐): 섞기 끝(to_home=False, 통 위 Z 520) 에서 from_high 로 부름
# [힘 값] 실제 로봇: get_tool_force 를 dt(0.1 초) 마다 (서비스를 너무 자주 부르면 컨트롤러 응답이 막힘, CLAUDE.md)
#         가상 로봇: 힘 값이 없어서 가짜 힘 (FakeForce). fake=key (키보드) / fake=auto (정해진 순서)
# [길] 시작좌표 -> 위 Z 450 -> 관절 이동 통 위 높은 곳 Z 520 (섞기 끝난 자리) -> 사람 쪽 (x, y, z) 로 한 번에 직선
#      (그리퍼를 바닥 Z 축으로 yaw° 돌려 사람 쪽을 보게, 마지막 120 mm 는 천천히) -> [기다림, 놓기] -> 그리퍼 뒤쪽으로 back mm 물러남
#      -> 똑바로 Z 520 -> 시작좌표 위 -> 시작좌표.
#      12-16 저녁 사용자: 정말 사람이 건네주는 것처럼. 그 전에는 (3,3) 위 (268, -229, 350, yaw 30) 에서 들고만 있었음 (실제 로봇 2 번 됨)
#   pick: 시작좌표 -> 통 위 높은 곳 다음에, 섞는 통 자리 (1,3) 에 놓인 통을 shake_move 와 같은 방식으로 잡음
#         (통 위 LIFT 240 mm -> 똑바로 내려가 잡기 -> 똑바로 들기) 뒤 위 길을 이어 감. 시작좌표에서 잡으면 그리퍼가 아래를 봐서
#         통 자리 자세로 가는 동안 통이 90° 돌기 때문 (12-16 사용자). 잡힌 폭이 HELD_W 밖이면 벌리고 멈춤
#
# [실행]
#   가상: ros2 run labper handover                 키보드로 사람 흉내 (l Enter = 잡고 들어 올림, t = 툭 침, p = 살짝 받침,
#                                                   d = 위에서 누름, r = 원래대로)
#         ros2 run labper handover fake=auto       정해진 순서 (툭 침 -> 살짝 받침 -> 누름 -> 들어 올림) 로 자동
#         ros2 run labper handover pick fake=auto  통 자리에서 잡는 것부터. RD2_SIM_MISSING=통 이면 통이 없는 것으로 흉내
#   실제: ros2 run labper handover pick load_g=350 통을 섞는 통 자리 (1,3) 에 두고, 로봇이 잡는 것부터 (실물 단독 시험은 이것)
#         ros2 run labper handover held load_g=350 그리퍼가 이미 통을 잡고 있을 때 (pick 도 held 도 없으면 시작 안 함)
#   옵션: x=268 y=-550 z=450 yaw=-50 (건네는 자리·방향) drop=0.5 hold=0.4 timeout=30 back=100 load_g=300 (통 무게 g, 판단 기준)
# [중단] Ctrl+C : 그 자리에서 멈추고 종료 (잡은 통은 놓지 않음)
# [기록] 화면 run_logs/, 한 번에 한 줄 logs/handover_runs.csv
# ============================================================
import os
import math
import random
import sys
import threading
import time

G = 9.80665
DEFAULTS = {"x": 268.0, "y": -550.0, "z": 450.0, "yaw": -50.0, "drop": 0.5, "hold": 0.4, "timeout": 30.0, "dt": 0.1,
            "settle": 1.5, "base_n": 10, "back": 100.0, "load_g": 300.0}
NEAR = 120.0                    # 사람에게 내밀 때 마지막 이만큼(mm) 은 천천히
HELD_W = (40.0, 90.0)           # 실제 로봇 held: 이 폭 사이로 잡혀 있어야 통을 든 것으로 봄 (통 지름 63.3)
SIM_W = 63.3                    # 가상 그리퍼: 통을 잡은 폭으로 그림
SIM_OPEN_RAD, SIM_CLOSED_RAD = -0.558505, 0.785398


def trim_mean(xs, cut=0.2):
    """위아래 cut 비율씩 버린 평균 (pour_target 과 같음)"""
    xs = sorted(xs)
    k = int(len(xs) * cut) if len(xs) >= 5 else 0
    xs = xs[k:len(xs) - k] if k else xs
    return sum(xs) / len(xs)


STEADY_N, STEADY_TRIES = 0.3, 15     # 이어서 잰 두 평균이 이 안(N)으로 같아야 힘이 가라앉은 것으로 봄 / 최대 몇 번 재 보나


def steady_base(window, tries=STEADY_TRIES, tol=STEADY_N):
    """힘이 가라앉을 때까지 window() (한 번에 여러 개 읽은 목록) 를 되풀이해 기준값을 잡음. -> 평균 또는 None (안 가라앉음)
    12-16 16:42 실제 로봇: 도착 1.5 초 뒤 바로 기준을 잡았더니 1.4 초 만에 놓음 (사람이 약 7 N 으로 들어 올린 것, 사용자 확인). 저절로 놓지 않게 더 확실히 함"""
    last = None
    for _ in range(tries):
        vals = window()
        if not vals:
            raise RuntimeError("힘 값을 읽지 못함")
        now = trim_mean(vals)
        if last is not None and abs(now - last) <= tol:
            return (now + last) / 2
        last = now
    return None


class ReleaseJudge:
    """놓을지 판단 (ROS 없이 시험할 수 있게 따로 둠).
    update(t, fz) -> "release" (놓기) / "timeout" (시간 초과를 처음 넘은 때 한 번) / "wait" """

    def __init__(self, base_fz, load_n, drop=0.5, hold=0.4, timeout=30.0, t0=0.0):
        self.base, self.load = base_fz, max(load_n, 0.5)
        self.need, self.hold, self.timeout, self.t0 = drop * self.load, hold, timeout, t0
        self.since, self.timed_out, self.max_ratio = None, False, 0.0

    def ratio(self, fz):
        """받친 힘 / 통 무게 (위로 받치면 +)"""
        return (fz - self.base) / self.load

    def update(self, t, fz):
        r = self.ratio(fz)
        self.max_ratio = max(self.max_ratio, r)
        if fz - self.base >= self.need:
            if self.since is None:
                self.since = t
            if t - self.since >= self.hold:
                return "release"
        else:
            self.since = None
        if not self.timed_out and t - self.t0 >= self.timeout:
            self.timed_out = True
            return "timeout"
        return "wait"


class FakeForce:
    """가상 로봇용 가짜 Fz (N). 기준 = -통 무게 (아래로). 사람 흉내를 넣으면 받친 비율이 바뀜.
    lift: 0.8 초에 걸쳐 0.95 까지 받쳐 들고 유지 / tap: 0.15 초 동안 0.8 튀고 원래대로 / part: 0.3 만 받침 /
    push: 0.5 초 동안 아래로 0.5 누름 / reset: 다시 0"""
    KEYS = {"l": "lift", "t": "tap", "p": "part", "d": "push", "r": "reset"}

    def __init__(self, load_n, noise=0.02, seed=None):
        self.load, self.noise = load_n, noise
        self.rand = random.Random(seed)
        self.level, self.ev = 0.0, None       # 유지되는 받침 비율, (시작 시각, 종류, 시작 때 비율)
        self.lock = threading.Lock()

    def put(self, kind, t):
        with self.lock:
            self.level = self._support(t)
            self.ev = (t, kind, self.level)
            if kind == "part":
                self.level = 0.3
            elif kind == "reset":
                self.level = 0.0

    def _support(self, t):
        if self.ev is None:
            return self.level
        t0, kind, start = self.ev
        dt = t - t0
        if kind == "lift":
            top = 1.8 if os.environ.get("LABPER_VIRTUAL_DEMO") == "1" else 0.95      # 12-17 GIF 시연: 놓는 기준(170 %)을 넘게 들어 올림. 환경변수 없으면 그대로
            return start + (top - start) * min(1.0, dt / 0.8)
        if kind == "tap":
            return start + (0.8 if dt < 0.15 else 0.0)
        if kind == "push":
            return start - (0.5 if dt < 0.5 else 0.0)
        return self.level

    def read(self, t):
        with self.lock:
            s = self._support(t)
        return -self.load + s * self.load + self.rand.gauss(0.0, self.noise * self.load)


AUTO_PLAN = [(2.0, "tap"), (4.0, "part"), (6.5, "reset"), (8.0, "push"), (10.0, "lift")]   # fake=auto: (기다린 초, 흉내)


def options(argv):
    P = dict(DEFAULTS)
    flags = set()
    for a in argv:
        if "=" in a:
            k, v = a.split("=", 1)
            if k == "fake":
                P["fake"] = v
            elif k in P:
                P[k] = type(DEFAULTS[k])(float(v)) if isinstance(DEFAULTS[k], (int, float)) else v
            else:
                raise ValueError(f"모르는 옵션: {k}")
        else:
            flags.add(a)
    P.setdefault("fake", "key")
    if not (0.1 <= P["drop"] <= 1.0 and 0.0 <= P["hold"] <= 3.0 and 0.0 <= P["back"] <= 120.0
            and 150.0 <= P["z"] <= 520.0 and 150.0 <= P["x"] <= 450.0 and -650.0 <= P["y"] <= -200.0 and 50.0 <= P["load_g"] <= 2000.0 and P["fake"] in ("key", "auto")):
        raise ValueError("drop 0.1~1, hold 0~3, back 0~120, z 150~520, x 150~450, y -650~-200, load_g 50~2000, fake=key|auto")
    return P, flags


def run(node, log, P, held=False, from_high=False, pick=False):
    """from_high: 섞기가 끝난 자리(통 위 Z 520)에 이미 있음 (full_test 에서 이어 부를 때). 아니면 시작좌표에서 출발
    pick: 섞는 통 자리에 놓인 통을 잡는 것부터 함 (from_high 와 같이 쓰지 않음)"""
    import os
    import DSR_ROBOT2 as dr
    from DR_common2 import posj, posx
    import rclpy
    from labper import collision, link, run_signal
    from labper.pour_move import (A_J, ACC_J, FAST, JOINT_LIMIT, JOINT_TOL, JUMP_LIMIT, OPEN_FORCE, PATH_DEG, PATH_MM,
                                  POS_TOL, RELEASE_GAP, ROT_TOL, SIM_JOINT_TOL, SIM_POS_TOL, SLOW, START_J, STEP_JUMP,
                                  TCP, TCP_SIM, TCP_SIM_POS, TOOL, VEL_J, WRIST_MIN, Gripper, pos_gap,
                                  rot_gap, rot_zyz, dsr_set_mode, dsr_set_tcp, dsr_set_tool, at, GRIP_FORCE,
                                  LIFT, OPEN_WIDTH, SIM_MISSING, A_X, B_X, C_X)
    from labper.shake_move import BODY_X, BOTTLE_R, CLEAR, HIGH_Z, START_UP_Z, bottle_gap, gripper_points
    # 사람 옆에서 움직이므로 full_fast 가 속도를 올려도 여기서는 원래 속도까지만
    VEL_J, ACC_J, FAST, SLOW = min(VEL_J, 30), min(ACC_J, 30), min(FAST, 120), min(SLOW, 50)
    if pick and (held or from_high):
        raise ValueError("pick 은 held·from_high 와 같이 쓰지 않음")
    link.guard(node, dr)

    for c in (dr._ros2_get_robot_state, dr._ros2_get_robot_system, dr._ros2_movej, dr._ros2_movel, dr._ros2_fkin,
              dr._ros2_ikin, dr._ros2_get_solution_space, dr._ros2_check_motion, dr._ros2_get_current_posj,
              dr._ros2_get_current_posx):
        while not c.wait_for_service(timeout_sec=2.0):
            print(f"기다리는 중: {c.srv_name}", flush=True)
    for _ in range(15):
        if dr.get_robot_state() == 1:
            break
        time.sleep(0.2)
    else:
        raise RuntimeError("로봇이 대기 상태가 아님: 펜던트 확인")
    real = dr.get_robot_system() == 0
    mode = "실제" if real else "가상"
    print(f"로봇: {mode}", flush=True)

    rg, held_w = Gripper(), [SIM_W]
    if real and not pick:
        if not held:
            raise RuntimeError("실제 로봇은 pick (통 자리에서 잡기) 이나 held (이미 잡고 있음) 옵션이 있어야 시작함. 가상 확인부터 할 것")
        w, st = rg.width(), rg.status()
        if not (st & Gripper.GRIPPED and HELD_W[0] <= w <= HELD_W[1]):
            raise RuntimeError(f"통을 잡고 있지 않음 (폭 {w:.1f} mm, 잡음 표시 {bool(st & Gripper.GRIPPED)})")
        held_w[0] = w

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
    if dsr_set_tool(node, TOOL) != 0 or dsr_set_tcp(node, tcp) != 0 or dsr_set_mode(node, 1) != 0:
        raise RuntimeError("툴/TCP/자동 모드 설정 실패")

    sim_grip = None
    if not real:
        from onrobot_rg_msgs.srv import SetCommand
        sim_grip = node.create_client(SetCommand, "/onrobot/sendCommand")
        if not sim_grip.wait_for_service(timeout_sec=3.0):
            print("   (가상 그리퍼 /onrobot/sendCommand 가 없어 그리퍼는 그림에서 안 움직임)", flush=True)
            sim_grip = None

    def sim_width(w):
        if sim_grip is None:
            return
        from onrobot_rg_msgs.srv import SetCommand
        rad = SIM_OPEN_RAD + (SIM_CLOSED_RAD - SIM_OPEN_RAD) * (110.0 - max(0.0, min(110.0, w))) / 110.0
        fut = sim_grip.call_async(SetCommand.Request(command=f"{rad:.4f}"))
        rclpy.spin_until_future_complete(node, fut, timeout_sec=5.0)

    # --- 자세와 경로 검사 (shake_move 와 같은 기준) ---
    limit = JOINT_LIMIT[:2] + [132.0] + JOINT_LIMIT[3:]
    sol = int(dr.get_solution_space(posj(A_J)))

    def solve(target, ref_j, name, jump_limit=JUMP_LIMIT, space=None):
        q = [float(v) for v in dr.ikin(posx(target), sol if space is None else space, dr.DR_BASE)]
        q = [v + 360.0 * round((p - v) / 360.0) for v, p in zip(q, ref_j)]
        back = dr.fkin(posj(q), dr.DR_BASE)
        if pos_gap(back, target) > POS_TOL or rot_gap(back, target) > ROT_TOL:
            raise RuntimeError(f"{name} 에 도달할 수 없음: {[round(v, 1) for v in target]}")
        for k, (v, lim) in enumerate(zip(q, limit), 1):
            if abs(v) > lim:
                raise RuntimeError(f"{name} 에 도달할 수 없음: J{k} {v:.1f}° 가 한계 ±{lim:g}° 를 넘음")
        if abs(q[4]) < WRIST_MIN:
            raise RuntimeError(f"{name} 이 손목 특이점 근처: J5 {q[4]:.1f}°")
        if max(abs(v - p) for v, p in zip(q, ref_j)) > jump_limit:
            raise RuntimeError(f"{name} 에서 팔 모양이 바뀜")
        return q

    def path(p0, p1, ref_j, name, space=None):
        n = max(2, math.ceil(pos_gap(p0, p1) / PATH_MM), math.ceil(rot_gap(p0, p1) / PATH_DEG))
        q = ref_j
        for i in range(n + 1):
            t = i / n
            q = solve([a + (b - a) * t for a, b in zip(p0, p1)], q, f"{name} ({t * 100:.0f}% 지점)",
                      STEP_JUMP if i else JUMP_LIMIT, space)
        return q

    start_x = [float(v) for v in dr.fkin(posj(START_J), dr.DR_BASE)]
    start_up = start_x[:2] + [START_UP_Z] + start_x[3:]
    high = BODY_X[:2] + [HIGH_Z] + BODY_X[3:]
    up = at(BODY_X, 0, 0, LIFT)                                     # 통 위 LIFT (shake_move 와 같음)
    hand = [P["x"], P["y"], P["z"], BODY_X[3] + P["yaw"]] + BODY_X[4:]      # 사람 쪽으로 팔을 뻗고 그리퍼도 사람 쪽을 봄 (12-16 사용자)
    k_near = max(0.0, 1.0 - NEAR / pos_gap(high, hand))
    near = [a + (b - a) * k_near for a, b in zip(high, hand)]               # 같은 직선 위, 마지막 NEAR 앞
    zaxis = [row[2] for row in rot_zyz(*hand[3:6])]                 # 그리퍼가 통 쪽을 보는 방향 (툴 Z)
    retreat = [hand[k] - P["back"] * zaxis[k] for k in range(3)] + hand[3:]
    retreat_up = retreat[:2] + [HIGH_Z] + retreat[3:]
    if from_high:                                                   # 검사한 길은 통 위 높은 곳에서 시작함: 정말 거기 있는지 봄
        now = [float(v) for v in dr.get_current_posx(dr.DR_BASE)[0]]
        if pos_gap(now, high) > 10.0 or rot_gap(now, high) > 2.0:
            raise RuntimeError(f"섞기 끝 자리(통 위 Z {HIGH_Z:g})가 아님: {[round(v, 1) for v in now]}")

    print("경로 검사 중...", flush=True)
    start_up_j = path(start_x, start_up, START_J, "시작좌표 -> 위로", int(dr.get_solution_space(posj(START_J))))
    body_j = solve(BODY_X, A_J, "통 자리")
    high_j = path(BODY_X, high, body_j, "통 자리 -> 높은 곳")
    hand_j = path(high, hand, high_j, "높은 곳 -> 건네는 자리")
    back_j = path(hand, retreat, hand_j, f"놓은 뒤 뒤로 {P['back']:g} mm")
    retreat_up_j = path(retreat, retreat_up, back_j, "물러난 뒤 위로")

    # 컵 A·B·C 와 떨어지는 거리 (섞는 통은 잡으러 가거나 들고 있는 것이라 뺌)
    cups = [("A", A_X[:2]), ("B", B_X[:2]), ("C", C_X[:2])]

    def line_poses(p0, p1, n=12):
        return [[a + (b - a) * i / n for a, b in zip(p0, p1)] for i in range(n + 1)]

    def joint_poses(q0, q1, n=24):
        return [[float(v) for v in dr.fkin(posj([a + (b - a) * i / n for a, b in zip(q0, q1)]), dr.DR_BASE)]
                for i in range(n + 1)]

    def check_clear(poses, width, name):
        best = (1e9, "")
        for x in poses:
            r = rot_zyz(*x[3:6])
            pts = [[x[k] + sum(r[k][m] * q[m] for m in range(3)) for k in range(3)] for q in gripper_points(width)]
            for who, xy in cups:
                d = min(bottle_gap(q, xy) for q in pts)
                best = min(best, (d, who))
        if best[0] < CLEAR:
            raise RuntimeError(f"{name}: 그리퍼가 {best[1]} 컵과 {best[0]:.0f} mm 까지 가까워짐 (기준 {CLEAR:g} mm)")
        return best

    w_go = 2 * BOTTLE_R if held else OPEN_WIDTH            # 시작좌표 -> 통 위 높은 곳: held 면 이미 들고 감
    w_back = min(110.0, 2 * BOTTLE_R + RELEASE_GAP)        # 놓은 뒤 (빈손, 벌린 폭)
    gaps = []
    if not from_high:
        gaps += [check_clear(line_poses(start_x, start_up), w_go, "시작좌표 -> 위로"),
                 check_clear(joint_poses(start_up_j, high_j), w_go, "시작좌표 위 -> 통 위 높은 곳")]
    if pick:
        gaps += [check_clear(line_poses(high, up) + line_poses(up, BODY_X), OPEN_WIDTH, "통 위 -> 잡는 곳"),
                 check_clear(line_poses(BODY_X, high), 2 * BOTTLE_R, "통 들기")]
    gaps += [check_clear(line_poses(high, hand, 24), 2 * BOTTLE_R, "통 들고 건네는 자리로"),
             check_clear(line_poses(hand, retreat) + line_poses(retreat, retreat_up), w_back, "놓고 물러나기"),
             check_clear(joint_poses(retreat_up_j, start_up_j) + line_poses(start_up, start_x), OPEN_WIDTH, "시작좌표로 돌아가기")]
    d, who = min(gaps)
    print(f"   경로 문제없음. 전달 자세 관절 {[round(v, 1) for v in hand_j]}, 컵과 가장 가까울 때 {d:.0f} mm ({who})",
          flush=True)

    # --- 움직이기 (충돌로 멈추면 collision 이 복구한 뒤 같은 목표로 다시) ---
    ptol, jtol = (POS_TOL, JOINT_TOL) if real else (SIM_POS_TOL, SIM_JOINT_TOL)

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
            return False
        if dr.get_robot_state() != 1:
            raise RuntimeError(f"{what} 중 로봇이 멈춤: 펜던트 알람 확인")
        return True

    def move(send, gap, tol, what):
        for attempt in range(3):
            collision.check(node, dr, what)
            if send() != 0:
                raise RuntimeError(f"{what} 실패")
            while not finish(what):
                if send() != 0:
                    raise RuntimeError(f"{what} 실패")
            t0 = time.monotonic()
            while gap() > tol:
                if dr.check_motion() != 0:
                    t0 = time.monotonic()
                elif time.monotonic() - t0 > 3.0:
                    break
                time.sleep(0.1)
            else:
                return
            if attempt == 2:
                raise RuntimeError(f"{what}: 목표에 도착하지 못함 (차이 {gap():.1f})")
            print(f"   !! 목표 {gap():.1f} 앞에서 멈춤 -> 같은 목표로 다시 보냄", flush=True)

    def joint(target):
        move(lambda: dr.amovej(posj(target), vel=VEL_J, acc=ACC_J),
             lambda: max(abs(a - b) for a, b in zip([float(v) for v in dr.get_current_posj()], target)), jtol, "관절 이동")

    def line(target, vel):
        def gap():
            now = dr.get_current_posx(dr.DR_BASE)[0]
            return max(pos_gap(now, target), rot_gap(now, target) * ptol / ROT_TOL)
        move(lambda: dr.amovel(posx(target), vel=vel, acc=vel, ref=dr.DR_BASE), gap, ptol, "직선 이동")

    def step(name, action):
        run_signal.phase(f"handover {name}")
        log.phase(name) if hasattr(log, "phase") else None
        print(f"-> {name}", flush=True)
        action()

    out = {"mode": mode, "result": "", "base_fz": None, "wait_s": None, "max_ratio": None, "release_w": None,
           "grip_w": None}

    def open_first():
        if real:
            if rg.move(OPEN_WIDTH, OPEN_FORCE) and rg.width() < OPEN_WIDTH - 20:
                raise RuntimeError("그리퍼가 벌어지다(오므라들다) 무언가에 닿음")
            print(f"   폭 {rg.width():.1f} mm", flush=True)
        else:
            sim_width(OPEN_WIDTH)
            print(f"   (가상) 그리퍼를 {OPEN_WIDTH:g} mm 로 벌림", flush=True)

    def grip():
        if real:
            rg.move(0.0, GRIP_FORCE)
            w, ok = rg.width(), bool(rg.status() & Gripper.GRIPPED)
        else:
            missing = "통" in [s.strip() for s in os.environ.get(SIM_MISSING, "").split(",")]
            w, ok = (0.0, False) if missing else (SIM_W, True)
            sim_width(w)
        out["grip_w"] = w
        if not (ok and HELD_W[0] <= w <= HELD_W[1]):
            if real:
                rg.move(OPEN_WIDTH, OPEN_FORCE)
            else:
                sim_width(OPEN_WIDTH)
            raise RuntimeError(f"통을 잡지 못함 (폭 {w:.1f} mm, 정상 {HELD_W[0]:g}~{HELD_W[1]:g}): 그리퍼를 벌림. "
                               "통이 섞는 통 자리에 있는지 확인" + ("" if real else " (가상: RD2_SIM_MISSING 흉내)"))
        held_w[0] = w
        print(f"   잡음: 폭 {w:.1f} mm" + ("" if real else " (가상)"), flush=True)

    def still_held():
        if real and not rg.status() & Gripper.GRIPPED:
            raise RuntimeError("들고 가던 통을 놓침")

    def carry(target, vel):
        line(target, vel)
        still_held()

    if not real and not pick:
        sim_width(SIM_W)
        print(f"   (가상: 통을 잡았다고 보고 그리퍼를 {SIM_W:g} mm 로 그림)", flush=True)
    if pick:
        step(f"그리퍼 {OPEN_WIDTH:g} mm 로 벌리기", open_first)
    if not from_high:
        step("시작좌표", lambda: joint(START_J))
        step(f"똑바로 위 Z {START_UP_Z:g}", lambda: line(start_up, FAST))
        step(f"관절 이동: 통 위 높은 곳 Z {HIGH_Z:g}", lambda: joint(high_j))
    if pick:
        step(f"똑바로 통 위 {LIFT:g} mm 까지 내려가기", lambda: line(up, FAST))
        step(f"똑바로 {LIFT:g} mm 내려가기 (섞는 통 자리)", lambda: line(BODY_X, SLOW))
        step("통 잡기", grip)
        step(f"똑바로 {LIFT:g} mm 들기", lambda: carry(up, SLOW))
        step(f"똑바로 통 위 높은 곳 Z {HIGH_Z:g} 까지 들기", lambda: carry(high, FAST))
    step("사람 쪽으로 팔을 뻗어 내밀기", lambda: carry(near, [FAST, 30]))
    step(f"마지막 {NEAR:g} mm 는 천천히 내밀기", lambda: carry(hand, [SLOW, 15]))

    # --- 기다리며 판단 ---
    run_signal.phase("handover 힘 재는 중: 아직 잡지 마세요")   # 웹 화면에 보임
    load_n = P["load_g"] / 1000.0 * G
    fake = None if real else FakeForce(load_n)
    t_start = time.monotonic()

    def read_fz():
        if fake is not None:
            return fake.read(time.monotonic() - t_start)
        try:
            f = dr.get_tool_force(dr.DR_BASE)
            return float(f[2]) if isinstance(f, (list, tuple)) and len(f) >= 3 else None
        except Exception:
            return None

    time.sleep(P["settle"])
    print("   힘이 가라앉기를 기다리는 중: 아직 통을 잡지 마세요", flush=True)

    def window():
        vals = []
        for _ in range(int(P["base_n"])):
            v = read_fz()
            if v is not None:
                vals.append(v)
            time.sleep(P["dt"])
        return vals
    base = steady_base(window)
    if base is None:
        raise RuntimeError("힘 값이 가라앉지 않아 건네지 않음: 통은 잡은 채 그대로 둠. 통에 손을 대고 있지 않았는지 확인")
    out["base_fz"] = base
    print(f"   기준 Fz {base:.2f} N (통 무게 기준 {P['load_g']:g} g = {load_n:.2f} N). "
          f"받친 힘이 {P['drop'] * 100:.0f} % 이상 {P['hold']:g} 초 이어지면 놓음", flush=True)
    print("   >> 이제 통을 잡고 위로 들어 올리세요", flush=True)
    run_signal.phase("handover 이제 통을 잡고 위로 들어 올리세요")

    if fake is not None and P["fake"] == "key":
        print("   [가상] 사람 흉내: l Enter = 잡고 들어 올림, t = 툭 침, p = 살짝 받침(30 %), d = 위에서 누름, r = 원래대로", flush=True)

        def keys():
            for line_in in sys.stdin:
                k = line_in.strip()[:1].lower()
                if k in FakeForce.KEYS:
                    fake.put(FakeForce.KEYS[k], time.monotonic() - t_start)
                    print(f"   [가상] {FakeForce.KEYS[k]}", flush=True)
        threading.Thread(target=keys, daemon=True).start()
    plan = list(AUTO_PLAN) if (fake is not None and P["fake"] == "auto") else []

    t0 = time.monotonic()
    judge = ReleaseJudge(base, load_n, P["drop"], P["hold"], P["timeout"], 0.0)
    last_print = -1.0
    while True:
        t = time.monotonic() - t0
        while plan and t >= plan[0][0]:
            kind = plan.pop(0)[1]
            fake.put(kind, time.monotonic() - t_start)
            print(f"   [가상 자동] {kind} ({t:.1f} 초)", flush=True)
        fz = read_fz()
        if fz is not None:
            res = judge.update(t, fz)
            if t - last_print >= 1.0:
                last_print = t
                print(f"   {t:5.1f} 초  Fz {fz:6.2f} N  받친 힘 {judge.ratio(fz) * 100:5.0f} %", flush=True)
            if res == "release":
                print(f"   사람이 받쳐 듦 ({judge.ratio(fz) * 100:.0f} %, {P['hold']:g} 초 이상) -> 놓음 ({t:.1f} 초 기다림)", flush=True)
                break
            if res == "timeout":
                print(f"   !! {P['timeout']:g} 초 동안 가져가지 않음: 계속 들고 기다림 (Ctrl+C 로 끝냄)", flush=True)
                run_signal.phase("handover 기다림 (시간 초과)")
        time.sleep(P["dt"])
    out["wait_s"], out["max_ratio"] = t, judge.max_ratio

    # --- 놓고 물러나기 ---
    def release():
        if real:
            rg.move(min(110.0, held_w[0] + RELEASE_GAP), OPEN_FORCE)
            out["release_w"] = rg.width()
            print(f"   놓음: 폭 {out['release_w']:.1f} mm", flush=True)
        else:
            sim_width(min(110.0, held_w[0] + RELEASE_GAP))
            out["release_w"] = min(110.0, held_w[0] + RELEASE_GAP)
            print(f"   (가상) 그리퍼를 {out['release_w']:.1f} mm 로 벌림", flush=True)
    step("그리퍼 놓기", release)
    step(f"그리퍼 뒤쪽으로 {P['back']:g} mm 물러나기", lambda: line(retreat, SLOW))
    step(f"똑바로 Z {HIGH_Z:g} 까지 올라가기", lambda: line(retreat_up, FAST))
    step(f"시작좌표 위 Z {START_UP_Z:g}", lambda: joint(start_up_j))
    step("똑바로 내려와 시작좌표로", lambda: line(start_x, FAST))
    out["result"] = "완료"
    return out


def write_run(out, P, start, result, error):
    """logs/handover_runs.csv 에 한 줄"""
    import datetime
    from labper.pour_move import append_csv, r2
    append_csv("handover_runs.csv", {
        "날짜": datetime.datetime.now().strftime("%Y-%m-%d %H:%M:%S"), "로봇": out.get("mode", ""),
        "결과": result, "오류/중단 내용": error, "가짜 힘": "" if out.get("mode") == "실제" else P["fake"],
        "시작": start,
        "전달 높이 z": P["z"], "그리퍼 방향 yaw": P["yaw"], "통 무게 기준(g)": P["load_g"],
        "놓는 기준 drop": P["drop"], "유지 hold(s)": P["hold"], "기준 Fz(N)": r2(out.get("base_fz")),
        "기다린 시간(s)": r2(out.get("wait_s")), "최대 받친 비율": r2(out.get("max_ratio")),
        "잡은 폭(mm)": r2(out.get("grip_w")), "놓은 폭(mm)": r2(out.get("release_w"))})


def main():
    import rclpy
    from rclpy.signals import SignalHandlerOptions
    import DR_init
    from labper.pour_move import ROBOT_ID, stop_robot
    from labper.run_log import Log

    P, flags = options(sys.argv[1:])
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    node = rclpy.create_node("handover", namespace=ROBOT_ID)
    DR_init.__dsr__node = node
    log = Log("handover")
    out, result, error, code = {}, "오류", "", 1
    try:
        out = run(node, log, P, held="held" in flags, pick="pick" in flags)
        result, code = "완료", 0
    except (KeyboardInterrupt, EOFError):
        print("\n중단", flush=True)
        result, error = "중단", "Ctrl+C"
        stop_robot(node)
    except Exception as e:
        print(f"\n오류로 멈춤: {e}", flush=True)
        log.error(e)
        error = str(e)
        stop_robot(node)
    finally:
        write_run(out, P, "pick" if "pick" in flags else ("held" if "held" in flags else ""), result, error)
        log.close(result)
        rclpy.shutdown()
    sys.exit(code)


if __name__ == "__main__":
    main()
