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
#   shake_move 의 그리퍼 모형으로 모든 길을 봄 (C 는 full_process 가 shake_move.BOTTLES 에 더하는 자리와 같음).
#   뚜껑 놓는 자리 (2,3) 은 이 길의 Z 520 아래. 섞기가 끝날 때는 뚜껑이 이미 닫혀 있어 비어 있음.
#   공정에 붙일 곳은 full_process: 섞기 끝(to_home=False, 통 위 Z 520) 에서 from_high 로 부름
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
#   옵션: x=568 y=-255 z=450 yaw=-50 (건네는 자리·방향, y 는 책상 안 -259 이상) speed=100 (사람 쪽 말고 이동 속도 %)
#         open_wait=1 (놓기로 판단한 뒤 벌리기까지 초) grip_n=25 (건넬 때 쥐는 힘 N) drop=0.5 hold=0.4 timeout=30 back=100 load_g=300 (통 무게 g, 판단 기준)
#   receive (12-17 사용자): 놓은 뒤 물러나지 않고 그 자리에서 빈 통을 다시 받아 (1,3) 받침에 넣고 시작좌표로 (handback.py)
#         ros2 run labper handover pick receive fake=auto        가상: 넛지도 정해진 순서로 흉내
#   take (12-17 16:38 사용자): 빈 통 받고 꽂는 부분만 시험. 이미 받는 자세면 거기서 바로, 아니면 시작좌표를 거쳐 가서 받기부터 (건네기 없음).
#         책상 자리 (floor_x, floor_y) 를 비워 둘 것: 통을 거기 두고 끝 (12-17 17:07 사용자). put=holder 면 예전처럼 (1,3) 받침에 넣음
#         ros2 run labper handover take speed=50                 실제 (시작 전에 Enter 로 확인)
#         ros2 run labper handover take fake=auto                가상
#         ros2 run labper handover pick receive nudge=key         넛지 대신 Enter 로 잡기 (처음 시험용)
#         가상 키보드(fake=key): 넛지 흉내 (옆으로) n Enter = 툭 밀기, b = 짧게 튐, w = 계속 기댐, f = 원래대로
#         넛지 (12-17 사용자): 통은 손가락 사이에 넣기만 하고 안쪽으로 밀지 않음, 옆(가로)으로 밂. 안쪽 힘·위아래 힘은 안 셈
#         받기 옵션: nudge=tap|push|key nudge_dir=side|xy|all nudge_n=6 nudge_hold=0.3 nudge_max=1.5 take_s=2 open_w=100 grip_tries=3 let_go=3
#                    approach=10 down_v=8 stop_n=8 soft=1 seat_n=15 in_min=20 retry=1 rehand=2 shift_x=0 put=table regrip=0 floor_x=664.67 floor_y=-221.91 (뜻은 handback.py 맨 위)
#   fetch (12-17 사용자, full_process 가 씀): 놓고 물러난 뒤 고정 자리 (696, -241.8) 의 2 cm 받침 위에 선 빈 통을 TCP Z 123, 자세 (179, -89, -88) 로 잡아
#         (1,3) 받침에 넣음 (handback.fetch). 넣기는 receive 의 put=holder 와 같음 (힘·순응제어·못 넣으면 다시)
#         ros2 run labper handover pick fetch fake=auto          가상
#         ros2 run labper handover fetch                         건네기 없이 빈 통 집어 넣기만 (시작좌표에서 빈손으로 출발, 끝나면 시작좌표)
#         옵션: pick_x=696 pick_y=-241.8 pick_z=123 stand=20 (통이 선 받침 높이 mm) in_x=562.55 in_y=-228.62 (넣는 받침 TCP xy)
# [중단] Ctrl+C : 그 자리에서 멈추고 종료 (잡은 통은 놓지 않음)
# [기록] 화면 run_logs/, 한 번에 한 줄 logs/handover_runs.csv
# ============================================================
import os
import math
import random
import sys
import threading
import time
from types import SimpleNamespace

from labper import settings
from labper.robot_common import trim_mean

G = 9.80665
DEFAULTS = {"x": settings.HAND.X, "y": settings.HAND.Y, "z": settings.HAND.Z, "yaw": settings.HAND.YAW, "drop": 0.5, "hold": 0.4, "timeout": 30.0, "dt": 0.1,
            "settle": 0.4, "base_n": 3, "back": 100.0, "load_g": 300.0, "speed": 100.0,
            "open_wait": 1.0, "grip_n": settings.HAND.GRIP_N}
# 12-17 사용자:
#   open_wait 1.0: 놓기로 판단한 뒤(받쳐 든 힘이 hold 0.4 초 이어짐, 판단은 원래대로) 1 초 더 쥐고 있다가 벌림
#                  (바로 벌리니 사람이 힘으로 빼는 느낌. 11:58 에 hold 를 1.0 으로 늘렸던 것은 되돌림)
#   grip_n 25: 건넬 통을 쥐는 힘 (N, 원래 GRIP_FORCE 20, 12-17 에 30 으로 올렸다가 12-18 사용자: 25 로 맞춤). 위로 들면 통이 손가락 사이로 미끄러져 힘이 안 걸리는 것 같음 (사용자).
#              pick 은 이 힘으로 잡고, 이미 쥐고 있으면(held·섞기에서 이어서) 내밀기 전에 이 힘으로 다시 쥠. RG2 최대 40
#   y -550 -> -255: 건넬 때 책상 밖으로 나가지 않게. 그리퍼 방향(yaw)과 내미는 속도는 그대로
#   x 268 -> 568: (268, -255) 는 손목이 로봇 중심에서 169 mm 라 팔꿈치가 다 접힘 (실제 로봇 11:37 경로 검사: 통 위 -> 건네는 자리
#                 50 % 지점 J3 133.5° > 132°). (568, -255) 는 손목 451 mm, 가는 길 내내 412 mm 이상 (실제로 된 자세 337·413 mm)
#   speed: 건네기(사람 쪽 이동) 말고는 full_process speed=100 과 같은 속도 (빈손 관절 90°/s, 직선 1000 mm/s,
#          통 든 이동 1000, 자리 가까이 200, 들기 120). 1~100 = 원래 속도와 그 값 사이
DESK_Y = -304.0                 # 책상 -Y 쪽 끝 (wipe_move 칸 (·,3) y -229 에서 칸 반 75 mm. 펜던트로 잰 값 아님, 확인 안 됨)
DESK_REACH = 45.0               # 통(한 변 63.3 사각)이 TCP 에서 가로로 가장 멀리 나가는 거리 (대각선 반)
FULL_J, FULL_A, FULL_LINE, FULL_NEAR, FULL_LIFT = settings.FAST.JOINT_V, settings.FAST.JOINT_A, settings.FAST.LINE, settings.FAST.NEAR, settings.FAST.LIFT   # full_fast 값과 같음
HANG = 190.0      # 받은 빈 통(높이 200)이 TCP 아래로 매달릴 수 있는 길이: 맨 위를 쥐었을 때 (경로 검사에서 컵과 뗌)
BASE_LAG = 0.8    # 내려갈 때 힘을 이 초만큼 전 값과 비교 (12-17 위에서 놓은 문제)
SEAT_STIFF = settings.HAND.SEAT_STIFF
#   Z 는 단단히 (3000 = 최대). 무르면 닿은 힘이 천천히 올라 BASE_LAG 초 전과의 비교로 못 느낌 (1000 이면 0.8 초에 6.4 N)
AT_HAND = 3.0            # take: 관절이 모두 이 안(deg)이면 이미 받는 자세로 봄
PUSH_MAX = 40.0          # 내려가기 시작할 때보다 이만큼(N) 넘게 걸리면 멈춤 (조금씩 커지는 힘은 BASE_LAG 초 전과의 비교로 못 느낌. 12-17 16:51 38.6 N 까지 감)
SOFT_DRIFT = 5.0         # 순응제어를 켰을 때 이만큼(mm) 넘게 밀리면 내려가지 않고 멈춤
RECV_J3 = 136.0   # 받침에 넣는 길만 J3 검사 한계 (12-17 사용자 받침 자리 펜던트 자세 J3 132.13°, 앉는 높이는 더 굽음)
NEAR_UP = settings.HAND.NEAR_UP
BODY_ROT = tuple(settings.POUR.A_X[3:])   # 섞는 통을 잡는 자세 (shake_move.BODY_X 의 A, B, C = pour_move.A_X). 건네는 자세는 A 에 yaw 를 더함
FLANGE = settings.TCP_SIM_POS[2]                 # TCP 에서 손목(플랜지)까지 (pour_move.TCP_SIM_POS 의 Z)
WRIST_R_MIN = 330.0             # 건네는 자세의 손목이 로봇 중심에서 이보다 가까우면 시작 안 함 (mm). 실제로 된 가장 가까운 것 337,
                                # 안 된 것 278 (J3 한계). 경로 중간은 출발 전 경로 검사가 봄


def wrist_r(x, y, yaw, rot=BODY_ROT, flange=FLANGE):
    """건네는 자세 (x, y, yaw) 에서 손목이 로봇 중심(바닥 Z 축)에서 떨어진 가로 거리 (mm). 그리퍼는 누운 채 툴 Z 가 가로"""
    a, b = math.radians(rot[0] + yaw), math.radians(rot[1])
    return math.hypot(x - flange * math.cos(a) * math.sin(b), y - flange * math.sin(a) * math.sin(b))
NEAR = settings.HAND.NEAR
HELD_W = (40.0, 90.0)           # 실제 로봇 held: 이 폭 사이로 잡혀 있어야 통을 든 것으로 봄 (통 지름 63.3)
SIM_W = 63.3                    # 가상 그리퍼: 통을 잡은 폭으로 그림
SIM_OPEN_RAD, SIM_CLOSED_RAD = -0.558505, 0.785398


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


ENTER, KEYS_ON = threading.Event(), threading.Event()   # 가상 키보드 흉내가 stdin 을 읽는 중이면 빈 줄(Enter)을 ENTER 로 알림

AUTO_PLAN = [(2.0, "tap"), (4.0, "part"), (6.5, "reset"), (8.0, "push"), (10.0, "lift")]   # fake=auto: (기다린 초, 흉내)


def options(argv):
    from labper import handback
    base = dict(DEFAULTS, **handback.DEFAULTS)           # 받기(receive) 옵션도 같이 받음
    P = dict(base)
    flags = set()
    for a in argv:
        if "=" in a:
            k, v = a.split("=", 1)
            if k == "fake":
                P["fake"] = v
            elif k in P:
                P[k] = type(base[k])(float(v)) if isinstance(base[k], (int, float)) else v
            else:
                raise ValueError(f"모르는 옵션: {k}")
        else:
            flags.add(a)
    P.setdefault("fake", "key")
    if not (0.1 <= P["drop"] <= 1.0 and 0.0 <= P["hold"] <= 3.0 and 0.0 <= P["back"] <= 120.0
            and 150.0 <= P["z"] <= 520.0 and 150.0 <= P["x"] <= 650.0 and DESK_Y + DESK_REACH <= P["y"] <= -150.0
            and 50.0 <= P["load_g"] <= 2000.0 and P["fake"] in ("key", "auto") and 1.0 <= P["speed"] <= 100.0
            and 0.0 <= P["open_wait"] <= 5.0 and 10.0 <= P["grip_n"] <= 40.0):
        raise ValueError(f"drop 0.1~1, hold 0~3, back 0~120, z 150~520, x 150~650, y {DESK_Y + DESK_REACH:g}~-150 (책상 안), "
                         "load_g 50~2000, fake=key|auto, speed 1~100, open_wait 0~5, grip_n 10~40")
    r = wrist_r(P["x"], P["y"], P["yaw"])
    if r < WRIST_R_MIN:
        raise ValueError(f"건네는 자리 ({P['x']:g}, {P['y']:g}, yaw {P['yaw']:g}) 는 손목이 로봇 중심에서 {r:.0f} mm 라 "
                         f"팔이 다 접힘 ({WRIST_R_MIN:g} mm 이상이어야 함): x 를 크게 (예 x=568)")
    handback.check_options(P)
    unknown = flags - {"pick", "held", "receive", "take", "fetch"}
    if unknown:
        raise ValueError(f"모르는 말: {', '.join(sorted(unknown))} (pick, held, receive, take, fetch 중에서)")
    if "fetch" in flags and flags & {"receive", "take"}:
        raise ValueError("fetch (고정 자리의 빈 통 집기) 는 receive·take 와 같이 쓰지 않음")
    if "take" in flags and flags & {"pick", "held"}:
        raise ValueError("take (빈손으로 받기부터) 는 pick·held 와 같이 쓰지 않음")
    return P, flags


FETCH_TOP, FETCH_CLEAR = (580.0, 600.0), 40.0   # 빈 통을 넣은 뒤 시작좌표로 바로 가기: 올라갈 높이 후보 (TCP Z mm), 놓은 통·컵과 띄울 거리 (mm)


def check_hold(c):
    """시작해도 되는지 봄 (로봇이 준비됐는지, 그리퍼가 통을 잡고 있는지)"""
    from labper.pour_move import Gripper
    from labper.robot_common import set_tool_tcp, wait_ready
    node, held, pick, empty, dr, only = c.node, c.held, c.pick, c.empty, c.dr, c.only

    real = wait_ready(dr, ("get_robot_state", "get_robot_system", "movej", "movel", "fkin", "ikin", "get_solution_space",
                           "check_motion", "get_current_posj", "get_current_posx", "task_compliance_ctrl",
                           "release_compliance_ctrl"))
    mode = "실제" if real else "가상"
    print(f"로봇: {mode}", flush=True)

    rg, held_w = Gripper(), [SIM_W]
    if real and empty and rg.status() & Gripper.GRIPPED:
        raise RuntimeError("그리퍼가 무언가를 잡고 있음: 손으로 받치고 key_move 로 그리퍼를 연 뒤 다시 실행")
    if real and only and rg.status() & Gripper.GRIPPED:
        raise RuntimeError("그리퍼가 무언가를 잡고 있음: 손으로 받치고 key_move 로 그리퍼를 연 뒤 다시 실행")
    if real and not pick and not empty and not only:
        if not held:
            raise RuntimeError("실제 로봇은 pick (통 자리에서 잡기) 이나 held (이미 잡고 있음) 옵션이 있어야 시작함. 가상 확인부터 할 것")
        w, st = rg.width(), rg.status()
        if not (st & Gripper.GRIPPED and HELD_W[0] <= w <= HELD_W[1]):
            raise RuntimeError(f"통을 잡고 있지 않음 (폭 {w:.1f} mm, 잡음 표시 {bool(st & Gripper.GRIPPED)})")
        held_w[0] = w

    set_tool_tcp(node, dr, real)

    c.real, c.mode, c.held_w, c.rg = real, mode, held_w, rg


def make_sim_grip(c):
    """가상 로봇의 그림 속 그리퍼"""
    import rclpy
    node, real = c.node, c.real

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

    c.sim_width = sim_width


def make_solver(c):
    """관절값 풀기와 직선 길 검사"""
    from DR_common2 import posj, posx
    from labper.pour_move import A_J, JOINT_LIMIT, JUMP_LIMIT, PATH_DEG, PATH_MM, POS_TOL, ROT_TOL, STEP_JUMP, WRIST_MIN, pos_gap, rot_gap
    dr = c.dr

    # --- 자세와 경로 검사 (shake_move 와 같은 기준) ---
    limit = JOINT_LIMIT[:2] + [132.0] + JOINT_LIMIT[3:]
    sol = int(dr.get_solution_space(posj(A_J)))

    def solve(target, ref_j, name, jump_limit=JUMP_LIMIT, space=None, lim=None):
        q = [float(v) for v in dr.ikin(posx(target), sol if space is None else space, dr.DR_BASE)]
        q = [v + 360.0 * round((p - v) / 360.0) for v, p in zip(q, ref_j)]
        back = dr.fkin(posj(q), dr.DR_BASE)
        if pos_gap(back, target) > POS_TOL or rot_gap(back, target) > ROT_TOL:
            raise RuntimeError(f"{name} 에 도달할 수 없음: {[round(v, 1) for v in target]}")
        for k, (v, m) in enumerate(zip(q, lim or limit), 1):
            if abs(v) > m:
                raise RuntimeError(f"{name} 에 도달할 수 없음: J{k} {v:.1f}° 가 한계 ±{m:g}° 를 넘음")
        if abs(q[4]) < WRIST_MIN:
            raise RuntimeError(f"{name} 이 손목 특이점 근처: J5 {q[4]:.1f}°")
        if max(abs(v - p) for v, p in zip(q, ref_j)) > jump_limit:
            raise RuntimeError(f"{name} 에서 팔 모양이 바뀜")
        return q

    def path(p0, p1, ref_j, name, space=None, lim=None):
        n = max(2, math.ceil(pos_gap(p0, p1) / PATH_MM), math.ceil(rot_gap(p0, p1) / PATH_DEG))
        q = ref_j
        for i in range(n + 1):
            t = i / n
            q = solve([a + (b - a) * t for a, b in zip(p0, p1)], q, f"{name} ({t * 100:.0f}% 지점)",
                      STEP_JUMP if i else JUMP_LIMIT, space, lim)
        return q

    c.limit, c.solve, c.path = limit, solve, path


def make_points(c):
    """지나갈 곳들의 좌표"""
    from DR_common2 import posj
    from labper.pour_move import START_J, pos_gap, rot_gap, rot_zyz, at, LIFT
    from labper.shake_move import BODY_X, HIGH_Z, START_UP_Z
    P, from_high, dr = c.P, c.from_high, c.dr

    start_x = [float(v) for v in dr.fkin(posj(START_J), dr.DR_BASE)]
    start_up = start_x[:2] + [START_UP_Z] + start_x[3:]
    high = BODY_X[:2] + [HIGH_Z] + BODY_X[3:]
    up = at(BODY_X, 0, 0, LIFT)                                     # 통 위 LIFT (shake_move 와 같음)
    hand = [P["x"], P["y"], P["z"], BODY_X[3] + P["yaw"]] + BODY_X[4:]      # 사람 쪽으로 팔을 뻗고 그리퍼도 사람 쪽을 봄 (12-16 사용자)
    zaxis = [row[2] for row in rot_zyz(*hand[3:6])]                 # 그리퍼가 통 쪽을 보는 방향 (툴 Z)
    # 12-17 11:44 실제 로봇 경로 검사: 통 위 -> 건네는 자리를 직선으로 가며 그리퍼를 50° 돌리면 40 % 지점에서 팔 모양이 바뀜 ->
    #   통 위 -> near 는 관절 이동 (양 끝 관절값 사이를 곧게 지나므로 양 끝이 한계 안이면 가는 내내 한계 안),
    #   near = 건네는 자세 그대로 그리퍼 뒤쪽으로 NEAR mm. near -> 건네는 자리는 방향을 안 돌리는 직선 (천천히)
    near = [hand[k] - NEAR * zaxis[k] for k in range(3)] + hand[3:]
    back_pt = near                                                  # 받은 통을 들고 사람 쪽에서 거둬들이는 점 (같은 길 거꾸로)
    retreat = [hand[k] - P["back"] * zaxis[k] for k in range(3)] + hand[3:]
    retreat_up = retreat[:2] + [HIGH_Z] + retreat[3:]
    if from_high:                                                   # 검사한 길은 통 위 높은 곳에서 시작함: 정말 거기 있는지 봄
        now = [float(v) for v in dr.get_current_posx(dr.DR_BASE)[0]]
        if pos_gap(now, high) > 10.0 or rot_gap(now, high) > 2.0:
            raise RuntimeError(f"섞기 끝 자리(통 위 Z {HIGH_Z:g})가 아님: {[round(v, 1) for v in now]}")

    c.start_x, c.start_up, c.high, c.up, c.hand, c.near, c.back_pt, c.retreat = start_x, start_up, high, up, hand, near, back_pt, retreat
    c.retreat_up = retreat_up


def plan_hand(c):
    """건네는 자리까지의 길을 풀어 봄"""
    from labper import handback
    from DR_common2 import posj
    from labper.pour_move import A_J, START_J
    from labper.shake_move import BODY_X
    P, from_high, dr, limit, solve, path, start_x, start_up = c.P, c.from_high, c.dr, c.limit, c.solve, c.path, c.start_x, c.start_up
    high, up, hand, near = c.high, c.up, c.hand, c.near

    # 12-17 사용자: 쓸데없는 길 빼기. 시작좌표 위 -> 바로 통 위 LIFT (높은 곳에 안 들름), 통 위에서 바로 사람 쪽으로,
    #   받은 통도 사람 쪽에서 바로 통 위로, 끝나면 통 위에서 바로 시작좌표 위로
    print("경로 검사 중...", flush=True)
    start_up_j = path(start_x, start_up, START_J, "시작좌표 -> 위로", int(dr.get_solution_space(posj(START_J))))
    body_j = solve(BODY_X, A_J, "통 자리")
    up_j = path(BODY_X, up, body_j, "통 자리 -> 통 위")
    if from_high:
        high_j = path(BODY_X, high, body_j, "통 자리 -> 높은 곳")
    origin_j = high_j if from_high else up_j
    near_j = solve(near, origin_j, f"건네는 자리 {NEAR:g} mm 앞", jump_limit=180.0)   # 같은 팔 모양(solution space) 안에서
    hand_j = path(near, hand, near_j, f"마지막 {NEAR:g} mm 내밀기")
    for k, (a, b) in enumerate(zip(origin_j, near_j), 1):
        if abs(b - a) > 180.0:
            raise RuntimeError(f"건네러 가는 관절 이동에서 J{k} 가 {b - a:+.0f}° 나 돎: 건네는 자리·yaw 를 바꿀 것")
    seat = [P["seat_x"], P["seat_y"]] + BODY_X[2:]                  # 빈 통을 넣는 받침 자리 (12-17 사용자 펜던트 값, Z·자세는 BODY_X)
    pp = handback.place_poses(seat, P)
    # 받침 자리는 BODY_X 보다 로봇에 6 mm 가까워 J3 가 더 굽음: 사용자가 펜던트로 Z 115.4 에 댄 자세가 J3 132.13°.
    # 그래서 받침에 넣는 길만 J3 검사 한계를 RECV_J3 로 (로봇 자체 한계보다 한참 안쪽. 다른 길은 그대로 132)
    seat_lim = limit[:2] + [RECV_J3] + limit[3:]

    c.start_up_j, c.up_j, c.origin_j, c.near_j, c.hand_j, c.seat, c.pp = start_up_j, up_j, origin_j, near_j, hand_j, seat, pp
    c.seat_lim = seat_lim


def plan_put(c):
    """빈 통을 받으면 받침(책상)까지, 아니면 물러나는 길을 풀어 봄"""
    from labper import handback
    from labper.shake_move import HIGH_Z
    P, receive, to_home, solve, path, high, up, hand = c.P, c.receive, c.to_home, c.solve, c.path, c.high, c.up, c.hand
    retreat, retreat_up, up_j, hand_j, pp, seat_lim = c.retreat, c.retreat_up, c.up_j, c.hand_j, c.pp, c.seat_lim
    fs_j = leave_j = leave_up = on_table = None       # 안 쓰는 길이면 None 그대로

    def over(p):
        return handback.with_z(p, up[2])

    if receive:
        # 12-17 사용자: 최소 궤적. 사람 쪽 -> 관절 이동 바로 책상 자리 위 -> 다시 잡고 입구 높이로 옆 받침 입구 위 -> 넣기
        fs_j = None                                                 # put=holder regrip=0 (12-17 16:57 사용자): 책상 자리에 안 감
        on_table = P["put"] == "table"                              # 책상에 두고 끝 (12-17 17:07 사용자): 받침 쪽 길은 안 씀
        if on_table or P["regrip"]:
            fu_j = path(up, over(pp["floor_start"]), up_j, "통 위 -> 책상 자리 위")
            fs_j = path(over(pp["floor_start"]), pp["floor_start"], fu_j, "책상 가까이")
            dn_j = path(pp["floor_start"], pp["floor_down"], fs_j, "책상에 세워 놓기")
        if on_table:
            pass
        elif P["regrip"]:
            fg_j = solve(pp["floor_grip"], fs_j, "다시 잡는 곳")
            fh_j = path(pp["floor_grip"], pp["floor_hi"], fg_j, "다시 잡고 입구 높이로 들기")
            ins_j = path(pp["floor_hi"], pp["start"], fh_j, "책상 자리 -> 받침 입구 위", lim=seat_lim)
        else:
            hi_j = path(up, pp["high"], up_j, "통 위 -> 받침 바로 위", lim=seat_lim)
            ins_j = path(pp["high"], pp["start"], hi_j, "받침 바로 위 -> 넣기 시작", lim=seat_lim)
        if not on_table:
            dn_j = path(pp["start"], pp["down"], ins_j, "넣기", lim=seat_lim)
        if not on_table and P["retry"] and not P["regrip"]:                          # 못 넣으면 입구 위에서 밀린 만큼 옮겨 다시 넣음
            s2_j = path(pp["start"], handback.with_z(pp["start"], pp["start"][2], dx=P["shift_x"]), ins_j, "다시 넣기 시작", lim=seat_lim)
            for off in [(0.0, 0.0)] + ([(x, y) for x in handback.OFF_X for y in handback.OFF_Y] if P["soft"] else []):
                a, b = [handback.with_z(pp[k], pp[k][2], dx=P["shift_x"] + off[0], dy=off[1]) for k in ("start", "down")]
                o_j = path(pp["start"], a, ins_j, f"옮긴 자리 {off} 위", lim=seat_lim)
                path(a, b, o_j, f"옮긴 자리 {off} 에 넣기", lim=seat_lim)
        if not on_table and P["retry"] and P["regrip"]:                              # 못 넣으면 입구 높이로 책상 자리에 가 다시 잡고 다시 넣음
            fh2_j = path(pp["start"], pp["floor_hi"], ins_j, "받침 입구 위 -> 책상 자리", lim=seat_lim)
            path(pp["floor_hi"], pp["floor_down"], fh2_j, "책상에 다시 세워 놓기")
            s2_j = path(pp["floor_hi"], pp["start2"], fh2_j, "책상 자리 -> 다시 넣기 시작", lim=seat_lim)
            path(pp["start2"], pp["down2"], s2_j, "다시 넣기", lim=seat_lim)
            for off in [(x, y) for x in handback.OFF_X for y in handback.OFF_Y] if P["soft"] else []:      # 밀린 만큼 옮겨 넣을 때의 끝자리들
                a, b = handback.moved(pp["start2"], off), handback.moved(pp["down2"], off)
                o_j = path(pp["floor_hi"], a, fh2_j, f"옮긴 자리 {off} 위", lim=seat_lim)
                path(a, b, o_j, f"옮긴 자리 {off} 에 넣기", lim=seat_lim)
        leave_j = path(pp["release"], pp["leave"], dn_j, "놓고 그 통 위로", lim=seat_lim)
        leave_up = handback.with_z(pp["leave"], up[2])
        retreat_up_j = path(pp["leave"], leave_up, leave_j, "놓은 통 위 -> 더 위로", lim=seat_lim)
        if not to_home:                                             # 다음 걸레질: 받침의 통 위 높은 곳에서 끝 (12-17 사용자: 쓸데없는 궤적 빼기)
            path(pp["leave"], high, leave_j, f"놓은 통 위 -> Z {HIGH_Z:g}", lim=seat_lim)
    else:
        back_j = path(hand, retreat, hand_j, f"놓은 뒤 뒤로 {P['back']:g} mm")
        retreat_up_j = path(retreat, retreat_up, back_j, "물러난 뒤 위로")

    c.over, c.fs_j, c.leave_j, c.leave_up, c.on_table, c.retreat_up_j = over, fs_j, leave_j, leave_up, on_table, retreat_up_j


def plan_fetch(c):
    """고정 자리의 빈 통을 집어 받침에 넣는 길을 풀어 봄"""
    from labper import handback
    from labper.shake_move import HIGH_Z
    P, to_home, fetch, only, solve, path, high, up = c.P, c.to_home, c.fetch, c.only, c.solve, c.path, c.high, c.up
    start_up_j, seat_lim, leave_j, leave_up, retreat_up_j = c.start_up_j, c.seat_lim, c.leave_j, c.leave_up, c.retreat_up_j
    fetch_top = fetch_up_j = fp = from_j = pa_j = None       # 안 쓰는 길이면 None 그대로

    if fetch:
        # 12-17 사용자: 건네고 물러난 뒤 (Z HIGH_Z) 고정 자리의 빈 통 위로 관절 이동 -> 똑바로 내려가 잡기 -> 들어 받침 입구 위로 -> 넣기
        fp = handback.fetch_poses(P)
        from_j = start_up_j if only else retreat_up_j                # fetch 만: 시작좌표 위에서 바로
        pa_j = solve(fp["pick_above"], from_j, "빈 통 잡는 자리 위", jump_limit=180.0)
        for k, (a, b) in enumerate(zip(from_j, pa_j), 1):
            if abs(b - a) > 180.0:
                raise RuntimeError(f"물러난 뒤 빈 통 자리로 가는 관절 이동에서 J{k} 가 {b - a:+.0f}° 나 돎")
        pn_j = path(fp["pick_above"], fp["pick_near"], pa_j, "빈 통 위로 내려가기")
        pk_j = path(fp["pick_near"], fp["pick"], pn_j, "빈 통 잡는 높이로")
        pu_j = path(fp["pick"], fp["pick_up"], pk_j, "빈 통 들기")
        su_j = path(fp["pick_up"], fp["seat_up"], pu_j, "빈 통 들고 받침 입구 위로", lim=seat_lim)
        ins_j = path(fp["seat_up"], fp["start"], su_j, "넣기 시작 높이로", lim=seat_lim)
        dn_j = path(fp["start"], fp["down"], ins_j, "넣기", lim=seat_lim)
        if P["retry"]:                                              # 못 넣으면 입구 위에서 밀린 만큼 옮겨 다시 넣음
            for off in [(0.0, 0.0)] + ([(x, y) for x in handback.OFF_X for y in handback.OFF_Y] if P["soft"] else []):
                a, b = [handback.with_z(fp[k], fp[k][2], dx=P["shift_x"] + off[0], dy=off[1]) for k in ("start", "down")]
                o_j = path(fp["start"], a, ins_j, f"옮긴 자리 {off} 위", lim=seat_lim)
                path(a, b, o_j, f"옮긴 자리 {off} 에 넣기", lim=seat_lim)
        leave_j = path(fp["release"], fp["leave"], dn_j, "놓고 그 통 위로", lim=seat_lim)
        leave_up = handback.with_z(fp["leave"], up[2])
        fetch_up_j = path(fp["leave"], leave_up, leave_j, "놓은 통 위 -> 더 위로", lim=seat_lim)
        fetch_top = None                                            # 놓고 한 번에 올라갈 높은 곳 (아래 검사에서 정함)
        if not to_home:                                             # 다음 걸레질: 받침의 통 위 높은 곳에서 끝 (receive 와 같음)
            path(fp["leave"], high, leave_j, f"놓은 통 위 -> Z {HIGH_Z:g}", lim=seat_lim)

    c.leave_j, c.leave_up, c.fetch_top, c.fetch_up_j, c.fp, c.from_j, c.pa_j = leave_j, leave_up, fetch_top, fetch_up_j, fp, from_j, pa_j


def make_clear(c):
    """지나는 자세와 컵·놓은 통의 간격 보기"""
    from labper import handback
    from DR_common2 import posj
    from labper.pour_move import rot_zyz, A_X, B_X, C_X
    from labper.shake_move import CLEAR, bottle_gap, gripper_points
    dr = c.dr

    # 컵 A·B·C 와 떨어지는 거리 (섞는 통은 잡으러 가거나 들고 있는 것이라 뺌)
    cups = [("A", A_X[:2]), ("B", B_X[:2]), ("C", C_X[:2])]

    def line_poses(p0, p1, n=12):
        return [[a + (b - a) * i / n for a, b in zip(p0, p1)] for i in range(n + 1)]

    def joint_poses(q0, q1, n=24):
        return [[float(v) for v in dr.fkin(posj([a + (b - a) * i / n for a, b in zip(q0, q1)]), dr.DR_BASE)]
                for i in range(n + 1)]

    def gap_to(p, xy, r, top):
        rho = math.hypot(p[0] - xy[0], p[1] - xy[1]) - r
        dz = p[2] - top
        return rho if dz <= 0 else math.hypot(max(rho, 0.0), dz)

    def check_clear(poses, width, name, extra=(), hang=0.0):
        """extra: 컵 말고 더 피할 것 [(이름, xy, 반지름, 위끝 Z)] (끝나고 받침에 선 통)
        hang: 받은 통이 TCP 아래로 매달린 길이 (mm). 사람이 통 어디를 쥐었는지 몰라 넉넉히 (통 축은 바닥 Z, 대각 반지름만큼 더 뗌)"""
        best = (1e9, "")
        for x in poses:
            r = rot_zyz(*x[3:6])
            pts = [[x[k] + sum(r[k][m] * q[m] for m in range(3)) for k in range(3)] for q in gripper_points(width)]
            col = [[x[0], x[1], x[2] - d] for d in range(0, int(hang) + 1, 20)] if hang > 0 else []
            for who, xy in cups:
                d = min(bottle_gap(q, xy) for q in pts)
                if col:
                    d = min(d, min(bottle_gap(q, xy) for q in col) - handback.SEATED_R)
                best = min(best, (d, f"{who} 컵"))
            for who, xy, rr, top in extra:
                d = min(gap_to(q, xy, rr, top) for q in pts)
                best = min(best, (d, who))
        if best[0] < CLEAR:
            raise RuntimeError(f"{name}: 그리퍼가 {best[1]} 과 {best[0]:.0f} mm 까지 가까워짐 (기준 {CLEAR:g} mm)")
        return best

    c.line_poses, c.joint_poses, c.check_clear = line_poses, joint_poses, check_clear


def clear_hand(c):
    """건네는 자리까지 컵과 부딪히지 않는지"""
    from labper.pour_move import RELEASE_GAP, OPEN_WIDTH
    from labper.shake_move import BODY_X, BOTTLE_R
    held, from_high, pick, empty, start_x, start_up, up, hand = c.held, c.from_high, c.pick, c.empty, c.start_x, c.start_up, c.up, c.hand
    near, start_up_j, up_j, origin_j, near_j, line_poses = c.near, c.start_up_j, c.up_j, c.origin_j, c.near_j, c.line_poses
    joint_poses, check_clear = c.joint_poses, c.check_clear

    w_go = 2 * BOTTLE_R if held else OPEN_WIDTH            # 시작좌표 -> 통 위: held 면 이미 들고 감
    w_back = min(110.0, 2 * BOTTLE_R + RELEASE_GAP)        # 놓은 뒤 (빈손, 벌린 폭)
    gaps = []
    if not from_high:
        gaps += [check_clear(line_poses(start_x, start_up), w_go, "시작좌표 -> 위로"),
                 check_clear(joint_poses(start_up_j, up_j), w_go, "시작좌표 위 -> 통 위")]
    if pick:
        gaps += [check_clear(line_poses(up, BODY_X), OPEN_WIDTH, "통 위 -> 잡는 곳"),
                 check_clear(line_poses(BODY_X, up), 2 * BOTTLE_R, "통 들기")]
    to_hand = joint_poses(origin_j, near_j) + line_poses(near, hand)
    low = min(x[2] for x in to_hand)
    if low < up[2] - 20.0:
        raise RuntimeError(f"건네러 가는 관절 이동 중 TCP 가 Z {low:.0f} 까지 내려감 (통 위 Z {up[2]:.0f}): 건네는 자리를 바꿀 것")
    gaps += [check_clear(to_hand, OPEN_WIDTH if empty else 2 * BOTTLE_R, "빈손으로 건네는 자리로" if empty else "통 들고 건네는 자리로")]

    c.w_back, c.gaps = w_back, gaps


def clear_put(c):
    """받은 통을 놓는 길(또는 물러나는 길)이 부딪히지 않는지, 바로 갈 수 있는지"""
    from labper import handback
    from labper.pour_move import START_J, OPEN_WIDTH
    from labper.shake_move import BOTTLE_R, HIGH_Z
    P, receive, to_home, fetch, only, start_x, start_up, high = c.P, c.receive, c.to_home, c.fetch, c.only, c.start_x, c.start_up, c.high
    up, hand, retreat, retreat_up, start_up_j, up_j, near_j = c.up, c.hand, c.retreat, c.retreat_up, c.start_up_j, c.up_j, c.near_j
    pp, over, fs_j, leave_j, leave_up, on_table, retreat_up_j = c.pp, c.over, c.fs_j, c.leave_j, c.leave_up, c.on_table, c.retreat_up_j
    line_poses, joint_poses, check_clear, w_back, gaps = c.line_poses, c.joint_poses, c.check_clear, c.w_back, c.gaps
    leave_direct = table_direct = None       # 안 쓰는 길이면 None 그대로

    if receive:
        # 사람 쪽에서 책상 자리 위로 바로 관절 이동이 되나 (안 되면 통 위를 거쳐 감)
        table_poses = joint_poses(near_j, fs_j) if fs_j else []
        table_direct = (fs_j is not None and max(abs(a - b) for a, b in zip(near_j, fs_j)) <= 180.0
                        and min(x[2] for x in table_poses) >= pp["floor_start"][2] - 5.0)
        # 시작좌표로 바로 관절 이동이 되나: TCP 가 낮게 안 내려가고, 그리퍼가 컵·받침의 통과 떨어지는지 (안 되면 위로 올라 시작좌표 위를 거침)
        seated = [("놓은 통", pp["leave"][:2], handback.SEATED_R, pp["leave"][2] - handback.LEAVE_CLEAR)]
        leave_poses = joint_poses(leave_j, START_J) if to_home else []
        leave_direct = to_home and min(x[2] for x in leave_poses) >= min(pp["leave"][2], start_x[2]) - 20.0
        if leave_direct:
            try:
                check_clear(leave_poses, OPEN_WIDTH, "놓은 통 -> 시작좌표 (바로)", seated)
            except RuntimeError as e:
                print(f"   {e} -> 위로 올라 시작좌표 위를 거쳐 감", flush=True)
                leave_direct = False
        if table_direct:
            try:
                check_clear(table_poses, 2 * BOTTLE_R, "사람 쪽 -> 책상 자리 위 (바로)", hang=HANG)
            except RuntimeError as e:
                print(f"   {e} -> 통 위를 거쳐 감", flush=True)
                table_direct = False
        if fs_j and not table_direct:
            gaps += [check_clear(joint_poses(near_j, up_j) + line_poses(up, over(pp["floor_start"]))
                                 + line_poses(over(pp["floor_start"]), pp["floor_start"]), 2 * BOTTLE_R, "사람 쪽 -> 통 위 -> 책상 자리 위",
                                 hang=HANG)]
        if on_table:
            held_lines = line_poses(pp["floor_start"], pp["floor_down"])
        elif P["regrip"]:
            held_lines = (line_poses(pp["floor_start"], pp["floor_down"]) + line_poses(pp["floor_grip"], pp["floor_hi"])
                          + line_poses(pp["floor_hi"], pp["start"]) + line_poses(pp["start"], pp["down"])
                          + line_poses(pp["floor_hi"], pp["start2"]) + line_poses(pp["start2"], pp["down2"]))
        else:
            held_lines = (joint_poses(near_j, up_j) + line_poses(up, pp["high"]) + line_poses(pp["high"], pp["start"])
                          + line_poses(pp["start"], pp["down"]))
        gaps += [check_clear(held_lines, 2 * BOTTLE_R, "받은 통 들고 놓는 자리로", hang=HANG),
                 check_clear(line_poses(pp["release"], pp["leave"]), w_back, "놓고 그 통 위로")]
        if not to_home:
            gaps += [check_clear(line_poses(pp["leave"], high), OPEN_WIDTH, f"놓은 통 위 -> Z {HIGH_Z:g}", seated)]
        elif not leave_direct:
            gaps += [check_clear(line_poses(pp["leave"], leave_up) + joint_poses(retreat_up_j, start_up_j)
                                 + line_poses(start_up, start_x), OPEN_WIDTH, "놓은 통 -> 위로 -> 시작좌표", seated)]
    else:
        gaps += [check_clear(line_poses(hand, retreat) + line_poses(retreat, retreat_up), w_back, "놓고 물러나기")]
        if to_home and not fetch:
            gaps += [check_clear(joint_poses(retreat_up_j, start_up_j) + line_poses(start_up, start_x), OPEN_WIDTH, "시작좌표로 돌아가기")]
    if only:                                                        # 건네기 길은 안 감: 검사에서 뺌
        gaps = [check_clear(line_poses(start_x, start_up), OPEN_WIDTH, "시작좌표 -> 위로")]

    c.gaps, c.leave_direct, c.table_direct = gaps, leave_direct, table_direct


def clear_fetch(c):
    """빈 통을 집어 넣는 길이 부딪히지 않는지, 시작좌표로 바로 갈 수 있는지"""
    from labper import handback
    from labper.pour_move import START_J, OPEN_WIDTH
    from labper.shake_move import BOTTLE_R, HIGH_Z
    to_home, fetch, path, start_x, start_up, high, start_up_j = c.to_home, c.fetch, c.path, c.start_x, c.start_up, c.high, c.start_up_j
    seat_lim, leave_j, leave_up, fetch_top, fetch_up_j, fp = c.seat_lim, c.leave_j, c.leave_up, c.fetch_top, c.fetch_up_j, c.fp
    from_j, pa_j, line_poses, joint_poses, check_clear, w_back = c.from_j, c.pa_j, c.line_poses, c.joint_poses, c.check_clear, c.w_back
    gaps, leave_direct = c.gaps, c.leave_direct

    if fetch:
        to_pick = joint_poses(from_j, pa_j)
        low = min(x[2] for x in to_pick)
        if low < fp["pick_above"][2] - 20.0:
            raise RuntimeError(f"빈 통 자리로 가는 관절 이동 중 TCP 가 Z {low:.0f} 까지 내려감 (빈 통 위 Z {fp['pick_above'][2]:.0f})")
        gaps += [check_clear(to_pick + line_poses(fp["pick_above"], fp["pick"]), OPEN_WIDTH, "물러난 뒤 -> 빈 통 잡으러 내려가기"),
                 check_clear(line_poses(fp["pick"], fp["pick_up"]) + line_poses(fp["pick_up"], fp["seat_up"])
                             + line_poses(fp["seat_up"], fp["start"]) + line_poses(fp["start"], fp["down"]),
                             2 * BOTTLE_R, "빈 통 들고 받침에 넣기", hang=fp["hang"]),
                 check_clear(line_poses(fp["release"], fp["leave"]), w_back, "놓고 그 통 위로")]
        seated = [("놓은 통", fp["leave"][:2], handback.SEATED_R, fp["leave"][2] - handback.LEAVE_CLEAR)]
        # 12-17 사용자: 시작좌표로 갈 때 궤적 최소화 -> 놓은 통에서 한 번에 높이 올라가 관절 이동 한 번. 낮은 데서 바로 가면 손목이 돌며 놓은 통을 침
        #   (실제 로봇 fkin 계산: Z 291~420 은 통과 겹침, 560 은 36, 580 은 43, 600 은 49 mm). 카메라가 모형에 없어 FETCH_CLEAR 보다 가까우면 안 씀
        leave_direct = False
        for z in FETCH_TOP if to_home else ():
            top = handback.with_z(fp["leave"], z)
            try:
                poses = joint_poses(path(fp["leave"], top, leave_j, f"놓은 통 위 -> Z {z:g}", lim=seat_lim), START_J)
                if min(x[2] for x in poses) < start_x[2] - 20.0:
                    raise RuntimeError("가는 도중 TCP 가 너무 낮음")
                d, who = check_clear(poses, OPEN_WIDTH, f"Z {z:g} -> 시작좌표 (바로)", seated)
                if d < FETCH_CLEAR:
                    raise RuntimeError(f"{who} 과 {d:.0f} mm (기준 {FETCH_CLEAR:g})")
            except RuntimeError as e:
                print(f"   Z {z:g} 에서 시작좌표로 바로 못 감: {e}", flush=True)
                continue
            gaps += [(d, who), check_clear(line_poses(fp["leave"], top), OPEN_WIDTH, "놓은 통 위로 올라가기", seated)]
            fetch_top, leave_direct = top, True
            break
        if not to_home:
            gaps += [check_clear(line_poses(fp["leave"], high), OPEN_WIDTH, f"놓은 통 위 -> Z {HIGH_Z:g}", seated)]
        elif not leave_direct:
            gaps += [check_clear(line_poses(fp["leave"], leave_up) + joint_poses(fetch_up_j, start_up_j)
                                 + line_poses(start_up, start_x), OPEN_WIDTH, "놓은 통 -> 위로 -> 시작좌표", seated)]

    c.fetch_top, c.gaps, c.leave_direct = fetch_top, gaps, leave_direct


def make_moves(c):
    """이동 동작과 단계 알리기"""
    from DR_common2 import posj, posx
    from labper import run_signal
    from labper.pour_move import JOINT_TOL, POS_TOL, ROT_TOL, SIM_JOINT_TOL, SIM_POS_TOL, pos_gap, rot_gap
    from labper.robot_common import Arm
    node, log, dr, ACC_J, VEL_J, FREE_A, FREE_J, real = c.node, c.log, c.dr, c.ACC_J, c.VEL_J, c.FREE_A, c.FREE_J, c.real

    # --- 움직이기 (충돌로 멈추면 collision 이 복구한 뒤 같은 목표로 다시) ---
    ptol, jtol = (POS_TOL, JOINT_TOL) if real else (SIM_POS_TOL, SIM_JOINT_TOL)

    move = Arm(node, dr).go

    def joint(target, free=False):
        vj, aj = (FREE_J, FREE_A) if free else (VEL_J, ACC_J)
        move(lambda: dr.amovej(posj(target), vel=vj, acc=aj),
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

    c.joint, c.line, c.step = joint, line, step


def make_hand(c):
    """그리퍼로 벌리고, 잡고, 놓쳤는지 보고, 든 채 옮기기"""
    import os
    from labper.pour_move import OPEN_FORCE, Gripper, OPEN_WIDTH, SIM_MISSING
    from labper.robot_common import open_wide
    P, real, held_w, rg, sim_width, line, out = c.P, c.real, c.held_w, c.rg, c.sim_width, c.line, c.out

    def open_first():
        if real:
            open_wide(rg, OPEN_WIDTH, OPEN_FORCE)
        else:
            sim_width(OPEN_WIDTH)
            print(f"   (가상) 그리퍼를 {OPEN_WIDTH:g} mm 로 벌림", flush=True)

    def grip():
        if real:
            rg.move(0.0, P["grip_n"])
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

    c.open_first, c.grip, c.still_held, c.carry = open_first, grip, still_held, carry


def make_fetch(c):
    """빈 통 집어 넣기와 시작좌표로 돌아가기"""
    from labper import handback
    from labper.pour_move import START_J
    from labper.shake_move import START_UP_Z
    node, P, receive, to_home, fetch, dr, SLOW, CARRY = c.node, c.P, c.receive, c.to_home, c.fetch, c.dr, c.SLOW, c.CARRY
    FREE_LINE, LIFT_V, NEAR_V, real, rg, sim_width, start_x = c.FREE_LINE, c.LIFT_V, c.NEAR_V, c.real, c.rg, c.sim_width, c.start_x
    high, up, start_up_j, leave_up, fetch_top, fp, pa_j = c.high, c.up, c.start_up_j, c.leave_up, c.fetch_top, c.fp, c.pa_j
    leave_direct, joint, line, step, out, carry = c.leave_direct, c.joint, c.line, c.step, c.out, c.carry

    def do_fetch():
        def force3():
            try:
                f = dr.get_tool_force(dr.DR_BASE)
                return [float(v) for v in f[:3]] if isinstance(f, (list, tuple)) and len(f) >= 3 else None
            except Exception:
                return None
        speeds = {"carry": CARRY, "near": NEAR_V, "lift": LIFT_V, "free": FREE_LINE, "slow": SLOW}
        io = make_io(node, dr, real, rg, sim_width, line, carry, step, force3, P, speeds,
                     {"pick": lambda: joint(pa_j, free=True)})
        out["recv"] = {}
        handback.fetch(io, P, dict(fp, end=fetch_top if to_home else high), HELD_W, out["recv"])

    def go_home():
        if not to_home:
            print("   시작좌표에 안 들르고 끝냄 (다음 걸레질이 여기서 바로 걸레 위로)", flush=True)
        elif (receive or fetch) and leave_direct:
            step("관절 이동: 놓은 통을 피해 바로 시작좌표로", lambda: joint(START_J, free=True))
        else:
            if receive or fetch:
                step(f"똑바로 Z {up[2]:.0f} 까지 올라가기", lambda: line(leave_up, FREE_LINE))
            step(f"시작좌표 위 Z {START_UP_Z:g}", lambda: joint(start_up_j, free=True))
            step("똑바로 내려와 시작좌표로", lambda: line(start_x, FREE_LINE))
        out["result"] = "완료"

    c.do_fetch, c.go_home = do_fetch, go_home


def go_to_person(c):
    """(잡고) 사람 쪽 건네는 자리로 감"""
    from labper.pour_move import START_J, Gripper, at, LIFT, OPEN_WIDTH
    from labper.shake_move import BODY_X, START_UP_Z
    P, held, from_high, pick, empty, dr, FAST, SLOW = c.P, c.held, c.from_high, c.pick, c.empty, c.dr, c.FAST, c.SLOW
    FREE_LINE, LIFT_V, NEAR_V, real, held_w, rg, sim_width = c.FREE_LINE, c.LIFT_V, c.NEAR_V, c.real, c.held_w, c.rg, c.sim_width
    start_up, up, hand, up_j, near_j, hand_j, joint, line = c.start_up, c.up, c.hand, c.up_j, c.near_j, c.hand_j, c.joint, c.line
    step, open_first, grip, still_held, carry = c.step, c.open_first, c.grip, c.still_held, c.carry

    if not real and not pick and not empty:
        sim_width(SIM_W)
        print(f"   (가상: 통을 잡았다고 보고 그리퍼를 {SIM_W:g} mm 로 그림)", flush=True)

    def squeeze():
        """이미 쥔 통을 건네기 힘(grip_n)으로 다시 쥠"""
        if real:
            rg.move(0.0, P["grip_n"])
            w = rg.width()
            if not (rg.status() & Gripper.GRIPPED and HELD_W[0] <= w <= HELD_W[1]):
                raise RuntimeError(f"다시 쥐다 통을 놓침 (폭 {w:.1f} mm)")
            held_w[0] = w
            print(f"   {P['grip_n']:g} N 으로 쥠: 폭 {w:.1f} mm", flush=True)
        else:
            print(f"   (가상) {P['grip_n']:g} N 으로 쥔 것으로 봄", flush=True)
    if not pick and not empty:
        step(f"건네기 전에 {P['grip_n']:g} N 으로 다시 쥐기", squeeze)
    if pick or empty:
        step(f"그리퍼 {OPEN_WIDTH:g} mm 로 벌리기", open_first)
    # take: 로봇이 이미 받는 자세면 (관절 차이 AT_HAND 안) 시작좌표에 안 들르고 거기서 바로 받음 (12-17 16:48 사용자)
    at_hand = empty and max(abs(a - b) for a, b in zip([float(v) for v in dr.get_current_posj()], hand_j)) <= AT_HAND
    if empty:
        print("   이미 받는 자세: 여기서 바로 받기 시작" if at_hand else "   받는 자세가 아님: 시작좌표를 거쳐 받는 자세로 감", flush=True)
    if not from_high and not at_hand:
        step("시작좌표", lambda: joint(START_J, free=not held))
        step(f"똑바로 위 Z {START_UP_Z:g}", lambda: line(start_up, FAST if held else FREE_LINE))
        step(f"관절 이동: 바로 통 위 {LIFT:g} mm", lambda: joint(up_j, free=not held))
    if pick:
        step(f"똑바로 {LIFT:g} mm 내려가기 (섞는 통 자리)", lambda: (line(at(BODY_X, 0, 0, NEAR_UP), FREE_LINE),
                                                                 line(BODY_X, NEAR_V)))
        step("통 잡기", grip)
        step(f"똑바로 {LIFT:g} mm 들기", lambda: carry(up, LIFT_V))
    def joint_carry(target):
        joint(target)
        still_held()
    go_j, go_line = (joint, line) if empty else (joint_carry, carry)      # 빈손이면 통을 쥐었는지 안 봄
    if at_hand:
        step("받는 자세에 맞추기", lambda: line(hand, [SLOW, 15]))
    else:
        step(f"관절 이동: 사람 쪽으로 팔을 뻗기 (건네는 자리 {NEAR:g} mm 앞)", lambda: go_j(near_j))
        step(f"마지막 {NEAR:g} mm 는 천천히 내밀기", lambda: go_line(hand, [SLOW, 15]))

    c.joint_carry = joint_carry


def make_force(c):
    """힘 읽기. 가상 로봇은 사람 흉내"""
    from labper import handback
    from labper.pour_move import rot_zyz
    P, dr, real, hand = c.P, c.dr, c.real, c.hand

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

    nudge_fake = None if real else handback.FakeNudge(push_dir=[row[0] for row in rot_zyz(*hand[3:6])])   # 옆(툴 X)으로 밂 (12-17 사용자)
    nudge_plan, nudge_t0 = (list(handback.AUTO_PLAN) if P["fake"] == "auto" else []), [None]

    def read_force3():
        """받기(receive)에서 쓰는 XYZ 힘. 가상은 가짜 넛지 (fake=auto 면 처음 읽은 때부터 정해진 순서)"""
        if nudge_fake is None:
            try:
                f = dr.get_tool_force(dr.DR_BASE)
                return [float(v) for v in f[:3]] if isinstance(f, (list, tuple)) and len(f) >= 3 else None
            except Exception:
                return None
        t = time.monotonic()
        if nudge_t0[0] is None:
            nudge_t0[0] = t
        while nudge_plan and t - nudge_t0[0] >= nudge_plan[0][0]:
            kind = nudge_plan.pop(0)[1]
            nudge_fake.put(kind, t)
            print(f"   [가상 자동] 넛지 흉내 {kind} ({t - nudge_t0[0]:.1f} 초)", flush=True)
        return nudge_fake.read(t)

    c.load_n, c.fake, c.t_start, c.read_fz, c.nudge_fake, c.read_force3 = load_n, fake, t_start, read_fz, nudge_fake, read_force3


def read_base(c):
    """사람이 잡기 전의 힘(기준)을 잼"""
    from labper import run_signal
    P, empty, out, load_n, read_fz = c.P, c.empty, c.out, c.load_n, c.read_fz
    base = None       # 안 쓰는 길이면 None 그대로

    if not empty:
        # 12-17 15:30 사용자: 기다리는 시간을 1 초로 (예전 1.5 초 + 1 초씩 두 번 = 3.5 초 이상).
        #   settle 0.4 초 + base_n 3 개 (0.3 초) 를 두 번 읽어 같으면 기준 -> 가라앉아 있으면 1.0 초. 안 가라앉으면 STEADY_TRIES 번까지 더 읽음
        print("   힘이 가라앉기를 기다리는 중: 아직 통을 잡지 마세요", flush=True)
        time.sleep(P["settle"])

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

    c.base = base


def fake_keys(c):
    """가상 로봇: 키보드로 사람 흉내"""
    from labper import handback
    P, receive, fake, t_start, nudge_fake = c.P, c.receive, c.fake, c.t_start, c.nudge_fake

    if fake is not None and P["fake"] == "key":
        print("   [가상] 사람 흉내: l Enter = 잡고 들어 올림, t = 툭 침, p = 살짝 받침(30 %), d = 위에서 누름, r = 원래대로", flush=True)

        if receive:
            print("   [가상] 빈 통 받기 넛지 흉내: n Enter = 툭 밀기, b = 짧게 튐, w = 계속 기댐, f = 원래대로", flush=True)

        def keys():
            for line_in in sys.stdin:
                k = line_in.strip()[:1].lower()
                if not k:
                    ENTER.set()
                elif k in FakeForce.KEYS:
                    fake.put(FakeForce.KEYS[k], time.monotonic() - t_start)
                    print(f"   [가상] {FakeForce.KEYS[k]}", flush=True)
                elif receive and k in handback.FakeNudge.KEYS:
                    nudge_fake.put(handback.FakeNudge.KEYS[k], time.monotonic())
                    print(f"   [가상] 넛지 흉내 {handback.FakeNudge.KEYS[k]}", flush=True)
        KEYS_ON.set()
        threading.Thread(target=keys, daemon=True).start()


def wait_lift(c):
    """사람이 통을 받쳐 들 때까지 기다림"""
    from labper import run_signal
    P, empty, out, load_n, fake, t_start, read_fz, base = c.P, c.empty, c.out, c.load_n, c.fake, c.t_start, c.read_fz, c.base

    if not empty:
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


def put_away(c):
    """통을 놓고 물러나거나, 빈 통을 받아 받침(책상)에 둠"""
    from labper import handback
    from labper.pour_move import OPEN_FORCE, RELEASE_GAP, rot_zyz
    from labper.shake_move import HIGH_Z
    node, P, receive, to_home, empty, dr, FAST, SLOW, CARRY = c.node, c.P, c.receive, c.to_home, c.empty, c.dr, c.FAST, c.SLOW, c.CARRY
    FREE_LINE, LIFT_V, NEAR_V, real, held_w, rg, sim_width = c.FREE_LINE, c.LIFT_V, c.NEAR_V, c.real, c.held_w, c.rg, c.sim_width
    high, up, hand, back_pt, retreat, retreat_up, up_j = c.high, c.up, c.hand, c.back_pt, c.retreat, c.retreat_up, c.up_j
    near_j, seat, pp, over, fs_j, table_direct, line, step = c.near_j, c.seat, c.pp, c.over, c.fs_j, c.table_direct, c.line, c.step
    out, carry, joint_carry, read_force3 = c.out, c.carry, c.joint_carry, c.read_force3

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
    if P["open_wait"] > 0 and not empty:
        step(f"{P['open_wait']:g} 초 더 쥐고 있다가 놓기", lambda: time.sleep(P["open_wait"]))
    if not empty:
        step("그리퍼 놓기", release)
    if receive:
        speeds = {"hand_slow": [SLOW, 15], "hand": [FAST, 30], "carry": CARRY, "near": NEAR_V, "lift": LIFT_V,
                  "free": FREE_LINE, "slow": SLOW}
        def to_table():
            if table_direct:
                joint_carry(fs_j)
            else:
                joint_carry(up_j)
                carry(over(pp["floor_start"]), CARRY)
                carry(pp["floor_start"], NEAR_V)
        def to_person():                                              # 책상에 안 닿아 다시 건넬 때: to_table 을 거꾸로 (검사한 길)
            if table_direct or fs_j is None:                          # regrip=0: 통 위 (up) 에서 바로
                joint_carry(near_j)
            else:
                carry(over(pp["floor_start"]), NEAR_V)
                carry(up, CARRY)
                joint_carry(near_j)
        io = make_io(node, dr, real, rg, sim_width, line, carry, step, read_force3, P, speeds,
                     {"up": lambda: joint_carry(up_j), "table": to_table, "back": to_person})
        out["recv"] = {}
        handback.receive(io, P, {"hand": hand, "back": back_pt, "up": up, "seat": seat, "leave": None if to_home else high,
                                 "tool_z": [row[2] for row in rot_zyz(*hand[3:6])]}, HELD_W, out["recv"])
    else:
        step(f"그리퍼 뒤쪽으로 {P['back']:g} mm 물러나기", lambda: line(retreat, SLOW))
        step(f"똑바로 Z {HIGH_Z:g} 까지 올라가기", lambda: line(retreat_up, FAST))


def run(node, log, P, held=False, from_high=False, pick=False, receive=False, to_home=True, empty=False, fetch=False):
    """from_high: 섞기가 끝난 자리(통 위 Z 520)에 이미 있음 (full_process 에서 이어 부를 때). 아니면 시작좌표에서 출발
    pick: 섞는 통 자리에 놓인 통을 잡는 것부터 함 (from_high 와 같이 쓰지 않음)
    receive: 놓은 뒤 그 자리에서 빈 통을 받아 책상 자리에 둠 (put=holder 면 (1,3) 받침에 끼움) (handback.receive, 12-17 사용자)
    fetch: 놓고 물러난 뒤 고정 자리 (pick_x, pick_y, pick_z) 의 빈 통을 집어 (1,3) 받침에 넣음 (handback.fetch, 12-17 사용자: full_process 는 이것)
    to_home: 끝나고 시작좌표로. False 면 (full_process 에서 다음이 걸레질) 시작좌표에 안 들르고 높은 곳에서 끝냄:
             받기를 했으면 받침의 통 위 Z HIGH_Z (섞기가 끝나는 자리와 같음), 아니면 물러난 위 Z HIGH_Z. 걸레질이 거기서 바로 걸레 위로 감"""
    # empty: 빈손으로 건네는 자리까지 가서 받기부터 (handover take. 건네기·힘 기다리기 없음)
    import DSR_ROBOT2 as dr
    from labper import link, run_signal, speeds
    from labper.pour_move import START_J
    from labper.shake_move import START_UP_Z
    # 사람 쪽이 아닌 이동은 full_process speed=100 과 같은 속도 (12-17 사용자). 원래 값과 FULL_* 사이를 speed % 만큼
    V = speeds.POUR
    k_sp = P["speed"] / 100.0
    FREE_J, FREE_A = V.VEL_J + (FULL_J - V.VEL_J) * k_sp, V.ACC_J + (FULL_A - V.ACC_J) * k_sp
    FREE_LINE = CARRY = V.FAST + (FULL_LINE - V.FAST) * k_sp
    NEAR_V, LIFT_V = V.SLOW + (FULL_NEAR - V.SLOW) * k_sp, V.SLOW + (FULL_LIFT - V.SLOW) * k_sp
    # 사람 옆에서 움직이는 것(내밀기·거둬들이기·놓고 물러나기)은 원래 속도까지만
    VEL_J, ACC_J, FAST, SLOW = min(V.VEL_J, 30), min(V.ACC_J, 30), min(V.FAST, 120), min(V.SLOW, 50)
    if pick and (held or from_high):
        raise ValueError("pick 은 held·from_high 와 같이 쓰지 않음")
    if fetch and (receive or empty):
        raise ValueError("fetch 는 receive·take 와 같이 쓰지 않음")
    # fetch 만 (pick·held·from_high 없이, 12-17 저녁 사용자): 건네기 없이 시작좌표에서 빈손으로 가서 빈 통 집어 받침에 넣기만 시험
    only = fetch and not (pick or held or from_high)
    if empty:
        if pick or held or from_high:
            raise ValueError("empty 는 pick·held·from_high 와 같이 쓰지 않음")
        receive = True
        P = dict(P, take_s=0.0)                            # 가져갈 통이 없음
    link.guard(node, dr)

    # 나눈 조각들이 같이 쓰는 값. 조각마다 자기가 만든 것을 여기에 올려 다음 조각이 씀
    c = SimpleNamespace(node=node, log=log, P=P, held=held, from_high=from_high, pick=pick, receive=receive, to_home=to_home,
                        empty=empty, fetch=fetch, dr=dr, ACC_J=ACC_J, FAST=FAST, SLOW=SLOW, VEL_J=VEL_J, FREE_A=FREE_A, FREE_J=FREE_J,
                        CARRY=CARRY, FREE_LINE=FREE_LINE, LIFT_V=LIFT_V, NEAR_V=NEAR_V, only=only)
    check_hold(c)
    make_sim_grip(c)
    make_solver(c)
    make_points(c)
    plan_hand(c)
    plan_put(c)
    plan_fetch(c)
    make_clear(c)
    clear_hand(c)
    clear_put(c)
    clear_fetch(c)
    hand_j, gaps = c.hand_j, c.gaps
    d, who = min(gaps)
    print(f"   경로 문제없음. 전달 자세 관절 {[round(v, 1) for v in hand_j]}, 컵과 가장 가까울 때 {d:.0f} mm ({who})",
          flush=True)
    make_moves(c)
    mode = c.mode
    out = {"mode": mode, "result": "", "base_fz": None, "wait_s": None, "max_ratio": None, "release_w": None,
           "grip_w": None}
    c.out = out
    make_hand(c)
    make_fetch(c)
    start_up, joint, line, step, do_fetch, go_home = c.start_up, c.joint, c.line, c.step, c.do_fetch, c.go_home
    if only:
        step("시작좌표", lambda: joint(START_J, free=True))
        step(f"똑바로 위 Z {START_UP_Z:g}", lambda: line(start_up, FREE_LINE))
        do_fetch()
        go_home()
        return out
    go_to_person(c)
    # --- 기다리며 판단 ---
    if not empty:
        run_signal.phase("handover 힘 재는 중: 아직 잡지 마세요")   # 웹 화면에 보임
    make_force(c)
    read_base(c)
    fake_keys(c)
    wait_lift(c)
    put_away(c)
    if fetch:
        do_fetch()
    go_home()
    return out


def make_io(node, dr, real, rg, sim_width, line, carry, step, force3, P, speeds, joints):
    """handback.receive 에 줄 로봇 쪽 io (handback.RobotIO 의 이름대로). speeds: line 의 kind -> 속도,
    joints: joint_to 의 이름 -> 관절 이동 (출발 전에 검사한 관절값으로)"""
    import os
    from types import SimpleNamespace
    from DR_common2 import posx
    from labper import collision, run_signal
    from labper.pour_move import GRIP_FORCE, OPEN_FORCE, SIM_MISSING, Gripper

    def pos():
        return [float(v) for v in dr.get_current_posx(dr.DR_BASE)[0]]

    def move(pose, kind):
        if kind.startswith("open_"):                   # 그리퍼를 벌린 채: 통을 쥐었는지 안 봄 (12-17 12:12 실제 로봇: 책상에 놓고 벌린 뒤 "놓침" 으로 멈춤)
            line(pose, speeds[kind[5:]])
        else:
            carry(pose, speeds[kind])

    from labper.robot_common import Arm
    arm = Arm(node, dr)
    halt = arm.halt
    if real:
        arm.ready()

    def descend(pose, stop_n, v=None, soft=False):
        """soft: 순응제어로 (받침에 넣을 때). 멈춘 자리는 순응제어를 끄기 전에 잼 -> (멈춘 Z, 닿아서 멈췄나)
        12-20: 충돌 등으로 제어기가 로봇을 세우면 전에는 끝까지 내려간 것으로 봤음. 이제 사람 확인을 받아 복구한 뒤
        받침: 걸린 것으로 돌려줌 (들어간 깊이로 판단해, 모자라면 위로 올라가 다시 넣음. 걸린 자리에서 더 누르지 않음)
        그 밖 (책상 등): 공중에서 멈춘 것일 수 있어 닿았다고 안 봄. 출발 높이로 올라가 다시 내려감"""
        io.side = None
        if not real:
            return go_down(pose, stop_n, v)
        what = "힘을 보며 내려가기"
        if not soft:
            p0 = pos()
            return collision.step(node, dr, what, lambda: go_down(pose, stop_n, v), after=lambda: line(p0, P["down_v"]))
        collision.check(node, dr, what)
        try:
            return soft_down(pose, stop_n, v)
        except RuntimeError as e:
            if not collision.stopped(dr):
                raise
            print(f"   ({e})", flush=True)
            collision.recover(node, dr, what)
            dr.release_compliance_ctrl()                         # 멈춘 동안 못 끈 것. 복구하며 이미 꺼졌으면 실패해도 됨
            time.sleep(0.3)
            if not rg.status() & Gripper.GRIPPED:
                raise RuntimeError("내려가다 통을 놓침") from None
            io.side = None
            return pos()[2], True

    def soft_down(pose, stop_n, v):
        p0 = pos()
        with arm.soft(SEAT_STIFF):
            p = pos()
            print(f"   순응제어 켬: 옆으로 X {p[0] - p0[0]:+.1f}, Y {p[1] - p0[1]:+.1f}, 위아래 {p[2] - p0[2]:+.1f} mm 움직임", flush=True)
            if math.dist(p[:3], p0[:3]) > SOFT_DRIFT:
                raise RuntimeError(f"순응제어를 켜자 {math.dist(p[:3], p0[:3]):.1f} mm 밀림: 통을 잡은 채 멈춤")
            z, hit = go_down(pose, stop_n, v)
            p = pos()
            io.side = (p[0] - pose[0], p[1] - pose[1])
            print(f"   목표와 옆으로 X {p[0] - pose[0]:+.1f}, Y {p[1] - pose[1]:+.1f} mm 에서 끝남", flush=True)
        if collision.stopped(dr):                                # 끄는 사이에 멈춤: 순응제어가 남아 있음
            raise RuntimeError("순응제어를 끄는 중 로봇이 멈춤")
        return z, hit

    def go_down(pose, stop_n, v=None):
        """힘을 보며 down_v 로 똑바로 내려감. 기준(출발 전 평균)과 stop_n 넘게 차이 나면 멈춤 -> (멈춘 Z, 힘으로 멈췄나)
        힘은 0.1 초마다 (서비스를 너무 자주 부르면 컨트롤러가 막힘, CLAUDE.md)"""
        if not real:
            line(pose, (v or P["down_v"]) * 5)                      # 가상: 힘이 없어 끝까지 (보기 좋게 조금 빨리)
            return pos()[2], False
        vals = [f for f in (force3() for _ in range(3)) if f is not None]
        if not vals:
            raise RuntimeError("힘 값을 읽지 못함")
        base = [sum(v[k] for v in vals) / len(vals) for k in range(3)]
        v = v or P["down_v"]
        if dr.amovel(posx(pose), vel=v, acc=v * 2, ref=dr.DR_BASE) != 0:
            raise RuntimeError("내려가는 동작 실패")
        time.sleep(0.2)
        hit, over, t0 = False, 0, time.monotonic()
        # 12-17 12:39 실제: 책상에 세울 때 (약 12 cm 내려감) 통이 책상에 닿기 전에 16 N 으로 멈춰 위에서 놓음 (사용자 확인).
        # 힘은 관절 토크로 어림한 값이라 팔 자세가 많이 바뀌면 출발 때 기준이 어긋나는 것으로 봄 (확인 안 됨).
        # 그래서 기준을 출발 때 한 번이 아니라 BASE_LAG 초 전 값으로 계속 옮김: 천천히 어긋나는 것은 안 세고, 닿을 때 갑자기 오르는 것만 셈
        hist = []
        while dr.check_motion() != 0:
            f = force3()
            now = time.monotonic()
            if f is not None:
                hist.append((now, f))
                old = [g for t, g in hist if now - t >= BASE_LAG]
                ref = old[-1] if old else base
                hist = [(t, g) for t, g in hist if now - t < BASE_LAG + 0.5]
                d = math.dist(f, ref)
                over = over + 1 if d > stop_n or math.dist(f, base) > PUSH_MAX else 0
                if over >= 2:                                    # 두 번 이어서 넘으면 (한 번 튄 것은 무시)
                    halt()
                    hit = True
                    print(f"   힘 {d:.1f} N 에서 멈춤 ({BASE_LAG:g} 초 전과 비교. 출발 때와는 {math.dist(f, base):.1f} N)", flush=True)
                    break
            if time.monotonic() - t0 > 60.0:
                halt()
                raise RuntimeError("내려가기가 60 초 안에 안 끝남")
            time.sleep(0.1)
        if not hit and collision.stopped(dr):                    # 제어기가 세운 것: 다 내려간 것으로 보면 안 됨
            raise RuntimeError("내려가는 중 로봇이 멈춤")
        if not rg.status() & Gripper.GRIPPED:
            raise RuntimeError("내려가다 통을 놓침")
        return pos()[2], hit

    def open_to(w):
        if real:
            rg.move(w, OPEN_FORCE)
            print(f"   폭 {rg.width():.1f} mm", flush=True)
        else:
            sim_width(w)
            print(f"   (가상) 그리퍼를 {w:g} mm 로 벌림", flush=True)

    def close():
        if real:
            rg.move(0.0, GRIP_FORCE)
            return rg.width(), bool(rg.status() & Gripper.GRIPPED)
        missing = "빈통" in [v.strip() for v in os.environ.get(SIM_MISSING, "").split(",")]
        w, ok = (0.0, False) if missing else (SIM_W, True)
        sim_width(w)
        return w, ok

    def switch_pushed():
        """그리퍼 안전 스위치 상태 (레지스터 268). 눌림(비트 2, 4) 이면 True. 잠김(비트 3, 5, 6) 이면 오류.
        Gripper.status() 는 눌리기만 해도 오류로 멈추므로 여기서는 값을 그대로 읽음 (비트 뜻은 12-11 기록 상태 106 에서 추정)"""
        if not real:
            return False
        st = rg.read(268)
        if st & 0x68:
            raise RuntimeError(f"그리퍼 안전장치가 잠김 (상태 {st}): 손가락에 닿은 것을 떼고 그리퍼 전원을 껐다 켜야 함")
        return bool(st & 0x14)

    def wait_key():
        if KEYS_ON.is_set():                                   # 가상 키보드 흉내가 stdin 을 읽는 중
            ENTER.clear()
            ENTER.wait()
        else:
            input()

    io = SimpleNamespace(side=None, real=real, step=step, phase=run_signal.phase, line=move, joint_to=lambda name: joints[name](),
                           descend=descend, force=force3,
                           open=open_to, close=close, switch_pushed=switch_pushed, wait_key=wait_key,
                           sleep=time.sleep, now=time.monotonic)
    return io


def write_run(out, P, start, result, error):
    """logs/handover_runs.csv 에 한 줄"""
    import datetime
    from labper.robot_common import append_csv, r2
    append_csv("handover_runs.csv", {
        "날짜": datetime.datetime.now().strftime("%Y-%m-%d %H:%M:%S"), "로봇": out.get("mode", ""),
        "결과": result, "오류/중단 내용": error, "가짜 힘": "" if out.get("mode") == "실제" else P["fake"],
        "시작": start,
        "전달 높이 z": P["z"], "그리퍼 방향 yaw": P["yaw"], "통 무게 기준(g)": P["load_g"],
        "놓는 기준 drop": P["drop"], "유지 hold(s)": P["hold"], "기준 Fz(N)": r2(out.get("base_fz")),
        "기다린 시간(s)": r2(out.get("wait_s")), "최대 받친 비율": r2(out.get("max_ratio")),
        "잡은 폭(mm)": r2(out.get("grip_w")), "놓은 폭(mm)": r2(out.get("release_w")),
        "빈 통 받기": (out.get("recv") or {}).get("receive", "" if "recv" not in out else "못 함"),
        "넛지 방식": P.get("nudge", "") if "recv" in out else "", "넛지 힘(N)": r2((out.get("recv") or {}).get("nudge_peak")),
        "받은 폭(mm)": r2((out.get("recv") or {}).get("grip_w")), "잡기 횟수": (out.get("recv") or {}).get("tries", ""),
        "끼우기": (out.get("recv") or {}).get("insert", ""),
        "비튼 횟수": "",                     # 12-17 비틀어 넣기는 뺌. 칸은 예전 기록과 맞추려고 남김
        "들어간 깊이(mm)": " ".join(f"{d:g}" for d in (out.get("recv") or {}).get("attempts", []))})   # 넣을 때마다


def main():
    import rclpy
    from rclpy.signals import SignalHandlerOptions
    import DR_init
    from labper.robot_common import ROBOT_ID, stop_robot
    from labper.run_log import Log

    P, flags = options(sys.argv[1:])
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    node = rclpy.create_node("handover", namespace=ROBOT_ID)
    DR_init.__dsr__node = node
    log = Log("handover")
    out, result, error, code = {}, "오류", "", 1
    try:
        if "take" in flags:
            print(f"빈 통 받기만 시험. 책상 자리 ({P['floor_x']:g}, {P['floor_y']:g}) 를 비워 둘 것 (통을 거기 두고 끝)" if P["put"] == "table"
                  else "빈 통 받고 꽂기만 시험. 받침 (1,3) 을 비워 둘 것" + (" (책상 자리도)" if P["regrip"] else ""), flush=True)
            if P["fake"] != "auto":
                input("그 자리가 비었고 그리퍼가 빈손이면 Enter (바로 움직임, Ctrl+C = 멈춤): ")
        out = run(node, log, P, held="held" in flags, pick="pick" in flags, receive="receive" in flags, empty="take" in flags,
                  fetch="fetch" in flags)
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
        write_run(out, P, ("pick" if "pick" in flags else ("held" if "held" in flags else ("take" if "take" in flags else ""))) + (" receive" if "receive" in flags else "") + (" fetch" if "fetch" in flags else ""), result, error)
        log.close(result)
        rclpy.shutdown()
    sys.exit(code)


if __name__ == "__main__":
    main()
