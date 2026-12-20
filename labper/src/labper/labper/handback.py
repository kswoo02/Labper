# -*- coding: utf-8 -*-
# ============================================================
# handback: 사람에게 통을 건넨 그 자리에서 빈 통을 다시 받아, 섞는 통 자리 (1,3) 고정 받침에 끼움 (2026-12-17 사용자 요청)
#   건네기(handover) 가 그리퍼를 놓은 뒤 물러나지 않고 이어서 부름 (handover receive). full_process 에는 안 넣음 (12-17 사용자: 따로 시험).
#   12-17 사용자: full_process 는 사람에게서 받지 않고 고정 자리의 빈 통을 집어 받침에 넣음 (fetch, 맨 아래). receive 는 handover 단독 실행에만 남음.
#
# [받기] 놓은 뒤 take_s 초 기다림 (사람이 통을 가져감) -> 그리퍼를 open_w 로 벌리고 힘 기준을 잡음
#   -> 사람이 빈 통을 손가락 사이에 넣고 (12-17 부터 테이프 없이 통 윗쪽 반을 쥠) 넛지 -> 그리퍼를 닫아 잡음 -> let_go 초 뒤 손을 뗀 것으로 보고 옮김
#   잡힌 폭이 HELD_W 밖이면 다시 벌리고 넛지를 기다림 (grip_tries 번까지).
#   넛지 방식은 아직 정하지 않음 (사용자) -> nudge= 로 고름. 판단은 NudgeJudge 하나에 모음.
#   넛지 방향 (12-17 사용자): 통은 손가락 사이에 넣기만 하고 안쪽(툴 Z)으로 밀지 않음 -> 옆(가로)으로 밂.
#     그리퍼 안쪽에 그리퍼 안전 스위치가 있어 통을 툴 Z 로 밀어 넣으면 눌려 그리퍼가 잠길 수 있음 (잠기면 그리퍼 전원을 껐다 켜야 함).
#     그래서 힘 차이에서 툴 Z(그리퍼 안쪽) 성분과 위아래(바닥 Z, 건네기의 "받쳐 들면 놓기" 가 보는 힘) 성분을 빼고 남은 가로 힘만 셈
#     (nudge_dir=side). nudge_dir=xy 면 위아래만 뺌, all 이면 다 셈.
#     닫기 직전에 그리퍼 스위치가 눌려 있으면 닫지 않고 "통을 조금 빼 주세요" 하고 다시 넛지를 기다림.
#     tap  : 셈하는 힘(기준값과의 차이)이 nudge_n 이상인 것이 2 번 이상 이어진 뒤 nudge_max 초 안에 절반 아래로 돌아옴
#            (툭 밀었다 뗌). 계속 기대거나 미는 것은 안 셈
#     push : nudge_n 이상이 nudge_hold 초 이어지면 (밀고 있는 동안 바로 잡음)
#     key  : Enter (힘을 안 봄. 처음 시험용)
# [높이] 병에 테이프를 붙여 사람이 늘 같은 높이로 건넴 -> 잡는 Z 는 건네는 자리 Z 그대로 (추후 개선, 사용자)
# [끼우기] 받침 구멍은 사각형: 한 변 65 mm, 깊이 30 mm, 받침 바깥 높이 43 mm (12-17 사용자). 통도 사각형 한 변 63.3 -> 한쪽 빈틈 약 0.85 mm.
#   놓는 자리는 섞는 통을 잡는 BODY_X 그대로 (사용자). 순응제어로 비틀며 넣는 것은 뺌 (12-17 사용자) ->
#   12-17 12:20 사용자: 받으면 먼저 책상 (floor_x, floor_y, 기본 받침 +X 100 mm: 이 자리를 비워 둘 것) 에 세워 놓고, 통 바닥이 책상에 닿은 채로
#   받침에 앉았을 때와 같은 높이 (받침 바닥 두께 HOLDER_H - HOLE_DEPTH 만큼 낮게) 로 다시 잡음 -> 사람이 어디를 쥐었든 높이가 같아짐.
#   12-17 15:10: 그 높이가 관절이 책상에 닿는 높이보다 낮아 FLOOR_SAFE_Z 로 올려 잡음 (통 바닥에서 약 74 mm). 받침에 넣는 높이도 그만큼 올라감.
#   그다음 통 바닥이 구멍 입구 approach mm 위에 오면, 힘을 보며 down_v mm/s 로 똑바로 내려감 (기준과 stop_n N 넘게 차이 나면 멈춤).
#   12-17 16:36 사용자: 받침에 넣을 때 순응제어를 씀 (옆·기울기는 부드럽게, 위아래는 단단히 -> 구멍에 맞춰 밀려 들어가게. 비틀기는 없음).
#     책상에 세울 때는 순응제어 없이. soft=0 이면 예전처럼.
#   멈춘 높이로 들어간 깊이를 봄: in_min mm 이상 들어갔으면 들어간 것.
#   12-17 12:40 사용자: 한 번에 못 넣으면 다시 책상에 세워 다시 잡고 다시 넣음 (retry 번). 다시 넣을 때 바닥 X 로 shift_x mm 옮김 (기본 0: 같은 자리).
#   그래도 안 되면 통을 잡은 채 입구 위에서 멈추고 알림.
#   12-17 12:50 사용자: 최소 궤적. 사람 쪽 -> (관절 이동) 바로 책상 자리 위 -> 책상에 세워 다시 잡음 -> 입구 높이로만 들어
#   바로 옆 받침 입구 위로 (가로 직선) -> 넣기. 다시 넣을 때도 입구 높이로 책상 자리에 가서 다시 잡음 (통 위 LIFT 로 안 올라감).
#   끝나면 받침에 선 통 위로 LEAVE_CLEAR 만큼만 올라가 handover 가 시작좌표로 (받침 (1,3) 의 통을 피하는 길을 출발 전에 검사).
#   12-17 16:57 사용자: 책상에 놓는 과정을 빼고 바로 넣음 -> regrip=0 이 기본 (위의 책상 순서는 regrip=1 일 때만).
#     사람 쪽 -> (관절 이동) 통 위 -> 받침 바로 위 높은 곳 (맨 위를 쥐었어도 통 바닥이 받침보다 위) -> 힘을 보며 입구 높이까지 -> 순응제어로 넣기.
#     입구 높이 전에 닿으면 그리퍼가 통 위쪽을 쥔 것 -> 사람에게 다시 건넴 (rehand 번). 못 넣으면 책상에 안 가고 입구 위로 올라와 밀린 만큼 옮겨 다시 (retry 번).
#     쥔 높이를 재지 않으므로 들어갔는지는 멈춘 Z 로만 봄: 그리퍼가 통 바닥에서 약 54~84 mm 를 쥐었을 때 맞음.
#   12-17 17:07 사용자: 꽂지 말고 책상에 두고 끝 -> put=table 이 기본. 받은 통을 책상 자리 (floor_x, floor_y) 에 힘을 보며 내려놓고 똑바로 올라와 끝.
#     내려가는 끝 (FLOOR_SAFE_Z) 까지 안 닿아도 거기서 놓음 (빈 통, 통 바닥에서 54 mm 위를 쥐었으면 2 cm 안). 받침에 넣는 위의 순서는 put=holder 일 때만.
#     책상의 통은 다음 실행 전에 사람이 치움. 걸레질은 피해 감 (full_process 가 wipe_move.BOTTLES 에 더함).
#   가상 로봇은 힘이 없어 멈추지 않고 끝까지 내려감 (늘 들어간 것으로 봄). 다시 넣기 길은 시험(test_handback)의 흉내로 봄.
# [시험] ROS 없이: cd backend && python3 -m pytest tests/test_handback.py
#   로봇 동작 순서(receive) 도 io(움직이기·힘·그리퍼를 흉내 낸 것)로 돌려 봄. 로봇 쪽 io 는 handover.run 에서 만듦.
# ============================================================
import math
import random
import threading

from labper import settings

G = 9.80665

# --- 받침·통 ---
HOLE_W, HOLE_DEPTH, HOLDER_H = 65.0, 30.0, 43.0   # 받침 사각 구멍 한 변·깊이, 받침 바깥 높이 (mm, 12-17 사용자)
BOTTLE_W = 63.3                                   # 사각 통 한 변

# --- 기본값 (handover 옵션에 합쳐짐) ---
DEFAULTS = {
    "nudge": "tap",       # tap | push | key
    "nudge_dir": "side",  # side: 가로 중 그리퍼 안쪽(툴 Z) 빼고 / xy: 가로 전부 / all: 위아래까지
    "nudge_n": 6.0,       # 넛지로 보는 힘 (N). 기준값과의 차이. 빈 통(80 g) 무게 0.8 N 보다 훨씬 크게
    "nudge_hold": 0.3,    # push: 이만큼(초) 이어지면
    "nudge_max": 1.5,     # tap: 이 안(초)에 다시 떼야 툭 민 것
    "take_s": 2.0,        # 놓은 뒤 사람이 통을 가져갈 시간 (초)
    "open_w": settings.RETURN.RECV_W,      # 빈 통을 받을 때 벌리는 폭 (mm, RG2 최대 110)
    "grip_tries": 3,      # 잡기를 다시 해 보는 횟수
    "let_go": 3.0,        # 잡은 뒤 사람이 손을 뗄 시간 (초)
    "approach": 10.0,     # 끼우기 전 통 바닥과 구멍 입구 사이 (mm)
    "table_v": 15.0,      # 책상에 세울 때 힘을 보며 내려가는 속도 (mm/s). 통 어디를 쥐었든 닿게 거리가 길어 (약 20 cm) 끼울 때보다 빠르게
    "down_v": 8.0,        # 끼울 때·책상에 내려놓을 때 내려가는 속도 (mm/s). 힘은 0.1 초마다 봄 (그사이 0.8 mm)
    "stop_n": 8.0,        # 내려가다 이만큼(N) 힘이 걸리면 멈춤 (기준과의 차이)
    "soft": 1,            # 1: 받침에 넣을 때 순응제어 (12-17 16:36 사용자) / 0: 예전처럼 뻣뻣하게. 책상에 세울 때는 늘 순응제어 없이
    "seat_n": 15.0,       # 순응제어로 넣을 때 멈추는 힘 (N). 8 N 이면 구멍에 맞춰 옆으로 밀릴 틈도 없이 멈춰서 올림 (쥐는 힘 40 N)
    "in_min": 20.0,       # 구멍에 이만큼(mm) 이상 들어갔으면 들어간 것 (구멍 깊이 30)
    # 12-17 17:00 실제 (책상 없이): 처음 꽂힌 자리가 (560.3, -225.9). 16:50~17:02 의 걸린 5 번도 모두 X - 쪽으로 밀림 -> 564.67, -224.7 에서 옮김
    "seat_x": settings.RETURN.SEAT_X,      # 빈 통을 넣는 받침 자리 xy (12-17 12:45 사용자가 펜던트로 맞춘 값). 섞는 통을 잡는 자리 BODY_X 와 2.9, 6.7 mm 다름
    "seat_y": settings.RETURN.SEAT_Y,     # 12-17 16:51 실제: 순응제어로 12 mm 들어간 채 Y 가 -221.91 에서 -2.8 mm 밀려 있었음 -> 그만큼 옮김 (손가락이 닫히는 방향이라 통 가운데가 맞는 축)
                          #   X 는 사람이 통을 그리퍼에 얼마나 깊이 넣었는지에 따라 달라져 그대로 둠 (못 넣으면 밀린 만큼 옮겨 다시)
                          # Z 와 자세는 BODY_X 그대로 (사용자: z 는 지금 방식)
    "rehand": 2,          # 책상에 안 닿으면 (통을 너무 아래 쥠) 사람에게 다시 건네 다시 받는 번수 (12-17 15:50 사용자)
    "retry": 3,           # 못 넣으면 책상에 다시 세워 다시 잡고 다시 넣는 번수 (12-17 사용자)
    "shift_x": 0.0,       # 다시 넣을 때 바닥 X 로 옮기는 양 (mm). 12-17 12:40 부터 기본 0 (책상에서 다시 잡고 같은 자리)
    "put": "table",       # table: 빈 통을 책상 자리에 두고 끝 (12-17 17:07 사용자) / holder: (1,3) 받침에 넣음
    "regrip": 0,          # 0: 책상에 안 놓고 받은 그대로 받침에 넣음 (12-17 16:57 사용자) / 1: 책상에 세워 다시 잡고 넣음 (예전 방식)
    "floor_x": settings.RETURN.FLOOR_X,    # 다시 잡을 책상 자리: 받침 (seat_x, seat_y) 에서 +X 로 100 mm (12-17 15:06 가상 table_spot 으로 고름)
    "floor_y": settings.RETURN.FLOOR_Y,   #   관절이 책상에 안 닿는 것이 첫째, 덜 움직이는 것이 둘째. 받침 -X, +Y 쪽과 (1,2) 등 로봇 가까운 칸은 J3 > 132° 로 못 감.
                          #   (0,3) (717.55, -228.62, 예전 기본) 보다 받침에 53 mm 가까움. 통 둘레와 받침 사이 31 mm. 이 자리를 비워 둘 것
    # 고정 자리의 빈 통을 집어 받침에 넣기 (handover fetch, 12-17 사용자: full_process 는 사람에게서 받지 않고 이것으로)
    "pick_x": settings.RETURN.PICK_X,      # 빈 통을 잡는 TCP 자리 (사용자가 준 값, 자세는 PICK_ROT)
    "pick_y": settings.RETURN.PICK_Y,
    "pick_z": settings.RETURN.PICK_Z,
    "stand": 20.0,        # 빈 통이 서 있는 받침 높이 (mm): 통 바닥이 책상보다 이만큼 위 (사용자: 2 cm)
    "in_x": settings.RETURN.IN_X,       # 집은 통을 넣는 받침 자리 TCP xy. 처음엔 섞는 통을 잡는 BODY_X xy (567.55) 였으나 12-17 18:45 실제:
                          #   통 앞부분이 걸리고 순응제어로 X -2.4, Y +1.0 밀려 들어감 -> 사용자: -X 로 5 mm
                          #   12-17 19:50 실제: X -1.5, Y +1.5 mm 밀려 들어감 -> 사용자: xy 1 mm 씩만 (밀린 쪽으로)
    "in_y": settings.RETURN.IN_Y,
}
PRESS_MM = 2.0           # 내려갈 목표: 앉는 높이보다 이만큼 아래 (닿아서 힘으로 멈추게)
# 12-17 사용자: 테이프 없이 통 윗쪽을 쥐든 아랫쪽을 쥐든 그냥 줌 (통 높이 200 mm).
#   책상에 세울 때 맨 윗쪽을 쥐어도 바닥이 안 닿는 높이에서, 손끝이 책상 바로 위에 올 때까지 힘을 보며 내려감
BOTTLE_H = 200.0         # 빈 통 전체 높이 (사용자)
TABLE_TCP = settings.WIPE.TABLE_Z        # 손끝이 책상에 닿는 TCP Z (wipe_move.TABLE_Z, 사용자가 펜던트로 잰 값). 책상 윗면은 이보다 아래
TABLE_TOP_MARGIN = 10.0  # 힘을 보며 내려가기 시작: TABLE_TCP + BOTTLE_H + 이만큼 (맨 위를 쥐어도 바닥이 책상보다 위)
# 12-17 12:32 실제 로봇: (0,3) 에서 힘을 보며 내려가다 TCP Z 83.6 에서 힘 83.3 N 으로 멈춤. 통이 아니라 로봇 관절이 책상에 닿음 (사용자 확인).
#   12-17 14:41 실제: 끝을 89.6 으로 올렸는데도 TCP 90.3 에서 54 N, 이어 알람 7060 (충돌) 로 꺼짐.
#   12-17 15:06 가상 (table_spot, 실제와 맞춘 모형): 닿는 것은 손목 link_5. (0,3) 에서 TCP 약 87 에서 닿음 (실제 83.6~90 과 맞음).
#   고른 책상 자리 (floor_x, floor_y) 에서 TCP 100 이면 link_5 가 책상에서 15.5 mm, 96 이면 11.8 mm 뜸. 받침 자리는 TCP 95 에서 15.5 mm.
ARM_TABLE_TCP = 83.6     # 관절이 책상에 닿은 TCP Z ((0,3) 에서 실제 로봇이 잰 값, 기록용)
FLOOR_SAFE_Z = 100.0     # 책상 자리에서 TCP 가 내려가는 끝 = 다시 잡는 가장 낮은 높이. 이 아래로는 절대 안 내려감 (관절이 책상에서 15 mm 위)
#   그래서 사람은 통 바닥에서 FLOOR_SAFE_Z - TABLE_TCP (약 74 mm) 보다 위를 쥐어 줘야 책상에 닿음 (통 윗쪽 반을 쥐면 됨).
#   그보다 아래를 쥐면 책상에 안 닿은 채 멈추고 알림 (관절은 안 닿음). floor_x, floor_y 를 바꾸면 table_spot 으로 다시 잴 것 (12-20 지움. 꺼내기: git show 06ed42f~1:labper/src/labper/labper/table_spot.py)
FLOOR = HOLDER_H - HOLE_DEPTH   # 받침 구멍 바닥이 책상보다 높은 양 (13 mm)
# 받침에 선 빈 통 (끝나고 시작좌표로 갈 때 피함, 12-17 사용자). 통은 사각이라 대각 반지름, 위끝은 책상 윗면을 TABLE_TCP 로 넉넉히 봄
SEATED_R = BOTTLE_W / math.sqrt(2.0)               # 44.8 mm
SEATED_TOP_Z = TABLE_TCP + FLOOR + BOTTLE_H        # 238.8
LEAVE_CLEAR = 52.0       # 놓고 나서 TCP 를 받침의 통 위끝보다 이만큼 위로 올림 (손가락 반폭 12 + 떨어질 거리 30 + 10)


def check_options(P):
    """handover.options 에서 부름. 잘못되면 ValueError"""
    if P["nudge"] not in ("tap", "push", "key"):
        raise ValueError("nudge=tap|push|key")
    if not (650.0 <= P["pick_x"] <= 760.0 and -280.0 <= P["pick_y"] <= -150.0 and FLOOR_SAFE_Z <= P["pick_z"] <= 200.0
            and 0.0 <= P["stand"] <= 50.0 and 540.0 <= P["in_x"] <= 590.0 and -250.0 <= P["in_y"] <= -200.0):
        raise ValueError(f"pick_x 650~760, pick_y -280~-150, pick_z {FLOOR_SAFE_Z:g}~200, stand 0~50, in_x 540~590, in_y -250~-200")
    if P["put"] not in ("table", "holder"):
        raise ValueError("put=table|holder")
    if P["nudge_dir"] not in ("side", "xy", "all"):
        raise ValueError("nudge_dir=side|xy|all")
    if not (2.0 <= P["nudge_n"] <= 30.0 and 0.0 <= P["nudge_hold"] <= 3.0 and 0.3 <= P["nudge_max"] <= 5.0
            and 0.0 <= P["take_s"] <= 10.0 and 70.0 <= P["open_w"] <= 110.0 and 1 <= P["grip_tries"] <= 5
            and 0.0 <= P["let_go"] <= 10.0 and 0.0 <= P["approach"] <= 30.0 and 2.0 <= P["down_v"] <= 20.0 and 5.0 <= P["table_v"] <= 25.0
            and 3.0 <= P["stop_n"] <= 20.0 and 3.0 <= P["seat_n"] <= 25.0 and P["soft"] in (0, 1) and 5.0 <= P["in_min"] <= HOLE_DEPTH and -15.0 <= P["shift_x"] <= 15.0 and P["retry"] in (0, 1, 2, 3) and P["rehand"] in (0, 1, 2, 3, 4, 5)
            and 540.0 <= P["seat_x"] <= 590.0 and -250.0 <= P["seat_y"] <= -200.0
            and P["regrip"] in (0, 1) and 400.0 <= P["floor_x"] <= 760.0 and -260.0 <= P["floor_y"] <= 230.0):
        raise ValueError("nudge_n 2~30, nudge_hold 0~3, nudge_max 0.3~5, take_s 0~10, open_w 70~110, grip_tries 1~5, let_go 0~10, "
                         f"approach 0~30, down_v 2~20, table_v 5~25, stop_n 3~20, seat_n 3~25, soft 0|1, in_min 5~{HOLE_DEPTH:g}, shift_x -15~15, retry 0~3, rehand 0~5, regrip 0|1, seat_x 540~590, seat_y -250~-200, "
                         "floor_x 400~760, floor_y -260~230")


# ============================================================
# 넛지 판단
# ============================================================
def vec_gap(f, base):
    """힘 f(XYZ) 와 기준 base 의 차이 크기 (N)"""
    return math.dist(f[:3], base[:3])


def drop_dirs(v, dirs):
    """v 에서 dirs(방향 목록) 성분을 차례로 뺌. dirs 가 서로 수직이 아니어도 되게 그람-슈미트로 먼저 정리"""
    basis = []
    for d in dirs:
        d = list(d[:3])
        for b in basis:
            k = sum(x * y for x, y in zip(d, b))
            d = [x - k * y for x, y in zip(d, b)]
        n = math.sqrt(sum(x * x for x in d))
        if n > 1e-9:
            basis.append([x / n for x in d])
    v = list(v[:3])
    for b in basis:
        k = sum(x * y for x, y in zip(v, b))
        v = [x - k * y for x, y in zip(v, b)]
    return v


def ignore_dirs(mode, tool_z):
    """넛지에서 안 세는 방향. side: 바닥 Z(위아래) + 툴 Z(그리퍼 안쪽) / xy: 바닥 Z / all: 없음"""
    return {"side": [(0.0, 0.0, 1.0), tool_z], "xy": [(0.0, 0.0, 1.0)], "all": []}[mode]


def mean_vec(vals):
    return [sum(v[k] for v in vals) / len(vals) for k in range(3)]


def steady_vec(window, tries=15, tol=0.3):
    """힘이 가라앉을 때까지 window() (XYZ 힘 목록) 를 되풀이. 이어서 잰 두 평균의 차이가 tol(N) 안이면 그 평균, 끝내 안 되면 None"""
    last = None
    for _ in range(tries):
        vals = window()
        if not vals:
            raise RuntimeError("힘 값을 읽지 못함")
        now = mean_vec(vals)
        if last is not None and vec_gap(now, last) <= tol:
            return [(a + b) / 2 for a, b in zip(now, last)]
        last = now
    return None


class NudgeJudge:
    """update(t, f) -> "nudge" / "timeout" (처음 넘었을 때 한 번) / "wait".  f = [Fx, Fy, Fz] (베이스, N)
    tap : need 이상이 min_n 번 이어진 뒤 tap_max 초 안에 need/2 아래로 돌아오면 (떼는 순간 nudge)
    push: need 이상이 hold 초 이어지면"""

    def __init__(self, base, mode="tap", need=6.0, hold=0.3, tap_max=1.5, timeout=60.0, t0=0.0, min_n=2, ignore=()):
        if mode not in ("tap", "push"):
            raise ValueError(f"힘으로 보는 넛지가 아님: {mode}")
        self.base, self.mode, self.need, self.hold, self.tap_max = list(base[:3]), mode, need, hold, tap_max
        self.ignore = list(ignore)            # 안 세는 방향 (drop_dirs)
        self.timeout, self.t0, self.min_n = timeout, t0, min_n
        self.since, self.n, self.timed_out, self.peak = None, 0, False, 0.0

    def size(self, f):
        """셈하는 힘 크기 (N): 기준과의 차이에서 안 세는 방향을 뺀 것"""
        return math.sqrt(sum(v * v for v in drop_dirs([a - b for a, b in zip(f[:3], self.base)], self.ignore)))

    def update(self, t, f):
        d = self.size(f)
        self.peak = max(self.peak, d)
        res = "wait"
        if d >= self.need:
            if self.since is None:
                self.since = t
            self.n += 1
            if self.mode == "push" and self.n >= self.min_n and t - self.since >= self.hold:
                res = "nudge"
        elif self.since is not None and d < self.need / 2:
            if self.mode == "tap" and self.n >= self.min_n and t - self.since <= self.tap_max:
                res = "nudge"
            self.since, self.n = None, 0
        if res == "wait" and not self.timed_out and t - self.t0 >= self.timeout:
            self.timed_out = True
            res = "timeout"
        return res


class FakeNudge:
    """가상 로봇·시험용 가짜 힘 [Fx, Fy, Fz] (N). 기준은 0 (빈 그리퍼). 사람 흉내:
    tap: 0.4 초 동안 툴 쪽으로 8 N 밀었다 뗌 / bump: 0.05 초 튐 (넛지 아님) / lean: 계속 8 N 기댐 / free: 원래대로 /
    bottle: 빈 통 무게가 걸림 (사람이 손을 뗌). 키는 handover 의 가짜 힘 키(l t p d r)와 안 겹치게"""
    KEYS = {"n": "tap", "b": "bump", "w": "lean", "f": "free", "g": "bottle"}

    def __init__(self, push_dir=(1.0, 0.0, 0.0), noise=0.15, seed=None, bottle_g=80.0):
        k = math.sqrt(sum(v * v for v in push_dir)) or 1.0
        self.dir = [v / k for v in push_dir]
        self.noise, self.rand, self.bottle_n = noise, random.Random(seed), bottle_g / 1000.0 * G
        self.events, self.lean, self.load = [], 0.0, 0.0
        self.lock = threading.Lock()

    def put(self, kind, t):
        with self.lock:
            if kind == "lean":
                self.lean = 8.0
            elif kind == "free":
                self.lean = 0.0
            elif kind == "bottle":
                self.load = self.bottle_n
            else:
                self.events.append((t, kind))

    def read(self, t):
        with self.lock:
            push = self.lean
            for t0, kind in self.events:
                if kind == "tap" and t0 <= t < t0 + 0.4:
                    push += 8.0
                if kind == "bump" and t0 <= t < t0 + 0.05:
                    push += 8.0
            load = self.load
        f = [push * v + self.rand.gauss(0.0, self.noise) for v in self.dir]
        f[2] -= load
        return f


AUTO_PLAN = [(3.0, "bump"), (4.5, "lean"), (7.0, "free"), (8.5, "tap")]   # 가상 fake=auto: (힘을 처음 읽은 뒤 초, 흉내). tap 만 넛지.
                                                                          # 3 초 전은 기준 잡기 (0.8 초씩 두 번 재서 같아야 함)




# ============================================================
# 끼우기 자세와 판단
# ============================================================
def insert_heights(seat_z, depth=HOLE_DEPTH, approach=DEFAULTS["approach"]):
    """(끼우기 시작 Z, 앉은 Z). 통 바닥이 구멍 입구 approach mm 위에 오는 TCP Z"""
    return seat_z + depth + approach, seat_z


def depth_in(z, seat_z, depth=HOLE_DEPTH):
    """TCP 가 z 에서 멈췄을 때 통 바닥이 구멍 입구에서 들어간 깊이 (mm)"""
    return max(0.0, seat_z + depth - z)


def with_z(pose, z, dx=0.0, dy=0.0, xy=None):
    """pose 의 자세 그대로, 위치만 (xy 또는 pose 의 xy + dx, dy, z)"""
    x, y = xy if xy is not None else (pose[0] + dx, pose[1] + dy)
    return [x, y, z] + list(pose[3:6])


def place_poses(seat, P):
    """끼우기·다시 넣기·책상에서 다시 잡기에 쓰는 자세 (dict). handover 의 출발 전 경로 검사도 이것을 씀
    up_z: 통 위 LIFT 높이 (handover 가 넣음)"""
    # 다시 잡는 높이: 받침에 앉았을 때와 같은 높이 (seat[2] - FLOOR) 가 관절이 책상에 닿는 높이보다 낮으면 FLOOR_SAFE_Z 로 올려 잡음.
    # 그러면 통 바닥에서 더 위를 쥔 것이라 받침에 앉았을 때 TCP 도 그만큼 높음 (seat2_z = grip_z + FLOOR)
    grip_z = max(seat[2] - FLOOR, FLOOR_SAFE_Z)
    start2_z, seat2_z = insert_heights(grip_z + FLOOR, HOLE_DEPTH, P["approach"])     # 책상에서 다시 잡은 뒤 넣는 높이
    start_z, seat_z = start2_z, seat2_z                                              # 첫 번째 넣기
    # 책상에서 다시 안 잡으면 쥔 높이가 사람마다 다름: 조금 아래를 쥐었어도 바닥까지 가게, 섞는 통을 잡는 높이까지 더 내려감
    down_z = (seat_z if P["regrip"] else min(seat_z, seat[2])) - PRESS_MM
    fxy = (P["floor_x"], P["floor_y"])
    return {
        "start": with_z(seat, start_z), "down": with_z(seat, down_z),
        "high": with_z(seat, max(start_z, TABLE_TCP + HOLDER_H + BOTTLE_H + TABLE_TOP_MARGIN)),   # 맨 위를 쥐었어도 통 바닥이 받침 윗면보다 위
        "start2": with_z(seat, start2_z, dx=P["shift_x"]), "down2": with_z(seat, seat2_z - PRESS_MM, dx=P["shift_x"]),
        "floor_start": with_z(seat, max(grip_z, TABLE_TCP + BOTTLE_H + TABLE_TOP_MARGIN), xy=fxy),   # 어디를 쥐었든 바닥이 책상보다 위
        "floor_down": with_z(seat, FLOOR_SAFE_Z, xy=fxy),                                           # 관절이 책상에 안 닿는 데까지만
        "floor_grip": with_z(seat, grip_z, xy=fxy),
        "floor_hi": with_z(seat, start2_z, xy=fxy),           # 책상 자리에서 구멍 입구 높이: 다시 잡은 뒤 이 높이로 받침까지 가로로 감
        "release": with_z(seat, FLOOR_SAFE_Z, xy=fxy) if P["put"] == "table" else with_z(seat, down_z),       # 그리퍼를 놓는 곳 (가장 낮을 때)
        # 놓은 뒤 올라가는 곳: 놓은 통 위끝보다 LEAVE_CLEAR 위 (여기서 시작좌표로)
        "leave": (with_z(seat, TABLE_TCP + BOTTLE_H + LEAVE_CLEAR, xy=fxy) if P["put"] == "table"
                  else with_z(seat, SEATED_TOP_Z + LEAVE_CLEAR)),
        "seat_z": seat_z, "seat2_z": seat2_z,
    }


# ============================================================
# 동작 순서 (로봇 쪽은 io 로 받음: handover.run 이 만들고, 시험은 흉내 낸 io 를 줌)
# ============================================================
class RobotIO:
    """receive 가 쓰는 것 (handover.run 이 채움). 시험에서는 이 이름대로 흉내 냄
    real               실제 로봇이면 True
    step(name, fn)     단계 하나 (화면·기록)
    phase(text)        웹 화면에 보일 글
    joint_to(name)     출발 전에 검사해 둔 길로 이동 ("up": 통 위 LIFT, "table": 책상 자리 위 floor_start)
    line(pose, kind)   직선 이동 (멈출 때까지). kind: hand_slow / hand (사람 옆, 건네기 속도 그대로), carry (통 든 이동),
                       near (자리 가까이), lift (들기), free (빈손), slow.
                       open_slow / open_free: 그리퍼를 벌린 채 (통을 쥐었는지 안 봄)
    descend(pose, stop_n, v=None, soft=False)  soft: 순응제어 (옆으로 부드럽게). 힘을 보며 v (없으면 down_v) mm/s 로 똑바로 내려감. 힘이 stop_n 넘게 걸리면 멈춤 -> (멈춘 Z, 힘으로 멈췄나)
    force()            [Fx, Fy, Fz] (베이스, N). 못 읽으면 None
    open(w)            그리퍼를 w mm 로 벌림
    close()            그리퍼를 닫고 (폭 mm, 잡음 표시) 를 돌려줌
    side               순응제어로 끝난 자리가 목표와 옆으로 다른 양 (바닥 X, Y mm). 안 썼으면 None
    switch_pushed()    그리퍼 안전 스위치가 눌려 있으면 True (잠기기 전 단계. 잠겼으면 오류)
    wait_key()         Enter 를 기다림 (nudge=key)
    sleep(s), now()"""


class TableMiss(RuntimeError):
    """책상 자리에서 FLOOR_SAFE_Z 까지 내려가도 통 바닥이 책상에 안 닿음 (사람이 통을 너무 아래 쥠). 통은 잡은 채"""


def receive(io, P, poses, held_w=(40.0, 90.0), out=None):
    """건네는 자리(그리퍼를 놓은 직후)에서 빈 통을 받아 (1,3) 받침에 끼우고, 받침의 통 위 leave 에서 끝남.
    poses: "hand" (건네는 자리), "back" (거둬들이는 점 = 건네는 자세로 그리퍼 뒤 NEAR mm), "up" (통 위 LIFT), "seat" (받침 자리) (posx)
           "leave": 끝나고 올라갈 곳 (없으면 받침의 통 위 LEAVE_CLEAR)
           "tool_z": 건네는 자세에서 그리퍼가 보는 방향 (바닥 좌표 단위 벡터, 넛지에서 뺌). 없으면 hand 자세에서 구함
    out: 기록할 값을 채울 dict. 끝나면 out 을 돌려줌
    12-17 15:50 사용자: 책상에 안 닿으면 (너무 아래 쥠) 들어 올려 사람 쪽으로 다시 내밀고, 사람이 통을 잡고 옆으로 툭 밀면 놓음.
      사람이 통을 빼서 윗쪽 반을 다시 쥐어 넣고 툭 밀면 다시 잡아 처음부터 (rehand 번까지). 웹에도 띄움
      다시 건네는 길은 받은 길 (사람 쪽 -> 책상 자리 위) 을 거꾸로 감 (handover 가 출발 전에 검사한 길)"""
    out = {} if out is None else out
    tool_z = poses.get("tool_z") or tool_z_of(poses["hand"])
    ignore = ignore_dirs(P["nudge_dir"], tool_z)

    io.step(f"사람이 통을 가져가기를 기다림 ({P['take_s']:g} 초)", lambda: io.sleep(P["take_s"]))
    io.step(f"빈 통을 받으려고 그리퍼를 {P['open_w']:g} mm 로 벌림", lambda: io.open(P["open_w"]))

    def wait_nudge(say="빈 통 윗쪽 반을 쥐어 손가락 사이에 넣고"):
        if P["nudge"] == "key":
            io.phase(f"handover {say} Enter")
            print(f"   >> {say} Enter", flush=True)
            io.wait_key()
            out["nudge_peak"] = None
            return
        io.sleep(0.5)

        def window():
            vals = []
            for _ in range(8):
                f = io.force()
                if f is not None:
                    vals.append(f)
                io.sleep(0.1)
            return vals
        base = steady_vec(window)
        if base is None:
            raise RuntimeError("힘 값이 가라앉지 않아 받지 않음: 그리퍼에 손을 대고 있지 않았는지 확인")
        io.phase(f"handover {say} 옆으로 툭 밀어 주세요")
        how = "툭 밀었다 떼면" if P["nudge"] == "tap" else f"{P['nudge_hold']:g} 초 밀고 있으면"
        where = {"side": "옆(좌우)으로", "xy": "가로로", "all": ""}[P["nudge_dir"]]
        print(f"   >> {say} (안쪽으로 밀지 말 것) {where} {how} 넛지 "
              f"(기준과 {P['nudge_n']:g} N 이상 차이)", flush=True)
        judge = NudgeJudge(base, P["nudge"], P["nudge_n"], P["nudge_hold"], P["nudge_max"], timeout=60.0, t0=io.now(),
                           ignore=ignore)
        last = -1.0
        while True:
            f = io.force()
            if f is not None:
                t = io.now()
                res = judge.update(t, f)
                if t - last >= 1.0:
                    last = t
                    print(f"   힘 차이 {judge.size(f):5.1f} N (셈하는 방향)", flush=True)
                if res == "nudge":
                    out["nudge_peak"] = judge.peak
                    print(f"   넛지 ({judge.peak:.1f} N)", flush=True)
                    return
                if res == "timeout":
                    print("   !! 60 초 동안 넛지가 없음: 계속 기다림 (Ctrl+C 로 끝냄)", flush=True)
            io.sleep(0.1)

    out["switch"] = 0
    out["rehand"] = 0
    pp = place_poses(poses["seat"], P)
    while True:
        take(io, P, out, held_w, wait_nudge)
        try:
            to_table_and_in(io, P, poses, pp, out)
            break
        except TableMiss:
            if out.get("attempts") or out["rehand"] >= P["rehand"]:   # 넣다가 다시 잡을 때 (로봇이 쥔 높이) 는 다시 건네지 않음
                raise
            out["rehand"] += 1
            give_back(io, P, poses, pp, out, wait_nudge)
    io.step("그리퍼 놓기", lambda: io.open(min(110.0, out["grip_w"] + 10.0)))

    end = poses.get("leave") or pp["leave"]            # handover 가 다음이 걸레질이면 더 높은 곳(섞기 끝 자리)을 줌

    def leave():
        if P["put"] == "table":
            io.line(pp["leave"], "open_slow")                                            # 놓은 자리에서 똑바로 위로
            if end != pp["leave"]:
                io.line(end, "open_free")
            return
        mid = out.get("seat_at", pp["seat_z"]) + NEAR_UP
        if end[2] > mid:
            io.line(with_z(poses["seat"], mid, xy=out.get("seat_xy")), "open_slow")      # 꽂은 자리에서 똑바로 위로
            io.line(end, "open_free")
        else:
            io.line(end, "open_slow")
    io.step(f"놓은 통 위로 올라가기 (TCP Z {end[2]:.0f})", leave)
    out["receive"] = "완료"
    return out


def take(io, P, out, held_w, wait_nudge):
    """넛지를 받아 빈 통을 잡고, 사람이 손을 떼기를 기다림"""
    for k in range(1, int(P["grip_tries"]) + 1):
        io.step(f"넛지를 기다림 ({k}/{int(P['grip_tries'])})" + (f" (다시 받기 {out['rehand']}번째)" if out["rehand"] else ""), wait_nudge)
        if io.switch_pushed():                          # 통이 그리퍼 안쪽 스위치를 누르고 있음: 닫지 않음
            out["switch"] += 1
            io.phase("handover 통을 조금 빼 주세요 (그리퍼 안쪽에 닿음)")
            print("   !! 그리퍼 안쪽 스위치가 눌려 있음: 닫지 않음. 통을 손가락 끝 쪽으로 조금 빼고 다시 넛지", flush=True)
            continue
        res = {}
        io.step("빈 통 잡기", lambda: res.update(zip(("w", "ok"), io.close())))
        out["grip_w"] = res["w"]
        if res["ok"] and held_w[0] <= res["w"] <= held_w[1]:
            print(f"   잡음: 폭 {res['w']:.1f} mm", flush=True)
            break
        print(f"   !! 통을 못 잡음 (폭 {res['w']:.1f} mm, 정상 {held_w[0]:g}~{held_w[1]:g}) -> 다시 벌림", flush=True)
        io.open(P["open_w"])
    else:
        raise RuntimeError(f"빈 통을 {int(P['grip_tries'])} 번 다 못 잡음: 그리퍼는 벌린 채")
    out["tries"] = k

    def let_go():
        io.phase("handover 통에서 손을 떼세요")
        for n in range(int(math.ceil(P["let_go"])), 0, -1):
            print(f"   !! 통에서 손을 떼세요: {n} 초 뒤 옮김", flush=True)
            io.sleep(1.0)
    io.step("사람이 손을 떼기를 기다림", let_go)


def to_table_and_in(io, P, poses, pp, out):
    """받은 통을 들고 사람 쪽에서 거둬들여 (책상에서 다시 잡고) 받침에 넣음. 책상에 안 닿으면 TableMiss"""
    io.step("받은 통을 들고 사람 쪽에서 천천히 거둬들이기", lambda: io.line(poses["back"], "hand_slow"))
    if P["put"] == "table":
        io.step(f"관절 이동: 바로 책상 자리 ({P['floor_x']:g}, {P['floor_y']:g}) 위로", lambda: io.joint_to("table"))
        io.step("힘을 보며 책상에 내려놓기", lambda: set_on_table(io, P, pp, out))
        return
    if P["regrip"]:
        io.step(f"관절 이동: 바로 책상 자리 ({P['floor_x']:g}, {P['floor_y']:g}) 위로", lambda: io.joint_to("table"))
    else:
        io.step("관절 이동: 바로 통 자리 위로", lambda: io.joint_to("up"))
        io.step("받침 바로 위 높은 곳으로", lambda: io.line(pp["high"], "near"))
        io.step("힘을 보며 구멍 입구 높이까지 내려가기", lambda: to_rim(io, P, pp, out))
    put_in(io, P, pp, out)


def set_on_table(io, P, pp, out):
    """책상에 두고 끝낼 때: 힘을 보며 내려감. 끝 높이까지 안 닿아도 거기서 놓음 (관절이 책상에 닿아 더는 못 내려감)"""
    z, hit = io.descend(pp["floor_down"], P["stop_n"], P["table_v"])
    out["table_off"] = round(z - pp["floor_down"][2], 1)
    out["insert"] = "책상에 둠" if hit or not io.real else "책상에 둠 (안 닿은 채 놓음)"
    print(f"   {'책상에 닿음' if hit else '내려가는 끝까지 감 (책상에 닿은 힘은 없음)'}: TCP Z {z:.1f} -> 여기서 놓음", flush=True)


def to_rim(io, P, pp, out):
    """책상에서 다시 잡지 않을 때: high 에서 넣기 시작 높이까지 힘을 보며 내려감. 그 전에 닿으면 그리퍼가 통 위쪽을 쥔 것 -> TableMiss"""
    z, hit = io.descend(pp["start"], P["stop_n"], P["table_v"])
    if hit:
        out["insert"] = "너무 위를 쥠"
        raise TableMiss(f"넣기 시작 높이 (TCP Z {pp['start'][2]:.0f}) 전에 Z {z:.1f} 에서 통이 받침에 닿음: 그리퍼가 통 위쪽을 쥠. 통을 잡은 채 멈춤")


def give_back(io, P, poses, pp, out, wait_nudge):
    """책상에 안 닿은 (regrip=0 이면 너무 위쪽을 쥔) 통을 들고 사람 쪽으로 다시 내밀고, 사람이 잡고 툭 밀면 놓음 (그다음 receive 가 다시 받음)"""
    n = out["rehand"]
    if P["regrip"]:
        io.phase("handover 통을 너무 아래 쥐어 책상에 안 닿음: 다시 건넵니다")
        print(f"   !! 통 바닥이 책상에 안 닿음 (너무 아래를 쥠): 사람에게 다시 건넴 ({n}/{P['rehand']})", flush=True)
    else:
        io.phase("handover 통을 다시 건넵니다")
        print(f"   !! 그리퍼가 통 위쪽을 쥠: 사람에게 다시 건넴 ({n}/{P['rehand']})", flush=True)
    io.step("다시 건네려고 들기", lambda: io.line(pp["floor_start"] if P["regrip"] else poses["up"], "lift"))      # 이름에 '책상·받침' 을 안 씀 (웹이 단계를 이름으로 가림)
    io.step("관절 이동: 다시 사람 쪽으로 (받은 길 거꾸로)", lambda: io.joint_to("back"))
    io.step("천천히 내밀기", lambda: io.line(poses["hand"], "hand_slow"))
    io.step("통을 잡고 툭 밀면 놓음", lambda: wait_nudge("통을 잡고"))
    io.step("그리퍼 벌려 통 돌려주기", lambda: io.open(P["open_w"]))
    io.phase("handover 통을 빼서 윗쪽 반을 다시 쥐어 넣어 주세요" if P["regrip"] else "handover 통을 빼서 더 높이 들어 넣어 주세요")
    io.step(f"사람이 통을 빼기를 기다림 ({P['take_s']:g} 초)", lambda: io.sleep(P["take_s"]))


LEARN_MIN = 3.0          # 이만큼(mm) 넘게 들어갔다 걸렸으면, 순응제어로 밀린 만큼 자리를 옮겨 다시 넣음 (12-17 16:51)
OFF_X, OFF_Y = (-5.0, 5.0), (-5.0, 5.0)      # 다시 넣을 때 옮길 수 있는 범위 (mm). handover 가 출발 전에 이 끝까지 길을 검사
BACK_OFF = 4.0           # 책상에서 다시 잡기 전에 통이 그리퍼 안쪽 스위치를 누르고 있으면 그리퍼를 이만큼(mm) 뒤로 뺌 (바닥 X -)
AGAIN_TOL = 1.0          # 다시 세울 때 다시 잡은 높이와 이만큼(mm) 안이면 책상에 선 것으로 봄
NEAR_UP = settings.RETURN.NEAR_UP


def regrip_on_table(io, P, pp, out, to, again=False):
    """책상 자리 위(floor_start, 또는 다시 넣을 때 floor_hi)에서: 힘을 보며 통을 책상에 세워 놓고, 받침에 앉았을 때와 같은 높이로
    다시 잡아, 구멍 입구 높이로만 들어 받침 입구 위 to 로 가로로 감.
    again: 이미 floor_grip 높이로 다시 잡은 통 (다시 넣을 때). 바닥이 바로 그 높이에서 닿으므로 힘이 안 느껴져도 거기까지 갔으면 세운 것으로 봄"""
    def on_table():
        z, hit = io.descend(pp["floor_down"], P["stop_n"], P["table_v"])
        off = z - pp["floor_grip"][2]
        out["table_off"] = round(off, 1)
        print(f"   책상에 닿은 TCP Z {z:.1f} (다시 잡는 높이 {pp['floor_grip'][2]:.1f}): 처음 쥔 자리가 다시 잡을 자리보다 "
              f"{abs(off):.0f} mm {'위' if off > 0 else '아래'}" + ("" if hit else " (힘으로 멈추지 않음)"), flush=True)
        stood = again and abs(off) <= AGAIN_TOL               # 12-17 16:31: 끝 높이와 닿는 높이가 같아 (Z 100) 힘을 못 느끼고 멈췄음
        if stood and not hit:
            print("   앞에서 이 높이로 다시 잡은 통이라 책상에 선 것으로 봄", flush=True)
        if io.real and not hit and not stood:                                   # 닿지 않았는데 벌리면 통이 떨어짐
            out["insert"] = "책상에 안 닿음"
            raise TableMiss(f"책상에 닿지 않음 (관절이 책상에 닿기 전 TCP Z {pp['floor_down'][2]:.1f} 까지 내려가도): 통을 잡은 채 멈춤. "
                               "통을 다시 잡는 높이보다 아래를 쥐었는지 볼 것 (통 윗쪽 반을 쥐어 줄 것)")
    io.step("힘을 보며 책상에 세워 놓기", on_table)
    io.step("그리퍼 놓기 (책상에 세움)", lambda: io.open(min(110.0, out["grip_w"] + 10.0)))
    io.step("받침에 앉았을 때와 같은 높이로 옮기기", lambda: io.line(pp["floor_grip"], "open_slow"))
    back = 0.0
    if io.switch_pushed():                                        # 12-17 16:51: 눌린 채 닫으려다 안전장치로 멈춤
        back = -BACK_OFF
        out["off"][0] = min(max(out["off"][0] + back, OFF_X[0]), OFF_X[1])      # 그만큼 통을 손가락 끝 쪽으로 쥐므로 꽂는 자리도 옮김
        print(f"   통이 그리퍼 안쪽 스위치를 누름: 그리퍼를 뒤로 {BACK_OFF:g} mm 빼고 잡음", flush=True)
        io.step("그리퍼를 조금 뒤로 빼기", lambda: io.line(with_z(pp["floor_grip"], pp["floor_grip"][2], dx=back), "open_slow"))
        if io.switch_pushed():
            out["insert"] = "다시 잡기 실패"
            raise RuntimeError("뒤로 빼도 그리퍼 안쪽 스위치가 눌려 있음: 닫지 않고 멈춤. 통은 책상에 있음 (통을 덜 깊이 넣어 줄 것)")
    res = {}
    io.step("다시 잡기", lambda: res.update(zip(("w", "ok"), io.close())))
    if not (res["ok"] and 40.0 <= res["w"] <= 90.0):
        io.open(P["open_w"])
        out["insert"] = "다시 잡기 실패"
        raise RuntimeError(f"책상에서 다시 잡지 못함 (폭 {res['w']:.1f} mm): 그리퍼를 벌림. 통은 책상 ({P['floor_x']:g}, {P['floor_y']:g}) 에 있음")
    out["grip_w"] = res["w"]
    print(f"   다시 잡음: 폭 {res['w']:.1f} mm", flush=True)
    io.step(f"구멍 입구 높이로 들기 (TCP Z {pp['floor_hi'][2]:.0f})", lambda: io.line(with_z(pp["floor_hi"], pp["floor_hi"][2], dx=back), "lift"))
    io.step("옆 받침 입구 위로", lambda: io.line(moved(to, out["off"]), "near"))


def moved(pose, off):
    """pose 를 바닥 X, Y 로 off 만큼 옮긴 것"""
    return with_z(pose, pose[2], dx=off[0], dy=off[1])


def learn(off, side):
    """지금까지 옮긴 양 off 에 순응제어로 밀린 양 side (목표와의 차이) 를 더함. OFF_X, OFF_Y 안으로"""
    return [min(max(o + s, lo), hi) for o, s, (lo, hi) in zip(off, side, (OFF_X, OFF_Y))]


def put_in(io, P, pp, out):
    """regrip 이면 책상 자리 위(floor_start)에서, 아니면 구멍 입구 위(start)에서 시작: (책상에서 다시 잡고) 힘을 보며 내려가 끼움.
    regrip=0: 안 되면 입구 위로 올라와 밀린 만큼 옮긴 자리에 retry 번까지 다시 넣음 (책상에 안 감).
    regrip=1: 안 되면 retry 번까지: 입구 높이로 책상 자리에 가 다시 세워 다시 잡고 (바닥 X 로 shift_x 옮긴 자리에) 다시 넣음"""
    out["attempts"], out["off"] = [], [0.0, 0.0]
    if P["regrip"]:
        regrip_on_table(io, P, pp, out, pp["start"])

    def go_down(target, what, seat_z):
        r = {}
        out["seat_at"] = seat_z
        target = moved(target, out["off"])

        def act():
            z, hit = io.descend(target, P["seat_n"], soft=True) if P["soft"] else io.descend(target, P["stop_n"])
            d = depth_in(z, seat_z)
            r.update(z=z, hit=hit, depth=d, ok=d >= P["in_min"])
            print(f"   멈춘 Z {z:.1f} (앉는 Z {seat_z:.1f}), 들어간 깊이 {d:.0f} mm "
                  + ("-> 들어감" if r["ok"] else f"-> 안 들어감 ({P['in_min']:g} mm 미만)"), flush=True)
        io.step(what, act)
        out["attempts"].append(round(r["depth"], 1))
        side = getattr(io, "side", None) if P["soft"] else None
        out["seat_xy"] = moved(target, side or (0.0, 0.0))[:2]
        if not r["ok"] and side and r["depth"] >= LEARN_MIN:
            out["off"] = learn(out["off"], side)
            print(f"   밀린 만큼 꽂는 자리를 옮김: 처음보다 X {out['off'][0]:+.1f}, Y {out['off'][1]:+.1f} mm", flush=True)
        return r["ok"]

    if go_down(pp["down"], "힘을 보며 똑바로 내려가 받침에 넣기", pp["seat_z"]):
        out["insert"] = "1번에"
        return
    shift = f" (바닥 X {P['shift_x']:+g} mm)" if P["shift_x"] else ""
    top = pp["start"]
    for k in range(P["retry"]):
        io.step("입구 위로 올라가기", lambda t=top: io.line(t, "slow"))
        if not P["regrip"]:
            top = moved(with_z(pp["start"], pp["start"][2], dx=P["shift_x"]), out["off"])
            io.step("옮긴 자리 입구 위로", lambda t=top: io.line(t, "slow"))
            if go_down(with_z(pp["down"], pp["down"][2], dx=P["shift_x"]), f"받침에 다시 넣기 ({k + 2}번째){shift}", pp["seat_z"]):
                out["insert"] = f"{k + 2}번째"
                return
            continue
        io.step("입구 높이로 책상 자리 위로", lambda: io.line(pp["floor_hi"], "near"))
        regrip_on_table(io, P, pp, out, pp["start2"], again=True)
        top = moved(pp["start2"], out["off"])
        if go_down(pp["down2"], f"책상에서 다시 잡아 다시 넣기 ({k + 2}번째){shift}", pp["seat2_z"]):
            out["insert"] = f"다시 잡아 {k + 2}번째"
            return
    io.step("입구 위로 올라가기", lambda: io.line(top, "slow"))
    out["insert"] = "못 넣음"
    raise RuntimeError(f"받침에 넣지 못함 ({P['retry'] + 1} 번): 통은 잡은 채 입구 위에 멈춤. 통이 받침 위에 얹혔는지 구멍에 들어갔는지 보고 알릴 것")


def tool_z_of(pose):
    """posx (ZYZ deg) 의 툴 Z 방향 (바닥 좌표)"""
    a, b = math.radians(pose[3]), math.radians(pose[4])
    return [math.cos(a) * math.sin(b), math.sin(a) * math.sin(b), math.cos(b)]


# ============================================================
# 고정 자리의 빈 통을 집어 받침에 넣기 (handover fetch, 2026-12-17 사용자)
#   full_process: 사람에게 섞은 통을 건넨 뒤 빈 통을 사람에게서 받지 않고, 정해진 자리 (pick_x, pick_y) 의
#   stand mm (2 cm) 받침 위에 선 빈 통을 TCP Z pick_z, 자세 PICK_ROT 로 잡아 (1,3) 받침 (in_x, in_y) 에 넣음.
#   잡는 높이가 늘 같아 (통 바닥에서 pick_z - stand - TABLE_TCP mm) 받침에 앉는 TCP Z 를 미리 앎: pick_z - stand + FLOOR.
#   넣기는 put_in 그대로 (힘을 보며 내려가고 순응제어, 못 넣으면 입구 위로 올라와 밀린 만큼 옮겨 retry 번 다시).
#   자세는 잡을 때 그대로 두고 옮김 (통이 서 있던 대로 곧게 내려감).
#   웹은 단계 이름으로 건네기 세부 칸을 고름 (frontend/app.js): 이름에 '빈 통·넛지·손을 떼·거둬들이' 를 쓰면 "빈 통을 건네 주세요" 창이 뜸 -> 안 씀.
#   첫 단계 이름에 '받침' 이 있어 웹은 마지막 칸에 머묾.
# ============================================================
PICK_ROT = settings.RETURN.PICK_ROT
PICK_ABOVE = settings.RETURN.PICK_ABOVE
OPEN_W = settings.RETURN.OPEN_W
FETCH_UP = settings.RETURN.FETCH_UP


def fetch_poses(P):
    """고정 자리 집기·받침에 넣기 자세 (dict). put_in 에 그대로 줄 수 있게 start·down·seat_z 이름을 같게 씀"""
    pick = [P["pick_x"], P["pick_y"], P["pick_z"]] + PICK_ROT
    seat_z = P["pick_z"] - P["stand"] + FLOOR                 # 같은 높이를 쥔 채 받침 구멍 바닥에 앉을 때 TCP Z
    seat = [P["in_x"], P["in_y"], seat_z] + PICK_ROT
    start_z, _ = insert_heights(seat_z, HOLE_DEPTH, P["approach"])
    carry_z = start_z + FETCH_UP
    down = with_z(seat, seat_z - PRESS_MM)
    return {
        "pick": pick, "pick_above": with_z(pick, pick[2] + PICK_ABOVE), "pick_near": with_z(pick, pick[2] + NEAR_UP),
        "pick_up": with_z(pick, carry_z), "seat_up": with_z(seat, carry_z),
        "start": with_z(seat, start_z), "down": down, "release": down,
        "leave": with_z(seat, SEATED_TOP_Z + LEAVE_CLEAR), "seat": seat,
        "seat_z": seat_z, "seat2_z": seat_z, "hang": P["pick_z"] - P["stand"] - TABLE_TCP,   # 통이 TCP 아래로 매달린 길이
    }


def fetch(io, P, fp, held_w=(40.0, 90.0), out=None):
    """그리퍼가 비어 있는 채로 (건네고 물러난 뒤) 부름: 고정 자리 위로 관절 이동 -> 벌리고 내려가 잡기 -> 들어 받침 입구 위로
    -> put_in -> 놓고 받침의 통 위로. fp: fetch_poses() (+ "end": 끝나고 갈 곳, 없으면 fp["leave"])"""
    out = {} if out is None else out
    P = dict(P, regrip=0)                                   # put_in: 못 넣으면 책상에 안 가고 입구 위에서 옮겨 다시
    io.step(f"관절 이동: 받침에 넣을 통 위로 ({P['pick_x']:g}, {P['pick_y']:g})", lambda: io.joint_to("pick"))
    io.step(f"그리퍼 {OPEN_W:g} mm 로 벌리기", lambda: io.open(OPEN_W))
    io.step(f"똑바로 내려가 잡는 높이로 (TCP Z {P['pick_z']:g})",
            lambda: (io.line(fp["pick_near"], "open_free"), io.line(fp["pick"], "open_near")))
    res = {}
    io.step("통 잡기", lambda: res.update(zip(("w", "ok"), io.close())))
    out["grip_w"] = res["w"]
    if not (res["ok"] and held_w[0] <= res["w"] <= held_w[1]):
        io.open(OPEN_W)
        out["insert"] = "못 잡음"
        raise RuntimeError(f"고정 자리 ({P['pick_x']:g}, {P['pick_y']:g}) 의 통을 잡지 못함 (폭 {res['w']:.1f} mm, 정상 {held_w[0]:g}~{held_w[1]:g}): "
                           "그리퍼를 벌림. 통이 그 자리 2 cm 받침 위에 있는지 볼 것")
    print(f"   잡음: 폭 {res['w']:.1f} mm", flush=True)
    io.step(f"똑바로 들기 (TCP Z {fp['pick_up'][2]:.0f})", lambda: io.line(fp["pick_up"], "lift"))
    io.step("받침 입구 위로 옮기기", lambda: io.line(fp["seat_up"], "carry"))
    io.step(f"구멍 입구 {P['approach']:g} mm 위까지", lambda: io.line(fp["start"], "near"))
    put_in(io, P, fp, out)
    io.step("그리퍼 놓기", lambda: io.open(min(110.0, out["grip_w"] + 10.0)))
    end = fp.get("end") or fp["leave"]

    def leave():
        mid = out.get("seat_at", fp["seat_z"]) + NEAR_UP
        if end[2] > mid:
            io.line(with_z(fp["seat"], mid, xy=out.get("seat_xy")), "open_slow")      # 꽂은 자리에서 똑바로 위로
            io.line(end, "open_free")
        else:
            io.line(end, "open_slow")
    io.step(f"놓은 통 위로 올라가기 (TCP Z {end[2]:.0f})", leave)
    out["receive"] = "고정 자리에서 집어 넣음"
    return out
