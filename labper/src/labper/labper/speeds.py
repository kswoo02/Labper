# -*- coding: utf-8 -*-
"""지금 실행의 이동 속도를 모은 곳 (2026-12-20). 처음 값은 settings 이고, speed= 옵션(full_fast 는 늘)이 raise_to 로 올림.

각 단계는 움직일 때 여기 값을 읽는다: pour_move 는 POUR, shake_move 는 SHAKE, lid_open·lid_close 는 LID_OPEN·LID_CLOSE, wipe_move 는 WIPE.
걸레질의 관절 이동과 건네기의 느린 속도는 POUR 값을 같이 쓴다.
실행 중에 속도를 바꾸는 곳은 raise_to 하나뿐이고, 작업이 끝나면 job_worker 가 처음 값으로 되돌린다.
붓기·무게 재기·뚜껑 돌리기·닿을 때까지 내려가기 속도는 바뀌지 않으므로 여기 없다 (settings)."""
from labper import settings


class Speed(dict):
    """V.SLOW 처럼 읽는 속도 묶음. 없는 이름을 쓰면 오류 (잘못 적은 것)"""

    def __getattr__(self, name):
        try:
            return self[name]
        except KeyError:
            raise AttributeError(f"없는 속도 이름: {name}") from None

    def __setattr__(self, name, value):
        if name not in self:
            raise AttributeError(f"없는 속도 이름: {name}")
        self[name] = value


def _first(s, **more):
    """VEL_J, ACC_J: 물건을 들었을 때 관절 (deg/s, deg/s²). FAST, SLOW: 직선 이동과 자리 가까이 (mm/s).
    FREE_J, FREE_LINE: 빈손 이동. 물건을 들었을 때·자리에 내리고 올릴 때·무게 잴 때는 안 씀"""
    return Speed(VEL_J=s.VEL_J, ACC_J=s.ACC_J, FAST=s.FAST, SLOW=s.SLOW, FREE_J=s.VEL_J, FREE_LINE=s.FAST, **more)


# QUICK_PUT 1: 컵·통을 들고 내려놓을 때 NEAR_UP 위까지는 든 이동 속도로, 나머지만 SLOW
POUR = _first(settings.POUR, CARRY=settings.POUR.CARRY, QUICK_PUT=0)      # CARRY: 컵을 들고 옮길 때
SHAKE = _first(settings.POUR, LIFT_V=settings.POUR.SLOW, QUICK_PUT=0)     # LIFT_V: 통을 잡아 들 때
LID_OPEN = _first(settings.LID)
LID_CLOSE = _first(settings.LID)
WIPE = Speed(FAST=settings.WIPE.FAST, SLOW=settings.WIPE.SLOW)

# speed=100 일 때의 값
F = settings.FAST
_LID = {"VEL_J": F.JOINT_V, "ACC_J": F.JOINT_A, "FAST": F.LINE, "SLOW": F.NEAR}     # 뚜껑 든 이동도 이 속도. 원래 20, 20, 60, 20
TOP = [
    ("lid_open", LID_OPEN, _LID),
    ("lid_close", LID_CLOSE, _LID),
    ("pour_move", POUR, {"SLOW": F.NEAR, "CARRY": F.CUP_LINE, "QUICK_PUT": 1.0, "VEL_J": F.JOINT_V, "ACC_J": F.JOINT_A}),   # 컵. 원래 120, 관절 30
    ("shake_move", SHAKE, {"SLOW": F.NEAR, "FAST": F.LINE, "LIFT_V": F.LIFT, "QUICK_PUT": 1.0}),    # 통 든 이동. 원래 120, 들기 50
    ("wipe_move", WIPE, {"FAST": F.LINE, "SLOW": F.NEAR}),                         # 걸레 든 이동은 SLOW. 원래 120, 50
]
FREE_MAX_J, FREE_MAX_LINE = 90.0, 1000.0     # speed=100 일 때 빈손 이동 (deg/s, mm/s). 관절은 12-16 사용자: 60 % (처음 150, 그다음 105)


def raise_to(pct):
    """이동 속도를 원래와 최대 사이 pct % (1~100) 로. 한 실행에 한 번만 부를 것"""
    k = pct / 100
    for name, now, top in TOP:
        for n, v in top.items():
            now[n] = v if n == "QUICK_PUT" else now[n] + (v - now[n]) * k
        print(f"  {name:10s} " + ", ".join(f"{n} {now[n]:g}" for n in top if n != "QUICK_PUT"), flush=True)
    for v in (LID_OPEN, POUR, LID_CLOSE, SHAKE):
        v.FREE_J, v.FREE_LINE = max(v.VEL_J, FREE_MAX_J * pct / 100), max(v.FAST, FREE_MAX_LINE * pct / 100)
