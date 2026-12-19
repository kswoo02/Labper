# -*- coding: utf-8 -*-
# ============================================================
# full_fast: full_process 를 빠르게 돌려 보는 시험 (2026-12-16 사용자: "테스트 파일로 만들고 전부 빠르게")
#   동작·좌표·검사는 full_process 그대로. 이 실행에서만 각 모듈의 속도 값을 바꾼 뒤 full_process 를 부름.
#   그대로 둔 것: 붓기(기울이기), 컵 들며 무게 재기, 뚜껑 돌려 열기·누르기·잠그기, 닿을 때까지 내려가기, 사람에게 건네기
#   컵·통 자리에 내려가고 올라오기·내려놓기(SLOW)도 200 mm/s (12-16 17:20 사용자: 작업 말고 이동은 다 100 %, 아래로 가는 것도). 전에는 50
#   웹(web_runner)도 이것으로 돌림 (12-16 사용자)
#   통·뚜껑·걸레 든 이동은 최대 1000 mm/s (12-16 사용자). 통·뚜껑 길의 관절 속도는 한계의 48 % 까지 (계산)
#   컵 든 이동만 300 mm/s: 뚜껑이 없고, C 위 -> 붓는 곳에서 관절 속도가 한계의 73 % (계산). 600 이면 넘음
# !! 로봇이 아주 빠르게 움직임. 사람은 로봇 반경 밖, 비상정지 버튼에 손을 두고 실행할 것 !!
#
# [실행] (full_process 와 같은 옵션)
#   ros2 run labper full_fast a=50 c=50 nonstop
#   ros2 run labper full_fast a=50 c=50 nonstop speed=50     원래 속도와 아래 값의 중간. 기본 100
# ============================================================
import sys

from labper import full_process, lid_close, lid_open, pour_move, shake_move, wipe_move

JOINT_V, JOINT_A = 90.0, 180.0   # 관절 이동 (deg/s, deg/s²). 12-16 사용자: 70 % (105) -> 60 % 로 (처음 150, 300). 직선 이동은 그대로 100 %
LID = {"VEL_J": JOINT_V, "ACC_J": JOINT_A, "FAST": 1000.0, "SLOW": 200.0}     # 뚜껑 든 이동도 이 속도. 원래 20, 20, 60, 20
RUB = 350.0         # 걸레로 문지르는 속도 (mm/s). speed= 와 상관없이 늘 이 값 (12-16 사용자). full_process 는 70. 명령에 vel= 을 주면 그 값
FAST_VALUES = [
    (lid_open, LID),
    (lid_close, LID),
    (pour_move, {"SLOW": 200.0, "CARRY": 300.0, "QUICK_PUT": 1.0, "VEL_J": JOINT_V, "ACC_J": JOINT_A}),   # 컵. 원래 120, 관절 30 (걸레질의 관절 이동도 이 값을 씀)
    (shake_move, {"SLOW": 200.0, "FAST": 1000.0, "LIFT_V": 120.0, "QUICK_PUT": 1.0}),    # 통 든 이동. 원래 120, 들기 50
    (wipe_move, {"FAST": 1000.0, "SLOW": 200.0}),                         # 걸레 든 이동은 SLOW. 원래 120, 50
]


def apply(k):
    """원래 값과 빠른 값 사이를 k (0~1) 만큼 올림. 빈손 이동은 full_process 의 speed= 가 맡음"""
    for mod, vals in FAST_VALUES:
        for n, v in vals.items():
            old = getattr(mod, n)
            setattr(mod, n, v if n == "QUICK_PUT" else old + (v - old) * k)
        print(f"  {mod.__name__.split('.')[-1]:10s} " + ", ".join(f"{n} {getattr(mod, n):g}" for n in vals if n != "QUICK_PUT"), flush=True)


def main():
    given = [a for a in sys.argv[1:] if a.startswith("speed=")]
    if not given:
        sys.argv.append("speed=100")
    try:
        pct = float((given or ["speed=100"])[-1][6:])
    except ValueError:
        pct = 0.0
    if not 1 <= pct <= 100:
        sys.exit("speed= 는 1~100")
    print(f"빠른 시험 {pct:g} %: 컵·통·뚜껑·걸레 든 이동도 빠르게. 붓기·무게 재기·뚜껑 돌리기·내려놓는 끝은 그대로", flush=True)
    apply(pct / 100.0)
    full_process.FAST_DONE = True
    parts = [a[5:].split(",") for a in sys.argv[1:] if a.startswith("part=")]
    if (not parts or "wipe" in parts[-1]) and not any(a.startswith("vel=") for a in sys.argv[1:]):
        sys.argv.append(f"vel={RUB:g}")
    print("!! 아주 빠르게 움직임. 사람은 로봇 반경 밖, 비상정지 버튼에 손을 둘 것 !!", flush=True)
    full_process.main()


def logged():
    full_process.logged("full_fast", main)


if __name__ == "__main__":
    logged()
