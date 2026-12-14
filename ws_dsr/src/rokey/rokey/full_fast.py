# -*- coding: utf-8 -*-
# ============================================================
# full_fast: full_process2 를 최대 속도로 돌려 보는 시험 (2026-12-14 사용자: "붓는 거 빼고 다 100")
#   원래 코드(full_process2, pour_move, pour_target, lid_close, shake_move, labper lid_open)는 고치지 않음.
#   실행할 때만 각 모듈의 속도 값을 아래 값으로 바꾼 뒤 full_process2.main() 을 그대로 부름.
#   그대로 둔 것 (붓기): 붓기 위치로 내려가기(40 mm/s), 기울이기·돌아오기·재기 전부 (pour_target 값 그대로)
#   뚜껑 SLOW 도 최대 (12-14 사용자: 붓기 빼고 전부). 돌리며 올라가는 동작은 회전 속도(20°/s, TURN_VEL)가 따로라
#     직선 값을 올려도 돌리는 빠르기는 같음
#   그대로 둔 것: 닿을 때까지 내려가기(DOWN_VEL)·누르기·돌려 잠그기의 힘 제어 값, 뚜껑 돌리는 회전 속도
#     (빠르면 닿았는지 느끼기 전에 세게 부딪힘)
#   섞을 때 J6 은 이미 220°/s (최대 225)
#   제어기 안전 설정(속도 제한)이 더 낮으면 제어기가 그 값으로 줄임. 충돌 감지가 걸리면 collision.py 가 멈추고 Enter 로 이어 감
# !! 로봇이 아주 빠르게 움직임. 사람은 로봇 반경 밖, 비상정지 버튼에 손을 두고 실행할 것 !!
#
# [실행] (full_process2 와 같은 옵션)
#   ros2 run rokey full_fast a=120 b=120            단계마다 Enter
#   ros2 run rokey full_fast a=120 b=120 auto
#   ros2 run rokey full_fast part=lid,shake speed=90    최대의 90 % (관절 135°/s, 직선 900 mm/s). 기본 100
# ============================================================
import sys

from rokey import full_process2, lid_close, pour_move, shake_move

JOINT_V, JOINT_A = 150.0, 300.0     # 관절 이동 (deg/s, deg/s^2). M0609 J1·J2 최대 150°/s
LINE = 1000.0                       # 직선 이동 전부 (빈손, 병 들고, 잡으러 내려가기, 내려놓기) (mm/s)

FAST_VALUES = [
    (pour_move, {"VEL_J": JOINT_V, "ACC_J": JOINT_A, "FAST": LINE, "SLOW": LINE, "CARRY": LINE}),
    (shake_move, {"VEL_J": JOINT_V, "ACC_J": JOINT_A, "FAST": LINE, "SLOW": LINE}),
    (lid_close, {"VEL_J": JOINT_V, "ACC_J": JOINT_A, "FAST": LINE, "SLOW": LINE}),
]


def apply(k=1.0):
    """각 모듈의 속도 값을 최대의 k 배로 바꿈 (이 실행에서만)"""
    mods = [(m, {n: v * k for n, v in vals.items()}) for m, vals in FAST_VALUES]
    try:
        from labper import lid_open
        mods.append((lid_open, {"VEL_J": JOINT_V * k, "ACC_J": JOINT_A * k, "FAST": LINE * k, "SLOW": LINE * k}))
    except ImportError:
        print("!! labper 를 못 찾음 (열기는 원래 속도): source ~/ws_cobot_pjt/R_D2/labper/install/setup.bash", flush=True)
    for mod, vals in mods:
        old = {k: getattr(mod, k) for k in vals}
        for k, v in vals.items():
            setattr(mod, k, v)
        name = mod.__name__.split(".")[-1]
        print(f"  {name:11s} " + ", ".join(f"{k} {old[k]:g}->{v:g}" for k, v in vals.items()), flush=True)


def main():
    pct = 100.0
    for a in [a for a in sys.argv[1:] if a.startswith("speed=")]:
        sys.argv.remove(a)                                 # full_process2 는 모르는 옵션이라 빼고 넘김
        try:
            pct = float(a[6:])
        except ValueError:
            sys.exit("speed= 는 숫자 (최대의 %, 1~100)")
    if not 1 <= pct <= 100:
        sys.exit("speed= 는 1~100 (최대의 %)")
    print(f"빠른 시험: 최대의 {pct:g} % (full_process2 + 속도만 바꿈)", flush=True)
    apply(pct / 100.0)
    print("  붓기(붓기 위치로 내려가기·기울이기·재기)는 원래 속도", flush=True)
    print("!! 아주 빠르게 움직임. 사람은 로봇 반경 밖, 비상정지 버튼에 손을 둘 것 !!", flush=True)
    full_process2.main()


if __name__ == "__main__":
    main()
