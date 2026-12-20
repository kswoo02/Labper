# -*- coding: utf-8 -*-
# ============================================================
# full_fast: full_process 를 빠르게 돌려 보는 시험 (2026-12-16 사용자: "테스트 파일로 만들고 전부 빠르게")
#   동작·좌표·검사는 full_process 그대로. speed= 를 늘 붙여 full_process 를 부름 (속도 값은 speeds.py).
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

from labper import full_process, settings

RUB = settings.FAST.RUB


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
    parts = [a[5:].split(",") for a in sys.argv[1:] if a.startswith("part=")]
    if (not parts or "wipe" in parts[-1]) and not any(a.startswith("vel=") for a in sys.argv[1:]):
        sys.argv.append(f"vel={RUB:g}")
    print("!! 아주 빠르게 움직임. 사람은 로봇 반경 밖, 비상정지 버튼에 손을 둘 것 !!", flush=True)
    full_process.main()


def logged():
    full_process.logged("full_fast", main)


if __name__ == "__main__":
    logged()
