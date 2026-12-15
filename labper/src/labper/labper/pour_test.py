# -*- coding: utf-8 -*-
# ============================================================
# pour_test: 붓기 위치 시험 (2026-12-15)
#   pour_target 과 똑같이 돔 (같은 옵션, 같은 질문, 같은 swing·재기·깊이 규칙, 같은 기록).
#   다른 점은 붓기 위치 하나: pour_move.POUR_X 대신 아래 TEST_POS 에 도착해서 그 자리에서 J6 로 기울여 부음.
#   pour_target 은 POUR_X Z 에 dz(기본 10 mm)를 더하므로, 여기서는 Z 에서 10 을 빼 두어 기본값이면 TEST_POS 에 정확히 도착함.
#   pour_move.py, pour_target.py 는 안 건드림.
# !! 로봇과 그리퍼가 움직임. 비상정지 버튼에 손을 두고 실행할 것 !!
#
# [실행] (sodreal 켠 뒤, key_move 는 Q 로 끄고) pour_target 과 같은 옵션
#   ros2 run labper pour_test target=200 auto ask bottle=A
# [중단] Ctrl+C : 그 자리에서 멈추고 종료 (잡은 병은 놓지 않음)
# [기록] pour_target 과 같은 곳 (logs/pour_target*.csv, pour.db) + 화면 내용 run_logs/ (all_runs.log 에 pour_test 로 한 줄)
# ============================================================
import os
import sys

from labper import pour_move, pour_target

# 12-15 붓기 위치 (세운 자세). 다섯 번째: 세 번째 값에서 Y 만 +2 mm (+3 은 너무 가서 1 mm 되돌림)
#   세 번째 [605.13, -132.49, 281.59, 155.59, -88.06, -93.56] J [-0.89, 7.95, 129.29, 30.09, -53.44, 66.46] (key_move 로 딴 값)
#   이전 [604.89, -135.22, 282.72, 155.33, -87.94, -94.75] J [-1.14, 7.93, 129.20, 30.09, -53.46, 65.23]
#   그 전 [604.62, -136.79, 282.37, 155.18, -87.97, -95.23] J [-1.29, 7.97, 129.20, 30.10, -53.47, 64.76]
TEST_POS = [605.13, -130.49, 281.59, 155.59, -88.06, -93.56]


def main():
    # Log 는 화면 기록만: 실행 신호 /labper/run 은 pour_target 의 RunSignal 이 냄 (두 번 안 나가게).
    # RunSignal 도 LABPER_RECORD=0 이면 신호를 안 내므로, Log 를 만든 바로 뒤 원래 값으로 되돌림 (12-15: 안 되돌려서 pour_test 가 녹화되지 않았음)
    from labper.run_log import Log
    old = os.environ.get("LABPER_RECORD")
    os.environ["LABPER_RECORD"] = "0"
    run_log = Log("pour_test")
    if old is None:
        del os.environ["LABPER_RECORD"]
    else:
        os.environ["LABPER_RECORD"] = old
    dz = pour_target.DEFAULTS["dz"]          # 10 mm. dz= 옵션을 주면 TEST_POS 보다 (dz - 10) mm 위에 도착
    pour_move.POUR_X = TEST_POS[:2] + [TEST_POS[2] - dz] + TEST_POS[3:]   # pour_target 이 +dz 해서 TEST_POS 가 됨
    print(f"붓기 시험: 붓기 위치 {TEST_POS} (기본 dz {dz:g} 일 때), 나머지는 pour_target 과 같음", flush=True)
    result = "오류"
    try:
        pour_target.main()
    except SystemExit as e:
        result = "완료" if e.code in (0, None) else "오류"
        raise
    except Exception as e:
        run_log.error(e)
        raise
    finally:
        run_log.close(result)


if __name__ == "__main__":
    main()
