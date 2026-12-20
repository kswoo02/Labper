# -*- coding: utf-8 -*-
# ============================================================
# grip_view: 섞는 통 자리 (1,3) 받침에 꽂힌 통을 섞기와 똑같은 자리(BODY_X)에서 잡고 멈춰 있음 (2026-12-17 사용자 요청)
#   빈 통을 사람이 건넬 때 맞출 테이프 높이를 표시하려고. 손가락 패드의 위·아래 끝과 손가락 끝이 오는 깊이를 통에 표시.
#   길은 shake_move 의 통 확인과 같음: 시작좌표 -> 위 Z 450 -> 통 위 높은 곳 -> 통 위 LIFT -> 똑바로 내려가 잡기
#   -> [잡은 채 멈춤] -> 벌리고 똑바로 올라옴 -> 시작좌표. 들지 않음.
#   Enter 없이 출발 (출발 전 3 초 셈). 잡은 뒤에는 hold 초 (기본 0 = Enter 를 누를 때까지) 멈춤.
# !! 로봇과 그리퍼가 움직임. 비상정지 버튼에 손을 두고 실행할 것 !!
# [실행] ros2 run labper grip_view            잡고 Enter 를 누를 때까지 멈춤
#        ros2 run labper grip_view hold=20    잡고 20 초 뒤 저절로 벌리고 돌아감
# [기록] 화면 run_logs/, 단계 logs/grip_view_steps.csv (pour_move 의 RunLog)
# ============================================================
import sys
import time

COUNT = 3        # 출발 전에 세는 초


def options(argv):
    hold = 0.0
    for a in argv:
        k, _, v = a.partition("=")
        if k == "hold" and v:
            hold = float(v)
        else:
            raise ValueError(f"모르는 옵션: {a}")
    if not 0.0 <= hold <= 300.0:
        raise ValueError("hold 0~300 (초, 0 = Enter)")
    return hold


def main():
    try:
        hold = options(sys.argv[1:])
    except ValueError as e:
        sys.exit(f"쓰는 법: grip_view [hold=초]  ({e})")
    import rclpy
    from rclpy.signals import SignalHandlerOptions
    import DR_init
    from labper import shake_move
    from labper.pour_move import RunLog
    from labper.robot_common import ROBOT_ID, stop_robot
    from labper.run_log import Log

    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    node = rclpy.create_node("grip_view", namespace=ROBOT_ID)
    DR_init.__dsr__node = node
    screen = Log("grip_view")
    log = RunLog(True, prefix="grip_view_")
    found, result, code = {}, "오류", 1
    try:
        print(f"섞는 통 자리 (1,3) 의 통을 섞기와 같은 자리에서 잡고 멈춤 ({'Enter 까지' if hold == 0 else f'{hold:g} 초'})", flush=True)
        for n in range(COUNT, 0, -1):
            print(f"!! {n} 초 뒤 출발 (Ctrl+C = 멈춤)", flush=True)
            time.sleep(1.0)
        shake_move.run(node, True, log, check=found, view=hold, nowait=True)
        result, code = "완료", 0
    except (KeyboardInterrupt, EOFError):
        print("\n중단 (잡은 통은 놓지 않음)", flush=True)
        result = "중단"
        stop_robot(node)
    except Exception as e:
        print(f"\n오류로 멈춤: {e}", flush=True)
        screen.error(e)
        stop_robot(node)
    finally:
        log.end(result)
        screen.close(result)
        node.destroy_node()
        rclpy.shutdown()
    sys.exit(code)


if __name__ == "__main__":
    main()
