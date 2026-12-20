# -*- coding: utf-8 -*-
# ============================================================
# cup_grip: 컵이 찌그러지는 힘 찾기 (2026-12-15 사용자)
#   B 자리 컵을 들지 않고, 그 자리에서 힘을 조금씩 올리며 잡았다 놓음. 힘마다 그리퍼 폭을 잼.
#   시작좌표 -> 벌리기 -> B 위 240 mm -> 똑바로 내려가기 -> [잡기 -> 폭 재기 -> 다 벌리기] x 힘 -> 올라가기 -> 시작좌표
#   첫 힘에서 잰 폭보다 줄어든 양 = 찌그러진 양. 끝나면 첫 힘으로 다시 잡아 폭이 돌아오는지(안 돌아오면 눌린 자국이 남은 것) 봄.
#   움직이는 길은 pour_move.run(check=) 의 병 확인 길을 그대로 씀 (pour_move 는 안 고침)
# !! 로봇과 그리퍼가 움직임. 비상정지 버튼에 손을 두고 실행할 것. 컵이 깨질 수 있으니 얼굴을 가까이 대지 말 것 !!
#
# [실행] 컵만 B 받침에 꽂고 (자갈 없이)
#   ros2 run labper cup_grip                       힘 10 15 20 25 30 35 40 N (40 N 이 RG2 최대)
#   ros2 run labper cup_grip forces=10,12,14,16    힘을 직접 정함 (3~40 N, 작은 것부터)
#   힘마다 잡은 채 기다림: Enter = 놓고 다음 힘으로 잡기 / q = 그만 (12-15 사용자). Ctrl+C = 그 자리에서 멈춤 (컵은 놓음)
# [기록] logs/cup_grip.csv (힘마다 한 줄), 화면 내용은 run_logs/
# ============================================================
import datetime
import os
import sys
import time

import rclpy
from rclpy.signals import SignalHandlerOptions
import DR_init

from labper import pour_move, run_signal
from labper.cup_shape import GRIP_DOWN, SITE
from labper.pour_move import OPEN_FORCE, OPEN_WIDTH, RunLog
from labper.robot_common import ROBOT_ID, append_csv, r2, stop_robot

FORCES = [10.0, 15.0, 20.0, 25.0, 30.0, 35.0, 40.0]      # N
F_MIN, F_MAX = 3.0, 40.0                     # RG2 가 낼 수 있는 힘. 40 N 이 최대 (12-15 사용자가 100 N 을 원했으나 RG2 로는 안 됨, 120 N 은 RG6)
HOLD = 1.0                                   # 잡은 뒤 폭을 재기까지 (s)
CRUSH_MAX = 15.0                             # 첫 폭보다 이만큼(mm) 넘게 줄면 그만둠
EMPTY_W = 10.0                               # 이보다 좁으면 빈손


def sweep(rg, forces, run_id, real, ask=input):
    """힘마다 잡았다 놓으며 폭을 잼 -> [(힘, 폭)]. 끝나면 늘 다 벌림"""
    def squeeze(f):
        ok = rg.move(0.0, f)
        time.sleep(HOLD)
        w = rg.width()
        if not ok or w <= EMPTY_W:
            raise RuntimeError(f"컵을 잡지 못함 (폭 {w:.1f} mm): 컵이 {SITE} 자리에 있는지 볼 것")
        return w

    def row(f, w, w0, note):
        append_csv("cup_grip.csv", {"실행ID": run_id, "시각": datetime.datetime.now().strftime("%Y-%m-%d %H:%M:%S"),
                                    "힘(N)": f, "폭(mm)": r2(w), "첫 폭보다(mm)": r2(w - w0), "메모": note})

    got = []
    if not real:
        print("   (가상 로봇: 그리퍼가 없어 힘 시험은 건너뜀)", flush=True)
        return got
    try:
        for i, f in enumerate(forces, 1):
            print(f"      [{i}/{len(forces)}] {f:g} N 으로 잡는 중", flush=True)
            w = squeeze(f)
            got.append((f, w))
            w0 = got[0][1]
            print(f"      {f:4.0f} N -> 폭 {w:.1f} mm (첫 폭보다 {w - w0:+.1f} mm)", flush=True)
            row(f, w, w0, "")
            nxt = f"놓고 {forces[i]:g} N 으로" if i < len(forces) else "놓고 마지막 확인"
            stop = ask(f"      잡고 있음. Enter = {nxt} / q = 그만: ").strip().lower() == "q"
            rg.move(OPEN_WIDTH, OPEN_FORCE)
            if w0 - w > CRUSH_MAX:
                print(f"      폭이 {CRUSH_MAX:g} mm 넘게 줄어 여기서 그만둠", flush=True)
                break
            if stop:
                break
        if len(got) > 1:
            w = squeeze(got[0][0])
            row(got[0][0], w, got[0][1], "되돌아옴 확인")
            print(f"      다시 {got[0][0]:g} N -> 폭 {w:.1f} mm (처음 {got[0][1]:.1f} mm, 차이 {w - got[0][1]:+.1f} mm)", flush=True)
    finally:
        rg.move(OPEN_WIDTH, OPEN_FORCE)       # 올라가기 전에 꼭 놓음 (잡은 채 올라가지 않게)
    return got


def main():
    opts = dict(a.split("=", 1) for a in sys.argv[1:] if "=" in a)
    usage = "쓰는 법: cup_grip [forces=10,15,20,25,30,35,40]"
    if any("=" not in a for a in sys.argv[1:]) or set(opts) - {"forces"}:
        sys.exit(usage)
    try:
        forces = [float(v) for v in opts["forces"].split(",")] if "forces" in opts else list(FORCES)
    except ValueError:
        sys.exit(usage + "  (힘은 숫자로)")
    if not forces or any(not F_MIN <= f <= F_MAX for f in forces) or forces != sorted(set(forces)):
        sys.exit(usage + f"  ({F_MIN:g}~{F_MAX:g} N, 작은 것부터)")

    from labper.run_log import Log
    old = os.environ.get("LABPER_RECORD")      # 실행 신호는 아래 RunSignal 하나만 냄 (pour_test 와 같은 방식)
    os.environ["LABPER_RECORD"] = "0"
    run_log = Log("cup_grip")
    if old is None:
        del os.environ["LABPER_RECORD"]
    else:
        os.environ["LABPER_RECORD"] = old

    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    node = rclpy.create_node("cup_grip", namespace=ROBOT_ID)
    DR_init.__dsr__node = node
    sig = run_signal.RunSignal("cup_grip").start()
    log = RunLog(True, prefix="cupgrip_")
    got, result, code = [], "오류", 1
    old_x = pour_move.B_X
    pour_move.B_X = pour_move.at(old_x, 0, 0, -GRIP_DOWN)      # 이 프로그램에서만. 끝나면 되돌림
    print(f"컵 찌그러지는 힘 찾기: {SITE} 자리, 힘 {' '.join(f'{f:g}' for f in forces)} N | "
          f"잡는 높이 Z {pour_move.B_X[2]:.1f} (병보다 {GRIP_DOWN:g} mm 아래)", flush=True)
    old_feel = pour_move.feel
    # 병 확인 길에서 '잡아 보기' 만 힘 시험으로 바꿈
    pour_move.feel = lambda rg, real, name, found, log: got.extend(sweep(rg, forces, log.id, real))
    try:
        input("로봇이 움직입니다. 비상정지에 손을 두고 Enter (취소 Ctrl+C): ")
        pour_move.run(node, True, log, bottles=SITE, check={})
        result, code = "완료", 0
    except (KeyboardInterrupt, EOFError):
        print("\n중단", flush=True)
        result = "중단"
        stop_robot(node)
    except Exception as e:
        print(f"\n오류로 멈춤: {e}", flush=True)
        run_log.error(e)
        stop_robot(node)
    finally:
        pour_move.feel, pour_move.B_X = old_feel, old_x
        log.end(result)
        sig.stop(result)
        if got:
            print("힘별 폭:", flush=True)
            for f, w in got:
                print(f"   {f:4.0f} N  {w:5.1f} mm  ({w - got[0][1]:+.1f})", flush=True)
            print(f"기록: {pour_move.LOG_DIR}/cup_grip.csv", flush=True)
        run_log.close(result)
        node.destroy_node()
        rclpy.shutdown()
    sys.exit(code)


if __name__ == "__main__":
    main()
