# -*- coding: utf-8 -*-
# ============================================================
# weigh_lift: 병을 들어서 무게만 재기 (붓지 않음) - 12-14 사용자 요청
#   시작좌표 -> 그리퍼 벌리기 -> 빈손으로 병 들 자세(자리 위 240 mm)에서 빈손 힘·관절 토크 재기
#   -> 병 잡기 -> 같은 자세로 들어 무게 재기 -> 그 자리에 바로 내려놓기 -> 물러나기 -> 시작좌표
# 동작은 pour_move.run(weigh_only=True, lift_zero=True) 그대로 (좌표·속도·경로 검사 모두 pour_move 값).
# rep=N 이면 같은 병으로 N 번 되풀이 (무게 재기 흔들림 보기).
# 무게: Fz 로 잰 값 (A 는 J2+J3 관절 토크, B 는 Z 그대로, 12-15) 과 관절 토크 변화(J1~J6) 를 함께 남김.
# !! 로봇과 그리퍼가 움직임. 비상정지 버튼에 손을 두고 실행할 것 !!
#
# [실행]
#   ros2 run labper weigh_lift B              B 병, 동작마다 Enter
#   ros2 run labper weigh_lift B auto rep=3   Enter 없이 3 번
# [기록] labper/logs/weigh_lift.csv 에 들 때마다 1 줄
# ============================================================
import datetime
import sys

import rclpy
from rclpy.signals import SignalHandlerOptions

import DR_init
from labper import pour_db, pour_move, run_signal
from labper.pour_move import LOG_DIR, ROBOT_ID, RunLog, append_csv, r2, stop_robot


def main():
    args = sys.argv[1:]
    auto = "auto" in args
    opts = dict(a.split("=", 1) for a in args if "=" in a)
    picked = [a.upper() for a in args if a.upper() in ("A", "B")]
    usage = "쓰는 법: weigh_lift [A|B] [auto] [rep=1]"
    if len(picked) > 1 or set(opts) - {"rep"} or any(a not in ("auto", "A", "B", "a", "b") and "=" not in a for a in args):
        sys.exit(usage)
    try:
        rep = int(opts.get("rep", 1))
    except ValueError:
        sys.exit(usage)
    if not 1 <= rep <= 20:
        sys.exit(usage + "  (rep 1~20)")
    bottle = picked[0] if picked else "A"
    try:
        s = input(f"{bottle} 병 무게(g, 저울, 병 포함) 입력 (모르면 그냥 Enter, 취소 Ctrl+C): ").strip()
        real_g = float(s) if s else None
    except (KeyboardInterrupt, EOFError):
        print("\n취소", flush=True)
        sys.exit(1)
    except ValueError:
        sys.exit("숫자로")

    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    node = rclpy.create_node("weigh_lift", namespace=ROBOT_ID)
    DR_init.__dsr__node = node
    sig = run_signal.RunSignal("weigh_lift").start()
    result, error, code, got = "오류", "", 1, []
    print(f"들어서 무게 재기: {bottle} 병, {rep} 번 (붓지 않음)", flush=True)
    try:
        for r in range(1, rep + 1):
            log = RunLog(auto, prefix="weigh_")
            print(f"\n== {r}/{rep} 번째 ==", flush=True)
            try:
                pour_move.run(node, auto, log, bottles=bottle, lift_zero=True, weigh_only=True)
            finally:
                log.end("완료")
            w = getattr(log, "robot_fixed", {}).get(bottle)
            d = getattr(log, "robot_dtq", {}).get(bottle)
            row = {"실행ID": log.id, "시각": datetime.datetime.now().strftime("%Y-%m-%d %H:%M:%S"), "병 자리": bottle, "반복": r,
                   "저울 병 무게(g)": r2(real_g), "로봇 무게(g)": r2(w), "Z 보정 전(g)": r2(log.robot_gz.get(bottle)),
                   "XYZ 보정 전(g)": r2(log.robot_g.get(bottle)),
                   "J5 sd(mNm)": r2(getattr(log, "robot_j5sd", {}).get(bottle))}
            for j in range(6):
                row[f"J{j + 1} 변화(mNm)"] = r2(d[j]) if d else ""
            append_csv("weigh_lift.csv", row)
            got.append(w)
            if w is not None and real_g:
                print(f"   -> 로봇 {w:.0f} g / 저울 {real_g:g} g, 차이 {w - real_g:+.0f} g", flush=True)
        result, code = "완료", 0
    except (KeyboardInterrupt, EOFError):
        print("\n중단", flush=True)
        result, error = "중단", "Ctrl+C"
        stop_robot(node)
    except Exception as e:
        print(f"\n오류로 멈춤: {e}", flush=True)
        error = str(e)
        stop_robot(node)
    finally:
        sig.stop(result)
        vals = [v for v in got if v is not None]
        if vals:
            m = sum(vals) / len(vals)
            sd = (sum((v - m) ** 2 for v in vals) / (len(vals) - 1)) ** 0.5 if len(vals) > 1 else 0.0
            print(f"결과: {result} {error} | {bottle} 병 로봇 무게 " + ", ".join(f"{v:.0f}" for v in vals)
                  + f" g (평균 {m:.0f}, sd {sd:.1f})" + ("" if not real_g else f" | 저울 {real_g:g} g, 평균 차이 {m - real_g:+.0f} g")
                  + f" | 기록: {LOG_DIR}/weigh_lift.csv", flush=True)
        else:
            print(f"결과: {result} {error} | 무게 못 잼", flush=True)
        node.destroy_node()
        rclpy.shutdown()
    sys.exit(code)


if __name__ == "__main__":
    main()
