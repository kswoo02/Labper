# -*- coding: utf-8 -*-
# ============================================================
# gripper_probe: 팔은 그대로 두고 그리퍼만 여닫으며 힘·관절 토크 재기 - 12-15
#   A 자리에서만 병 무게가 약 230 g 크게 나오는 원인 찾기: 빈손으로 닫기만 해도 값이 바뀌는지 봄.
#   지금 자세에서 [벌림 -> 재기 -> 닫기 -> 재기] 를 rep 번. 팔을 움직이는 명령은 하나도 없음.
# !! 그리퍼가 움직임. 손가락 사이에 아무것도 없게 할 것 !!
#
# [자세 잡기] ros2 run labper weigh_lift A  에서 첫 동작(병 위 240 mm, 빈손 재기)까지만 Enter 로 진행하고 Ctrl+C
#             (B 도 같은 방법). 그 자세에서 아래를 실행
# [실행]      ros2 run labper gripper_probe A      (A/B 는 기록에 남기는 이름)
#             ros2 run labper gripper_probe A rep=5
# [기록] labper/logs/gripper_probe.csv 에 잴 때마다 1 줄
# ============================================================
import datetime
import sys
import time

import rclpy

import DR_init
from labper import run_log
from labper.pour_move import (GRIP_FORCE, LOG_DIR, OPEN_FORCE, OPEN_WIDTH, ROBOT_ID, Gripper,
                              append_csv, r2)

G = 9.80665
SETTLE, READS, DT = 1.5, 10, 0.2     # pour_move 의 무게 재기와 같음. 힘 서비스는 느리게 부름


def read(dr):
    """멈춘 상태에서 READS 번 읽은 평균 (힘 6개 N·Nm, 관절 토크 6개 Nm)"""
    time.sleep(SETTLE)
    fs, ts = [], []
    for _ in range(READS):
        f, t = dr.get_tool_force(dr.DR_BASE), dr.get_joint_torque()
        if not isinstance(f, (list, tuple)) or not isinstance(t, (list, tuple)):
            raise RuntimeError("힘/토크를 못 읽음 (dsr_controller2 확인)")
        fs.append([float(v) for v in f[:6]])
        ts.append([float(v) for v in t[:6]])
        time.sleep(DT)
    return [sum(v) / len(fs) for v in zip(*fs)], [sum(v) / len(ts) for v in zip(*ts)]


def main():
    args = sys.argv[1:]
    usage = "쓰는 법: gripper_probe A|B [rep=5]"
    if not args or args[0].upper() not in ("A", "B") or any(not a.startswith("rep=") for a in args[1:]):
        sys.exit(usage)
    pose = args[0].upper()
    try:
        rep = int(args[1][4:]) if len(args) > 1 else 5
    except ValueError:
        sys.exit(usage)
    try:
        input(f"{pose} 자세에 팔이 서 있고 손가락 사이가 비었으면 Enter (취소 Ctrl+C): ")
    except (KeyboardInterrupt, EOFError):
        sys.exit("\n취소")

    rclpy.init()
    node = rclpy.create_node("gripper_probe", namespace=ROBOT_ID)
    DR_init.__dsr__node = node
    log, result = run_log.Log("gripper_probe"), "오류"
    run_id = datetime.datetime.now().strftime("%Y%m%d_%H%M%S")
    try:
        import DSR_ROBOT2 as dr
        rg = Gripper()
        base, changes = None, []
        for r in range(1, rep + 1):
            for state, width, force in (("벌림", OPEN_WIDTH, OPEN_FORCE), ("닫음", 0.0, GRIP_FORCE)):
                log.phase(f"{pose} 자세 {state} {r}/{rep}")
                rg.move(width, force)
                f, t = read(dr)
                q = [float(v) for v in dr.get_current_posj()]
                row = {"실행ID": run_id, "자세": pose, "반복": r, "그리퍼": state, "폭(mm)": r2(rg.width())}
                row.update({f"{n}(N)": r2(f[i]) for i, n in enumerate(("Fx", "Fy", "Fz"))})
                row.update({f"J{i + 1}(mNm)": r2(1000 * t[i]) for i in range(6)})
                row.update({f"J{i + 1}(deg)": r2(q[i]) for i in range(6)})
                append_csv("gripper_probe.csv", row)
                if state == "벌림":
                    base = (f, t)
                else:
                    dz = (f[2] - base[0][2]) / G * 1000
                    changes.append(dz)
                    print(f"{r}/{rep}: 닫으니 Z {dz:+.0f} g | 관절 J4~J6 "
                          + " ".join(f"{1000 * (t[i] - base[1][i]):+.0f}" for i in (3, 4, 5)) + " mNm", flush=True)
        rg.move(OPEN_WIDTH, OPEN_FORCE)
        print(f"결과: {pose} 자세, 닫기만 했을 때 Z 변화 평균 {sum(changes) / len(changes):+.0f} g "
              f"| 기록: {LOG_DIR}/gripper_probe.csv", flush=True)
        result = "완료"
    except KeyboardInterrupt:
        print("\n중단", flush=True)
        result = "중단"
    except Exception as e:
        print(f"\n오류로 멈춤: {e}", flush=True)
        log.error(e)
    finally:
        log.close(result)
        node.destroy_node()
        rclpy.shutdown()
    sys.exit(0 if result == "완료" else 1)


if __name__ == "__main__":
    main()
