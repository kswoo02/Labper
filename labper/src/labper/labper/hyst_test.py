# -*- coding: utf-8 -*-
# ============================================================
# hyst_test: 빈손 힘 값이 "어느 방향에서 그 자세로 들어왔나" 에 따라 달라지는지 보는 시험 (12-15)
#   병 없이, 그리퍼 빈 채로. 병 들 자세(자리 위 240 mm, pour_move 의 lift_zero 와 같은 자세)에서
#     ① 관절이동  : 시작좌표에서 관절 이동으로 도착 (지금 빈손 영점 재는 방식)
#     ② 아래에서  : 30 mm 아래로 내려갔다가 똑바로 올라와 도착 (지금 병 무게 재는 방식)
#     ③ 위에서    : 30 mm 위로 올라갔다가 똑바로 내려와 도착
#   셋을 rep 번 되풀이. 매번 1.5 초 기다린 뒤 2 초(10 번) 평균: get_tool_force 6 값(베이스), 외력 토크, 관절 토크, 관절값.
#   병이 없으니 ②·③ 이 ① 과 다르면 그만큼이 '들어오는 방향' 때문에 생기는 오차.
# !! 로봇이 움직임. 그리퍼에 아무것도 없는지 확인, 비상정지 버튼에 손을 두고 실행할 것 !!
#
# [실행]  ros2 run labper hyst_test            A, B 자리 각 3 번, 동작마다 Enter
#         ros2 run labper hyst_test A auto rep=3
# [기록]  labper/logs/hyst_test.csv (잴 때마다 1 줄), 화면 run_logs/
# ============================================================
import datetime
import sys
import time

import rclpy
from rclpy.signals import SignalHandlerOptions

import DR_init
from labper import collision, pour_move, run_signal
from labper.pour_move import (A_X, A_J, B_X, LIFT, ROBOT_ID, START_J, TCP, TOOL, VEL_J, ACC_J, LOG_DIR,
                              append_csv, dsr_set_mode, dsr_set_tcp, dsr_set_tool, pos_gap, r2, stop_robot)

DZ = 30.0          # 아래/위로 갔다 오는 거리 (mm)
LIN_V = 30.0       # 직선 이동 속도 (mm/s) - 병 들 때(pour_move SLOW 근처)와 비슷하게
SETTLE, N, DT = 1.5, 10, 0.2   # pour_move lift_zero 와 같은 재기 (1.5 초 기다림, 10 번, 0.2 초 간격)
G = 9.80665


def main():
    args = sys.argv[1:]
    auto = "auto" in args
    opts = dict(a.split("=", 1) for a in args if "=" in a)
    sites = "".join(a.upper() for a in args if a.upper() in ("A", "B")) or "AB"
    usage = "쓰는 법: hyst_test [A|B] [auto] [rep=3]"
    if set(opts) - {"rep"} or any(a not in ("auto", "A", "B", "a", "b") and "=" not in a for a in args):
        sys.exit(usage)
    try:
        rep = int(opts.get("rep", 3))
    except ValueError:
        sys.exit(usage)
    if not 1 <= rep <= 10:
        sys.exit(usage + "  (rep 1~10)")

    from labper.run_log import Log
    run_log = Log("hyst_test")
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    node = rclpy.create_node("hyst_test", namespace=ROBOT_ID)
    DR_init.__dsr__node = node
    sig = run_signal.RunSignal("hyst_test").start()
    rid = datetime.datetime.now().strftime("%Y%m%d_%H%M%S")
    result, code, rows = "오류", 1, []
    try:
        import DSR_ROBOT2 as dr
        from DR_common2 import posj, posx
        for c in (dr._ros2_get_robot_state, dr._ros2_get_robot_system, dr._ros2_movej, dr._ros2_movel, dr._ros2_ikin,
                  dr._ros2_fkin, dr._ros2_get_solution_space, dr._ros2_check_motion, dr._ros2_get_current_posj, dr._ros2_get_current_posx,
                  dr._ros2_get_tool_force, dr._ros2_get_external_torque, dr._ros2_get_joint_torque):
            while not c.wait_for_service(timeout_sec=2.0):
                print(f"기다리는 중: {c.srv_name}", flush=True)
        for _ in range(15):
            if dr.get_robot_state() == 1:
                break
            time.sleep(0.2)
        else:
            raise RuntimeError("로봇이 대기 상태가 아님: 펜던트 확인")
        if dr.get_robot_system() != 0:
            raise RuntimeError("가상 로봇: 이 시험은 실제 로봇에서만 의미 있음")
        dsr_set_mode(node, 0)
        if not (dsr_set_tool(node, TOOL) == 0 and dsr_set_tcp(node, TCP) == 0 and dsr_set_mode(node, 1) == 0):
            raise RuntimeError("툴/TCP/자동 모드 설정 실패")
        if pos_gap(dr.fkin(posj(A_J), dr.DR_BASE), A_X) > 2.0:
            raise RuntimeError("A 좌표와 관절값이 다름: TCP 설정 확인")
        sol = int(dr.get_solution_space(posj(A_J)))

        def up_pose(P_X, dz=0.0):
            return [P_X[0], P_X[1], P_X[2] + LIFT + dz] + P_X[3:]

        def up_joint(P_X):
            q = [float(v) for v in dr.ikin(posx(up_pose(P_X)), sol, dr.DR_BASE)]
            if pos_gap(dr.fkin(posj(q), dr.DR_BASE), up_pose(P_X)) > 1.0:
                raise RuntimeError("병 들 자세 ikin 실패")
            return q

        def wait_done(what):
            t0 = time.monotonic()
            while dr.check_motion() == 0 and time.monotonic() - t0 < 2.0:
                time.sleep(0.02)
            done = 0
            while done < 3:
                done = done + 1 if dr.check_motion() == 0 else 0
                time.sleep(0.05)
            collision.check(node, dr, what)
            if dr.get_robot_state() != 1:
                raise RuntimeError(f"{what} 중 로봇이 멈춤: 펜던트 알람 확인")

        def step(text):
            print(f"-> {text}", flush=True)
            run_log.phase(text)
            if not auto:
                input("   Enter = 실행 (Ctrl+C = 멈춤) ")

        def joint(q, what):
            if dr.amovej(posj(q), vel=VEL_J, acc=ACC_J) != 0:
                raise RuntimeError(f"{what} 실패")
            wait_done(what)

        def line(p, what):
            if dr.amovel(posx(p), vel=LIN_V, acc=LIN_V, ref=dr.DR_BASE) != 0:
                raise RuntimeError(f"{what} 실패")
            wait_done(what)
            gap = pos_gap(dr.get_current_posx(dr.DR_BASE)[0], p)
            if gap > 1.0:
                raise RuntimeError(f"{what}: 목표에 도착하지 못함 (차이 {gap:.1f} mm)")

        def measure(site, r, how):
            time.sleep(SETTLE)
            fs, es, ts = [], [], []
            for _ in range(N):
                f, e, t = dr.get_tool_force(dr.DR_BASE), dr.get_external_torque(), dr.get_joint_torque()
                if isinstance(f, list) and len(f) >= 6:
                    fs.append([float(v) for v in f[:6]])
                if isinstance(e, list) and len(e) >= 6:
                    es.append([float(v) for v in e[:6]])
                if isinstance(t, list) and len(t) >= 6:
                    ts.append([float(v) for v in t[:6]])
                time.sleep(DT)
            avg = lambda v: [sum(x) / len(x) for x in zip(*v)] if v else [None] * 6
            f, e, t = avg(fs), avg(es), avg(ts)
            q = [float(v) for v in dr.get_current_posj()]
            row = {"실행ID": rid, "시각": datetime.datetime.now().strftime("%H:%M:%S"), "자리": site, "반복": r, "도착": how}
            for i, n in enumerate(("Fx", "Fy", "Fz", "Mx", "My", "Mz")):
                row[f"{n}"] = r2(f[i]) if f[i] is not None else ""
            for i in range(6):
                row[f"ext{i + 1}(Nm)"] = "" if e[i] is None else round(e[i], 3)
            for i in range(6):
                row[f"jt{i + 1}(Nm)"] = "" if t[i] is None else round(t[i], 3)
            for i in range(6):
                row[f"J{i + 1}(deg)"] = round(q[i], 3)
            append_csv("hyst_test.csv", row)
            rows.append(row)
            if f[2] is not None:
                print(f"   {site} {r} 번 {how}: Fz {f[2]:+.2f} N | Fx {f[0]:+.2f} Fy {f[1]:+.2f} | "
                      f"ext " + " ".join(f"{v:+.2f}" for v in e if v is not None), flush=True)
            return f[2]

        print(f"빈손 들어오는 방향 시험: 자리 {sites}, {rep} 번, 아래/위 {DZ:g} mm | 그리퍼가 비었는지 확인!", flush=True)
        step("시작좌표로 관절 이동")
        joint(START_J, "시작좌표")
        for site in sites:
            P_X = A_X if site == "A" else B_X
            q_up = up_joint(P_X)
            for r in range(1, rep + 1):
                print(f"\n== {site} 자리 {r}/{rep} ==", flush=True)
                step(f"{site} {r}: 시작좌표로 관절 이동 (다음 관절이동 도착을 위해)")
                joint(START_J, "시작좌표")
                step(f"{site} {r}: ① 병 들 자세(자리 위 {LIFT:g} mm)로 관절 이동")
                joint(q_up, "병 들 자세")
                z1 = measure(site, r, "관절이동")
                step(f"{site} {r}: ② {DZ:g} mm 내려갔다가 똑바로 올라오기")
                line(up_pose(P_X, -DZ), "내려가기")
                line(up_pose(P_X), "올라오기")
                z2 = measure(site, r, "아래에서")
                step(f"{site} {r}: ③ {DZ:g} mm 올라갔다가 똑바로 내려오기")
                line(up_pose(P_X, DZ), "올라가기")
                line(up_pose(P_X), "내려오기")
                z3 = measure(site, r, "위에서")
                if None not in (z1, z2, z3):
                    print(f"   => Fz 차이 (빈손, g): 아래에서-관절이동 {(z1 - z2) / G * 1000:+.0f} g, "
                          f"위에서-관절이동 {(z1 - z3) / G * 1000:+.0f} g  (+ 면 무게가 더 무겁게 보이는 쪽)", flush=True)
        step("시작좌표로 복귀")
        joint(START_J, "시작좌표")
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
        sig.stop(result)
        print(f"결과: {result} | {len(rows)} 번 잼 | 기록: {LOG_DIR}/hyst_test.csv", flush=True)
        run_log.close(result)
        node.destroy_node()
        rclpy.shutdown()
    sys.exit(code)


if __name__ == "__main__":
    main()
