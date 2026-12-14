# -*- coding: utf-8 -*-
# ============================================================
# tilt_probe: 기울이는 동안 로봇이 계산한 힘이 각도마다 어떻게 바뀌는지 재는 시험 (2026-12-13)
#   목적: 무게가 변하지 않는 병(뚜껑을 테이프로 막은 병)을 붓기와 같은 길로 기울여,
#         각도에 따른 힘 오차가 매번 같은 모양인지 확인. 같으면 그 곡선을 빼서 "부으면서 얼마나 나갔는지" 를 잴 수 있음.
#   동작: pour_unit 과 같음 (A 병 잡기 -> 들기 -> 경유점 -> 붓기 위치) 인데, 붓기 단계만 바꿈. 병은 계속 잡은 채 REP 번 반복.
#   방식 (mode=)
#     cont (기본) 실제 붓기와 똑같이 POUR_SLOW(7°/s) 로 한 번에 기울이고 -> TILT_HOLD 유지 -> 세움.
#                 움직이는 동안 힘과 관절값을 번갈아 읽음 (한 번에 하나씩, 응답을 받은 뒤 다음, 약 0.2 초마다).
#                 무게 잴 때와 같은 빈도라 서비스를 몰아 부르지 않음. 관절 마찰·움직임까지 실제 붓기와 같은 조건.
#     step        약 STEP 도씩 돌리고 멈출 때마다 힘을 읽음 (멈추고 0.5 초 -> 6 번 0.2 초 간격 평균). 연속과 비교용.
#   좌표·속도·경로 검사는 전부 pour_move 값. 지나는 길은 경로 검사를 마친 붓기 구간과 같음.
# !! 로봇과 그리퍼가 움직임. 비상정지 버튼에 손을 두고 실행할 것 !!
# !! 병 뚜껑을 테이프로 단단히 막을 것: 거꾸로 가까이 기울어짐 (자갈이 쏟아짐) !!
#
# [준비] pour_unit 과 같음 (터미널 2 는 sodreal 과 같은 디스커버리 설정, key_move 는 Q 로 끄기)
# [실행]
#   ros2 run labper tilt_probe                    동작마다 Enter (재는 동작은 한 단계 안에서 자동)
#   ros2 run labper tilt_probe auto               Enter 없이 끝까지 (연속, 3 번)
#   ros2 run labper tilt_probe auto rep=5         반복 횟수
#   ros2 run labper tilt_probe auto mode=step step=10   계단 방식, 칸 크기(도)
#   ros2 run labper tilt_probe auto dz=0          붓기 위치 높이 (mm 위로). 기본 5 (2026-12-13 사용자 요청):
#                                                원래 자세는 입구가 받는 병에 닿게 잡혀 있어 끝에서 받는 병이 병을 밀어 올림 -> 힘을 못 잼.
#                                                이 프로그램에서만 붓기 위치 Z 를 올림 (pour_move 값은 그대로, 경로 검사는 올린 위치로)
# [중단] Ctrl+C : 그 자리에서 멈추고 종료 (잡은 병은 놓지 않음)
# [기록] labper/logs/tilt_probe.csv : 읽은 값마다 1줄 (방식, 반복, 방향, 시간, 기울기, J6, Fx Fy Fz, 세운 자세 대비 변화 g)
#        labper/logs/probe_steps.csv : 단계마다 1줄
#        pour.db : 끝난 뒤 받는 병 무게를 물음. 입력하면(뚜껑 연 병으로 실제 부은 경우) note "tilt_probe A cont" 로 한 줄 남김.
#                  막은 병이면 그냥 Enter (남기지 않음)
#        /labper/probe 토픽 : 읽은 값마다 JSON 하나 (이미 읽은 값을 알리기만 함). 관제 PC 수집기가 녹화 파일 줄에 "probe" 로 실어 MinIO 로 올림
#                             (LABPER_RECORD=0 이면 안 보냄)
# ============================================================
import datetime
import json
import math
import os
import sys
import time

import rclpy
from rclpy.signals import SignalHandlerOptions
import DR_init

from labper import pour_db, pour_move, run_signal
from labper.pour_move import POS_TOL, ROT_TOL, pos_gap, rot_gap
from labper.pour_move import CARRY, POUR_SLOW, ROBOT_ID, TILT_DEG, TILT_HOLD, LOG_DIR, RunLog, append_csv, r2, stop_robot

G = 9.80665
READ_DT = 0.1        # 연속 방식: 한 번 읽고(힘+관절값) 다음 읽기까지 쉬는 시간 (s). 응답 시간까지 합쳐 약 0.2 초마다
HOLD_BASE = -64.2    # 막은 병 11 회: 유지 구간 Fz - 기울이던 Fz(100~123°) 평균 (g). 2026-12-13 실제 로봇
                     # (510 g 원래 높이 8 회 -66.8 sd 7.8, 500 g +5 mm 고친 코드 3 회 -57.1 sd 7.1. 멈춘 뒤 약 0.8 초 걸려 바뀌고 그 뒤 일정)
                     # 뚜껑 연 병에서 (유지 - 기울이던 값) - HOLD_BASE = 빠진 무게. +5 mm 1 회: 예측 109 g, 저울 110 g
BIN = 5.0            # 끝난 뒤 요약: 이 각도(도)마다 묶어서 반복끼리 비교


def main():
    args = sys.argv[1:]
    auto = "auto" in args
    opts = dict(a.split("=", 1) for a in args if "=" in a)
    usage = "쓰는 법: tilt_probe [auto] [rep=3] [mode=cont|step] [step=10] [dz=5]"
    if any(a != "auto" and "=" not in a for a in args) or set(opts) - {"step", "rep", "mode", "dz"}:
        sys.exit(usage)
    mode = opts.get("mode", "cont")
    try:
        step, rep, dz = float(opts.get("step", 10)), int(opts.get("rep", 3)), float(opts.get("dz", 5))
    except ValueError:
        sys.exit("step, dz 는 숫자, rep 는 정수")
    if not (0.0 <= dz <= 30.0):
        sys.exit("dz 는 0~30 mm")
    label = mode if dz == 0 else f"{mode}+{dz:g}mm"       # 기록(방식 칸, pour.db note)에 붓기 높이를 같이 남김
    base_x = list(pour_move.POUR_X)
    pour_move.POUR_X = base_x[:2] + [base_x[2] + dz] + base_x[3:]   # pour_poses() 가 이 값을 읽음 (이 실행에서만)
    if mode not in ("cont", "step") or not (2.0 <= step <= TILT_DEG) or not (1 <= rep <= 10):
        sys.exit(usage + f"  (step 2~{TILT_DEG:g} 도, rep 1~10)")
    n = math.ceil(TILT_DEG / step)
    angles = [TILT_DEG * i / n for i in range(n + 1)]       # 계단 방식: 0 ~ TILT_DEG 를 같은 간격으로

    print(f"붓기 위치: Z {base_x[2]:.2f} -> {pour_move.POUR_X[2]:.2f} mm (+{dz:g})", flush=True)
    if mode == "cont":
        sweep = TILT_DEG / POUR_SLOW + 2.0
        print(f"기울기 힘 시험 (연속): A 병, 0 -> {TILT_DEG:g}° 를 {POUR_SLOW:g}°/s 로 기울이고 {TILT_HOLD:g} 초 -> 세우기, x {rep} 번 "
              f"(한 번 약 {2 * sweep + TILT_HOLD:.0f} 초)", flush=True)
    else:
        print(f"기울기 힘 시험 (계단): A 병, 0 -> {TILT_DEG:g}° 를 {n} 칸 ({TILT_DEG / n:.2f}° 씩), 기울이기+세우기 x {rep} 번 "
              f"(지점 {(2 * n + 1) * rep} 개, 약 {(2 * n + 1) * rep * 4.5 / 60:.0f} 분)", flush=True)
    try:
        s = input("붓는 병 무게(g, 병 포함)를 입력 (모르면 그냥 Enter, 취소 Ctrl+C): ").strip().replace(",", "")
        bottle_g = float(s) if s else None
    except (KeyboardInterrupt, EOFError, ValueError) as e:
        print(f"\n취소 ({'숫자가 아님' if isinstance(e, ValueError) else 'Ctrl+C'})", flush=True)
        sys.exit(1)

    started_at = datetime.datetime.now().strftime("%Y-%m-%d %H:%M:%S")
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    node = rclpy.create_node("tilt_probe", namespace=ROBOT_ID)
    DR_init.__dsr__node = node
    log = RunLog(auto, prefix="probe_")
    sig = run_signal.RunSignal("tilt_probe").start()
    pub = None
    if os.environ.get("LABPER_RECORD", "1") != "0":
        from std_msgs.msg import String
        pub = node.create_publisher(String, "/labper/probe", 100)
    points = []          # (반복, 방향, 기울기, Fz 를 g 로 바꾼 값). 요약은 반복마다의 기준이 아닌 그대로의 Fz 로 비교
    way_name = {"tilt": "기울이기", "hold": "유지", "back": "세우기"}

    def record(r, k, way, t, ang, j6, f, ref):
        dz = (f[2] - ref[2]) / G * 1000.0
        dn = (math.hypot(*f) - math.hypot(*ref)) / G * 1000.0
        points.append((r, way, ang, f[2] / G * 1000.0))   # 세운 자세 기준(dz)은 직전 움직임 방향에 따라 달라져서 요약에 안 씀
        append_csv("tilt_probe.csv", {
            "실행ID": log.id, "방식": label, "시각": datetime.datetime.now().strftime("%H:%M:%S.%f")[:-3],
            "병 무게(g)": r2(bottle_g), "반복": r, "순서": k, "방향": way_name[way], "t(s)": r2(t),
            "기울기(deg)": r2(ang), "J6(deg)": r2(j6),
            "Fx(N)": round(f[0], 3), "Fy(N)": round(f[1], 3), "Fz(N)": round(f[2], 3), "|F|(N)": round(math.hypot(*f), 3),
            "Fz 변화(g)": r2(dz), "|F| 변화(g)": r2(dn)})
        if pub:
            try:                                       # 보내기 실패가 시험을 막으면 안 됨
                from std_msgs.msg import String
                pub.publish(String(data=json.dumps({
                    "run": sig.run_id, "id": log.id, "mode": label, "dz": dz, "rep": r, "k": k, "way": way, "t": round(t, 3),
                    "tilt": round(ang, 2), "j6": round(j6, 2), "f": [round(v, 3) for v in f], "dz_g": round(dz, 1),
                    "bottle_g": bottle_g}, ensure_ascii=False)))
            except Exception:
                pass
        return dz

    def probe(dr, line, force, pos, tilted, real, log):
        from DR_common2 import posx
        if not real:
            print("   (가상 로봇: 힘을 읽을 수 없어 움직이기만 함)", flush=True)

        def read_now():
            """움직이는 중 한 번 읽기: 힘(베이스) 다음 관절값. 둘 다 응답을 받은 뒤 돌아옴. 못 읽으면 None"""
            try:
                f = dr.get_tool_force(dr.DR_BASE)
                q = dr.get_current_posj()
                if isinstance(f, (list, tuple)) and len(f) >= 3:
                    return [float(v) for v in f[:3]], float(q[5])
            except Exception:
                pass
            return None

        def sweep_cont(r, way, target, j6_0, ref, k0, t0):
            """target 까지 한 번에 움직이며 읽음 (way=hold 면 움직이지 않고 TILT_HOLD 초 동안 읽음)"""
            k = k0
            if way == "hold":
                end = time.monotonic() + TILT_HOLD
                while time.monotonic() < end:
                    got = read_now() if real else None
                    if got:
                        k += 1
                        record(r, k, way, time.monotonic() - t0, got[1] - j6_0, got[1], got[0], ref)
                    time.sleep(READ_DT)
                return k
            if dr.amovel(posx(target), vel=[POUR_SLOW, POUR_SLOW], acc=[POUR_SLOW, POUR_SLOW], ref=dr.DR_BASE) != 0:
                raise RuntimeError(f"{way_name[way]} 이동 명령 실패")
            ts = time.monotonic()
            while dr.check_motion() == 0 and time.monotonic() - ts < 2.0:   # 출발 기다림 (pour_move.finish 와 같음)
                time.sleep(0.02)
            done = 0
            while done < 3:
                if dr.check_motion() == 0:
                    done += 1
                    time.sleep(0.05)
                    continue
                done = 0
                got = read_now() if real else None
                if got:
                    k += 1
                    record(r, k, way, time.monotonic() - t0, got[1] - j6_0, got[1], got[0], ref)
                time.sleep(READ_DT)
            # 도착 확인: 위치를 직접 읽어 봄 (예전에는 pour_move 의 line 을 다시 불렀는데, 이미 도착해 있으면
            # "출발 기다림" 2 초 + 확인으로 약 3 초 동안 힘을 못 읽었음. 그때가 자갈이 쏟아지는 순간이라 빠지면 안 됨)
            if dr.get_robot_state() != 1:
                raise RuntimeError(f"{way_name[way]} 중 로봇이 멈춤: 펜던트 알람 확인")
            now = dr.get_current_posx(dr.DR_BASE)[0]
            if pos_gap(now, target) > POS_TOL or rot_gap(now, target) > ROT_TOL:
                line(target, [POUR_SLOW, POUR_SLOW])  # 모자라게 멈췄을 때만 pour_move 방식으로 다시 보냄 (드묾)
            return k

        for r in range(1, rep + 1):
            j6_0 = float(dr.get_current_posj()[5])
            ref = force() if real else None           # 이번 반복의 세운 자세(0°) 힘, 멈춘 상태 6 번 평균
            if real and ref is None:
                raise RuntimeError("세운 자세에서 힘을 못 읽음")
            if mode == "cont":
                run_signal.phase(f"probe_tilt {r}/{rep} 연속")
                t0 = time.monotonic()
                k = sweep_cont(r, "tilt", tilted, j6_0, ref, 0, t0)
                k = sweep_cont(r, "hold", None, j6_0, ref, k, t0)
                k = sweep_cont(r, "back", pos, j6_0, ref, k, t0)
                if real:
                    mine = [p for p in points if p[0] == r]
                    top = [p[3] for p in mine if p[1] == "hold"]
                    top = top[len(top) // 2:]           # 유지 뒤쪽 절반만: 멈춘 직후엔 자갈이 아직 나오고 힘도 흔들림
                    late = [p[3] for p in mine if p[1] == "tilt" and 100.0 <= p[2] < 123.0]
                    if top and late:
                        d = sum(top) / len(top) - sum(late) / len(late)
                        print(f"   [{r}/{rep}] 읽은 값 {len(mine)} 개 | 유지 - 기울이던 값 {d:+.0f} g "
                              f"-> 빠진 무게 추정 약 {d - HOLD_BASE:.0f} g (막은 병이면 0 근처, 입구가 닿으면 못 믿음)", flush=True)
                continue
            seq = [("tilt", a) for a in angles] + [("back", a) for a in reversed(angles[:-1])]
            for k, (way, ang) in enumerate(seq, 1):
                run_signal.phase(f"probe_tilt {r}/{rep} {way_name[way]} {ang:.1f}")
                line(pos[:5] + [pos[5] + ang], [POUR_SLOW, POUR_SLOW])
                f = force() if real else None
                j6 = float(dr.get_current_posj()[5])
                if f is None:
                    print(f"   [{r}/{rep}] {way_name[way]} {ang:6.1f}°  J6 {j6:7.2f}  힘 못 읽음", flush=True)
                    continue
                dz = record(r, k, way, 0.0, ang, j6, f, ref)
                print(f"   [{r}/{rep}] {way_name[way]} {ang:6.1f}°  J6 {j6:7.2f}  Fx {f[0]:7.2f} Fy {f[1]:7.2f} Fz {f[2]:7.2f} N  "
                      f"Fz 변화 {dz:+6.0f} g", flush=True)

    result, error, code = "오류", "", 1
    try:
        pour_move.run(node, auto, log, bottles="A", tilt_probe=probe)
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
        log.end(result)
        sig.stop(result)
        print(f"결과: {result} {error} | 읽은 값 {len(points)} 개 | 기록: {LOG_DIR}/tilt_probe.csv (실행ID {log.id})", flush=True)
        # 방향마다, 각도 BIN 도 칸마다: 반복별 평균을 내고 반복끼리 얼마나 벌어지는지 (곡선이 겹치는지)
        if points:
            print(f"방향·각도별 Fz (g 로 환산): 반복별 평균의 최소 ~ 최대 (벌어짐). 벌어짐이 작을수록 기준 곡선을 빼는 방식이 통함", flush=True)
            for way in ("tilt", "hold", "back"):
                rows = [p for p in points if p[1] == way]
                if not rows:
                    continue
                print(f"  [{way_name[way]}]", flush=True)
                bins = sorted({int(p[2] // BIN) for p in rows}) if way != "hold" else [None]
                for b in bins:
                    per = {}
                    for p in rows:
                        if b is None or int(p[2] // BIN) == b:
                            per.setdefault(p[0], []).append(p[3])
                    means = [sum(v) / len(v) for v in per.values()]
                    name = "최대 기울기" if b is None else f"{b * BIN:5.0f}~{(b + 1) * BIN:3.0f}°"
                    print(f"   {name}  {min(means):+6.0f} ~ {max(means):+6.0f}  ({max(means) - min(means):4.0f}, 반복 {len(means)} 번)",
                          flush=True)
        # 뚜껑 연 병으로 실제 부었으면 받는 병 무게를 pour.db 에 (pour_unit 과 같은 칸, note 로 구분)
        try:
            after = pour_db.ask_weights("붓기 후 (막은 병이면 그냥 Enter)", ("recv",))
        except (KeyboardInterrupt, EOFError):
            after = {}
        if after.get("recv") is not None:
            motion = sum(x[2] for x in log.rows)
            total = (datetime.datetime.now() - datetime.datetime.strptime(started_at, "%Y-%m-%d %H:%M:%S")).total_seconds()
            path, saved = pour_db.save("probe_" + log.id, started_at, auto, result, error, round(total, 2), round(motion, 2),
                                       {"a": bottle_g}, after, f"tilt_probe A {label}", TILT_DEG, POUR_SLOW, TILT_HOLD,
                                       log.robot_g.get("A"), None, CARRY, log.robot_gz.get("A"), None)
            print(f"무게 기록: {path}" if path else f"무게 기록 실패: {saved}", flush=True)
        node.destroy_node()
        rclpy.shutdown()
    sys.exit(code)


if __name__ == "__main__":
    main()
