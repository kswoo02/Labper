# -*- coding: utf-8 -*-
# ============================================================
# pour_target: 목표량 붓기 시험 - "일정한 양을 부을 수 있는가" (2026-12-13)
#   동작: tilt_probe 와 같음 (A 병 잡기 -> 들기 -> 경유점 -> 붓기 위치, 입구는 받는 병에서 dz 만큼 띄움). 붓기 단계만 바꿈:
#     1) START 도까지 한 번에 기울이며 힘을 읽음 (자갈이 나오기 전. 이 구간 Fz 평균이 "붓기 전" 기준)
#     2) 그 뒤 STEP 도씩 더 기울이고, 멈출 때마다 SETTLE 초 기다린 뒤 MEAS 초 동안 읽어 빠진 양을 계산
#        빠진 양 = (멈춘 Fz - 붓기 전 Fz) - HOLD_BASE   (tilt_probe 와 같은 방법, HOLD_BASE 는 막은 병으로 잰 멈춤 차이)
#     3) 빠진 양이 (목표 - LEAD) 이상이면 바로 세움. 끝 각도(TILT_DEG)까지 가도 모자라면 그 자리에서 재며 MAX_HOLD 초까지 기다림
#   왜 계단식: 500 g 병은 약 120.5° 부터 나오기 시작해 끝 각도에 닿은 뒤 1 초 안에 약 100 g 이 나옴 (16:41 기록).
#             끝까지 한 번에 기울이면 100 g 아래로는 못 끊음. 또 멈춘 뒤 약 0.8 초는 힘이 바뀌는 중이라 기다렸다 잼.
#   LEAD: 세우는 동안 더 나오는 양 (모름 -> 처음엔 0, 결과를 보고 정함)
#   mode=shake (2026-12-13 추가): 계단식은 자갈이 한 번에 55~100 g 쏟아져 반복이 안 됨 (60 g, 102 g).
#     그래서 쏟아지기 직전 각도(base, 기본 119°)에서 살짝 흔들어 조금씩 떨어뜨리고 매번 잼:
#     base -> base-amp -> base (흔들기 1 번, shake_vel 도/s, 끝은 기울이는 방향이라 HOLD_BASE 그대로 씀)
#     빠진 양이 idle 번 연속 3 g 도 안 늘면 base 를 1° 올림 (base+amp... 아님, base 는 TILT_DEG 를 넘지 않음). 최대 cycles 번
# !! 로봇과 그리퍼가 움직임. 비상정지 버튼에 손을 두고 실행할 것. 뚜껑 연 병, 받는 병은 비워 둘 것 !!
#
# [준비] tilt_probe 와 같음
# [실행]
#   ros2 run rokey pour_target target=80 auto            목표 80 g
#   ros2 run rokey pour_target target=80 auto lead=10    세우는 동안 더 나오는 양을 10 g 으로 보고 일찍 세움
#   mode=bump (2026-12-13 추가): 흔들기는 자갈이 다져져 10 g 만 나옴. 계단(0.5°)은 그대로, 각 칸에서 멈춘 뒤
#     위로 bump_mm 들었다 원래 높이로 내리기를 bumps 번 (bump_vel mm/s, 각도는 그대로) -> 재기. 아래로는 안 감 (받는 병과 5 mm).
#     bump_from° 아래에서는 안 함. 끝이 내려오는 동작이라 멈춤 차이가 다를 수 있어 막은 병으로 잰 값을 hold_base= 로 줌
#   ros2 run rokey pour_target target=200 auto max_hold=0 mode=bump step=0.5 start=118   막은 병으로 기준 재기
#   mode=rock (2026-12-13 추가, 사용자 생각): 각도를 앞뒤로 돌려 쏟아짐을 끊음. 0.5° 씩 천천히 기울이고, 멈춘 뒤 기다리는 동안
#     Fz 가 오르면(자갈이 나가기 시작) 바로 back° 되돌려(back_vel°/s) 흐름을 끊고, 1 초 뒤 같은 각도로 다시 천천히 기울여 잼.
#     재는 값은 늘 기울이는 방향으로 다가가 멈춘 뒤라 HOLD_BASE 그대로. 한 각도에서 tries 번까지 되돌림
#     멈출 때는 Fz 가 내려가는 게 정상(-50 g 쯤), 나가기 시작하면 오름 -> 기다리는 동안 최저값보다 flow_g 넘게 오르면 나감으로 봄
#   max_deg= (2026-12-13 추가): 끝 각도를 TILT_DEG 보다 크게. 입구가 더 내려가 받는 병에 닿을 수 있어 dz 10 mm 이상일 때만,
#     처음엔 ask (칸마다 Enter, q 면 세움) 로 눈으로 보며 안전한 각도를 찾음 (계산으로 확인 안 함)
#   ros2 run rokey pour_target target=400 auto ask max_hold=0 step=1 start=118 max_deg=135 dz=15     빈/막은 병으로 각도 찾기
#   mode=wave (2026-12-13 추가, 사용자가 원한 방식): 내려갔다 올라갔다 반복하며 조금씩 내려감.
#     지금 각도 -> +fwd° 내려가기(천천히) -> 재기 -> 목표 아니면 -bk° 올라오기 -> 다시 +fwd° ... (한 번에 fwd-bk° 씩 더 기울어짐)
#     재는 건 늘 내려가서 멈춘 뒤 (기울이는 방향이라 HOLD_BASE 그대로)
#   ros2 run rokey pour_target target=60 auto max_hold=0 mode=wave start=118 fwd=1.5 bk=1.0
#   ros2 run rokey pour_target target=60 auto max_hold=0 mode=rock step=0.5 start=118
#   ros2 run rokey pour_target target=80 auto mode=shake         흔들어 조금씩 (base=119 amp=3 shake_vel=20 idle=2 cycles=20)
#   옵션: start=116 (한 번에 가는 각도), step=1.5 (계단 도), settle=1.0, meas=0.5 (s), max_hold=8 (s), dz=5 (mm)
# [기록] rokey/logs/pour_target.csv : 읽은 값마다 1줄 (단계, 각도, Fz, 그때의 빠진 양 추정)
#        pour.db : 끝난 뒤 받는 병 무게를 물어 note "pour_target A 80g lead0 +5mm" 로 남김
#        /labper/probe : 읽은 값마다 JSON (관제 PC 수집기가 MinIO 녹화에 실음)
# ============================================================
import datetime
import json
import os
import sys
import time

import rclpy
from rclpy.signals import SignalHandlerOptions
import DR_init

from rokey import pour_db, pour_move, run_signal
from rokey.pour_move import POS_TOL, ROT_TOL, pos_gap, rot_gap
from rokey.pour_move import CARRY, POUR_SLOW, ROBOT_ID, TILT_DEG, LOG_DIR, RunLog, append_csv, r2, stop_robot
from rokey.tilt_probe import G, HOLD_BASE, READ_DT


def main():
    args = sys.argv[1:]
    auto, ask = "auto" in args, "ask" in args
    opts = dict(a.split("=", 1) for a in args if "=" in a)
    keys = {"target", "lead", "start", "step", "settle", "meas", "max_hold", "dz", "mode", "base", "amp", "shake_vel", "idle", "cycles",
            "bump_mm", "bump_vel", "bumps", "bump_from", "hold_base",
            "back", "back_vel", "flow_g", "tries", "fwd", "bk", "wave_vel", "max_deg"}
    usage = ("쓰는 법: pour_target target=80 [auto] [mode=step|shake|bump|rock|wave] [lead=0] [start=116] [step=1.5] [settle=1.0] [meas=0.5] "
             "[max_hold=8] [dz=5] [base=119] [amp=3] [shake_vel=20] [idle=2] [cycles=20] "
             "[bump_mm=3] [bump_vel=30] [bumps=2] [bump_from=120] [hold_base=-64.2] [back=3] [back_vel=15] [flow_g=12] [tries=2] [fwd=1.5] [bk=1.0] [wave_vel=7] [max_deg=123.88] [ask]")
    if "target" not in opts or any(a not in ("auto", "ask") and "=" not in a for a in args) or set(opts) - keys:
        sys.exit(usage)
    try:
        target, lead = float(opts["target"]), float(opts.get("lead", 0))
        start, step = float(opts.get("start", 116)), float(opts.get("step", 1.5))
        settle, meas, max_hold = float(opts.get("settle", 1.0)), float(opts.get("meas", 0.5)), float(opts.get("max_hold", 8))
        dz = float(opts.get("dz", 5))
        mode = opts.get("mode", "step")
        base0, amp, shake_vel = float(opts.get("base", 119)), float(opts.get("amp", 3)), float(opts.get("shake_vel", 20))
        idle_max, cycles = int(opts.get("idle", 2)), int(opts.get("cycles", 20))
        bump_mm, bump_vel = float(opts.get("bump_mm", 3)), float(opts.get("bump_vel", 30))
        bumps, bump_from = int(opts.get("bumps", 2)), float(opts.get("bump_from", 120))
        hold_base = float(opts.get("hold_base", HOLD_BASE))
        back, back_vel = float(opts.get("back", 3)), float(opts.get("back_vel", 15))
        flow_g, tries = float(opts.get("flow_g", 12)), int(opts.get("tries", 2))
        fwd, bk, wave_vel = float(opts.get("fwd", 1.5)), float(opts.get("bk", 1.0)), float(opts.get("wave_vel", 7))
        top = float(opts.get("max_deg", TILT_DEG))
    except ValueError:
        sys.exit(usage + "  (숫자로)")
    if not (10 <= target <= 400 and 0 <= lead < target and 60 <= start < TILT_DEG and 0.5 <= step <= 10
            and 0.5 <= settle <= 5 and 0.2 <= meas <= 3 and 0 <= max_hold <= 30 and 0 <= dz <= 30):
        sys.exit(usage + f"  (target 10~400, lead < target, start 60~{TILT_DEG:g}, step 0.5~10, dz 0~30)")
    if not (0.5 <= bump_mm <= 10 and 5 <= bump_vel <= 60 and 1 <= bumps <= 5 and -200 <= hold_base <= 100):
        sys.exit(usage + "  (bump_mm 0.5~10, bump_vel 5~60, bumps 1~5, hold_base -200~100)")
    if not (0.5 <= back <= 15 and 2 <= back_vel <= 30 and 3 <= flow_g <= 100 and 0 <= tries <= 5):
        sys.exit(usage + "  (back 0.5~15, back_vel 2~30, flow_g 3~100, tries 0~5)")
    if not (TILT_DEG - 30 <= top <= 140 and start < top):
        sys.exit(usage + f"  (max_deg {TILT_DEG - 30:g}~140, start < max_deg)")
    if top > TILT_DEG + 1e-6 and dz < 10:
        sys.exit(usage + f"  (max_deg 가 {TILT_DEG:g}° 보다 크면 입구가 받는 병에 닿을 수 있어 dz=10 이상으로 띄워야 함)")
    if not (0.3 <= bk < fwd <= 10 and 2 <= wave_vel <= 20):
        sys.exit(usage + "  (wave: 0.3 <= bk < fwd <= 10, wave_vel 2~20)")
    if mode not in ("step", "shake", "bump", "rock", "wave") or not (start <= base0 <= TILT_DEG and 0.5 <= amp <= 10 and base0 - amp >= start - 10
                                              and 2 <= shake_vel <= 40 and 1 <= idle_max <= 10 and 1 <= cycles <= 60):
        sys.exit(usage + f"  (shake: start <= base <= {TILT_DEG:g}, amp 0.5~10, shake_vel 2~40, idle 1~10, cycles 1~60)")
    base_x = list(pour_move.POUR_X)
    pour_move.POUR_X = base_x[:2] + [base_x[2] + dz] + base_x[3:]     # 이 실행에서만 붓기 위치를 올림 (pour_poses 가 읽음)
    label = f"{target:g}g lead{lead:g} +{dz:g}mm" + (f" max{top:g}" if abs(top - TILT_DEG) > 1e-6 else "") + (f" shake{base0:g}/{amp:g}/{shake_vel:g}" if mode == "shake" else "") \
        + (f" bump{bump_mm:g}mm/{bump_vel:g}/x{bumps}@{bump_from:g} step{step:g} hb{hold_base:g}" if mode == "bump" else "") \
        + (f" rock{back:g}/{back_vel:g} flow{flow_g:g} step{step:g}" if mode == "rock" else "") \
        + (f" wave+{fwd:g}/-{bk:g} v{wave_vel:g}" if mode == "wave" else "")
    print(f"목표량 붓기: 목표 {target:g} g (세우기 시작 {target - lead:g} g), {start:g}° 까지 한 번에 -> {step:g}° 씩, "
          f"멈추면 {settle:g} 초 기다린 뒤 {meas:g} 초 재기, 끝 {top:g}° 에서 최대 {max_hold:g} 초 | 붓기 위치 +{dz:g} mm", flush=True)
    if mode == "wave":
        print(f"  오르내리기: +{fwd:g}° 내려가 재고 -{bk:g}° 올라오기 반복 (한 번에 {fwd - bk:g}° 씩 더, {wave_vel:g}°/s)", flush=True)
    if mode == "rock":
        print(f"  되돌리기: 멈춘 뒤 Fz 가 {flow_g:g} g 넘게 오르면 {back:g}° 되돌림 ({back_vel:g}°/s) -> 다시 기울여 재기, 한 각도에서 {tries} 번까지", flush=True)
    if mode == "bump":
        print(f"  톡톡: {bump_from:g}° 부터 칸마다 위로 {bump_mm:g} mm 들었다 내리기 {bumps} 번 ({bump_vel:g} mm/s), 기준 차이 {hold_base:g} g", flush=True)
    if mode == "shake":
        print(f"  흔들기: {base0:g}° 에서 -{amp:g}° 갔다 오기 ({shake_vel:g}°/s), {idle_max} 번 연속 안 나오면 1° 더, 최대 {cycles} 번", flush=True)
    try:
        s = input("붓는 병 무게(g, 병 포함)를 입력 (모르면 그냥 Enter, 취소 Ctrl+C): ").strip().replace(",", "")
        bottle_g = float(s) if s else None
    except (KeyboardInterrupt, EOFError, ValueError) as e:
        print(f"\n취소 ({'숫자가 아님' if isinstance(e, ValueError) else 'Ctrl+C'})", flush=True)
        sys.exit(1)

    started_at = datetime.datetime.now().strftime("%Y-%m-%d %H:%M:%S")
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    node = rclpy.create_node("pour_target", namespace=ROBOT_ID)
    DR_init.__dsr__node = node
    log = RunLog(auto, prefix="target_")
    sig = run_signal.RunSignal("pour_target").start()
    pub = None
    if os.environ.get("LABPER_RECORD", "1") != "0":
        from std_msgs.msg import String
        pub = node.create_publisher(String, "/labper/probe", 100)
    out = {"est": None, "angle": None, "why": "", "steps": 0}     # 마지막으로 잰 빠진 양, 세운 각도, 세운 이유

    def probe(dr, line, force, pos, tilted, real, log):
        from DR_common2 import posx
        if not real:
            raise RuntimeError("가상 로봇에서는 힘을 못 읽어 시험할 수 없음")
        t0, j6_0, k = time.monotonic(), float(dr.get_current_posj()[5]), [0]
        state = {"ref": None}

        def read(phase):
            """힘(베이스) 다음 관절값, 응답 받은 뒤 돌아옴. 기록하고 (Fz g, 기울기) 반환. 못 읽으면 None"""
            try:
                f = dr.get_tool_force(dr.DR_BASE)
                q = dr.get_current_posj()
                if not (isinstance(f, (list, tuple)) and len(f) >= 3):
                    return None
            except Exception:
                return None
            fz, ang = float(f[2]) / G * 1000.0, float(q[5]) - j6_0
            est = None if state["ref"] is None else (fz - state["ref"]) - hold_base
            k[0] += 1
            row = {"실행ID": log.id, "시각": datetime.datetime.now().strftime("%H:%M:%S.%f")[:-3], "목표(g)": target, "lead(g)": lead,
                   "병 무게(g)": r2(bottle_g), "순서": k[0], "단계": phase, "t(s)": r2(time.monotonic() - t0),
                   "기울기(deg)": r2(ang), "Fx(N)": round(float(f[0]), 3), "Fy(N)": round(float(f[1]), 3), "Fz(N)": round(float(f[2]), 3),
                   "빠진 양 추정(g)": r2(est) if phase.startswith("재기") else ""}
            append_csv("pour_target.csv", row)
            if pub:
                try:
                    from std_msgs.msg import String
                    pub.publish(String(data=json.dumps({"run": sig.run_id, "id": log.id, "prog": "pour_target", "target": target,
                                                        "phase": phase, "t": row["t(s)"], "tilt": round(ang, 2),
                                                        "f": [round(float(v), 3) for v in f[:3]], "est_g": row["빠진 양 추정(g)"]},
                                                       ensure_ascii=False)))
                except Exception:
                    pass
            return fz, ang

        def go(c_deg, phase, vel=POUR_SLOW):
            """붓기 위치에서 C 를 c_deg 만큼 기울인 자세까지 한 번에 움직이며 읽음. 도착은 위치를 직접 읽어 확인"""
            target_x = pos[:5] + [pos[5] + c_deg]
            acc = vel if vel <= POUR_SLOW else vel * 3                       # 흔들기는 짧게 끊어 움직여야 해서 가속을 크게
            if dr.amovel(posx(target_x), vel=[POUR_SLOW, vel], acc=[POUR_SLOW, acc], ref=dr.DR_BASE) != 0:
                raise RuntimeError(f"{phase} 이동 명령 실패")
            ts = time.monotonic()
            while dr.check_motion() == 0 and time.monotonic() - ts < 2.0:
                time.sleep(0.02)
            got, done = [], 0
            while done < 3:
                if dr.check_motion() == 0:
                    done += 1
                    time.sleep(0.05)
                    continue
                done = 0
                v = read(phase)
                if v:
                    got.append(v)
                time.sleep(READ_DT)
            if dr.get_robot_state() != 1:
                raise RuntimeError(f"{phase} 중 로봇이 멈춤: 펜던트 알람 확인")
            now = dr.get_current_posx(dr.DR_BASE)[0]
            if pos_gap(now, target_x) > POS_TOL or rot_gap(now, target_x) > ROT_TOL:
                line(target_x, [POUR_SLOW, POUR_SLOW])
            return got

        def bump(c_deg, phase):
            """각도는 그대로, 위로 bump_mm 들었다 원래 높이로 bumps 번. 짧은 움직임이라 움직이는 동안만 읽고 바로 다음으로"""
            home = pos[:5] + [pos[5] + c_deg]
            for i in range(bumps):
                for up in (bump_mm, 0.0):
                    tx = home[:2] + [home[2] + up] + home[3:]
                    if dr.amovel(posx(tx), vel=[bump_vel, POUR_SLOW], acc=[bump_vel * 4, POUR_SLOW], ref=dr.DR_BASE) != 0:
                        raise RuntimeError(f"{phase} 이동 명령 실패")
                    ts, seen = time.monotonic(), False
                    while time.monotonic() - ts < 3.0:
                        moving = dr.check_motion() != 0
                        read(f"{phase} {i + 1}{'올림' if up else '내림'}")
                        if moving:
                            seen = True
                        elif seen or time.monotonic() - ts > 0.6:
                            break
                        time.sleep(0.03)
            if dr.get_robot_state() != 1:
                raise RuntimeError(f"{phase} 중 로봇이 멈춤: 펜던트 알람 확인")
            now = dr.get_current_posx(dr.DR_BASE)[0]
            if pos_gap(now, home) > POS_TOL or rot_gap(now, home) > ROT_TOL:
                line(home, [POUR_SLOW, POUR_SLOW])

        def say(txt):
            print(txt, flush=True)

        def weigh(phase, watch=False):
            """멈춘 채 settle 초 기다리며 읽고(기록만), meas 초 동안 읽은 Fz 평균으로 빠진 양 계산.
            watch: 기다리는 동안 Fz 가 최저값보다 flow_g 넘게 오르면 바로 None (자갈이 나가기 시작)"""
            end, low = time.monotonic() + settle, None
            while time.monotonic() < end:
                v = read("기다림 " + phase)
                if watch and v:
                    low = v[0] if low is None else min(low, v[0])
                    if v[0] - low > flow_g:
                        return None
                time.sleep(READ_DT)
            vals, end = [], time.monotonic() + meas
            while time.monotonic() < end:
                v = read("재기 " + phase)
                if v:
                    vals.append(v[0])
                time.sleep(READ_DT)
            if not vals:
                raise RuntimeError("힘을 못 읽음")
            return sum(vals) / len(vals) - state["ref"] - hold_base

        # 1) start 까지 한 번에. 그 중 (start-15 ~ start-2)° 구간 Fz 평균 = 붓기 전 기준
        got = go(start, f"기울이기 0->{start:g}")
        ref = [fz for fz, ang in got if start - 15.0 <= ang <= start - 2.0]
        if len(ref) < 5:
            raise RuntimeError(f"기준을 못 잡음 (읽은 값 {len(ref)} 개)")
        state["ref"] = sum(ref) / len(ref)
        ang, goal = start, target - lead
        est = weigh(f"{ang:.1f}")
        print(f"   {ang:6.1f}°  빠진 양 {est:+5.0f} g  (자갈이 나오기 전이면 0 근처여야 함)", flush=True)
        if mode == "shake":
            base, idle, last = base0, 0, est
            if base > ang:
                go(base, f"흔들기 자리 {base:.1f}")
                ang, est = base, weigh(f"{base:.1f}")
                say(f"   {ang:6.1f}°  빠진 양 {est:+5.0f} g")
                last = est
            for n in range(1, cycles + 1):
                if est >= goal:
                    break
                out["steps"] = n
                go(base - amp, f"흔들기 {n} 내리기", shake_vel)
                go(base, f"흔들기 {n} 올리기", shake_vel)
                est = weigh(f"흔들기 {n} {base:.1f}")
                say(f"   흔들기 {n:2d} @ {base:5.1f}°  빠진 양 {est:+5.0f} g  (이번 {est - last:+4.0f} g)")
                idle = idle + 1 if est - last < 3.0 else 0
                last = est
                if est < goal and idle >= idle_max and base < TILT_DEG - 1e-6:
                    base, idle = min(TILT_DEG, base + 1.0), 0
                    go(base, f"흔들기 자리 {base:.1f}")
                    est = weigh(f"{base:.1f}")
                    say(f"   {base:6.1f}° 로 올림  빠진 양 {est:+5.0f} g  (이번 {est - last:+4.0f} g)")
                    last = est
            ang = base
            hold_limit = 0.0                                            # 흔들기에서는 끝에서 기다리지 않음
        else:
            hold_limit = max_hold   # (2026-12-13 고침: 여기서 max_hold 에 대입하면 파이썬이 지역 변수로 봐서 step 방식에서 오류가 났음)
        if mode == "wave":
            n = 0
            while est < goal and ang < top - 1e-6:
                n += 1
                out["steps"] = n
                peak = min(top, ang + fwd)
                go(peak, f"내려가기 {n} {peak:.1f}", wave_vel)
                ang, est = peak, weigh(f"{peak:.1f}")
                say(f"   {n:2d} 번째  {peak:6.1f}° 까지 내려감  빠진 양 {est:+5.0f} g")
                if est >= goal or peak >= top - 1e-6:
                    break
                ang = peak - bk
                go(ang, f"올라오기 {n} {ang:.1f}", wave_vel)
            ang = peak if n else ang
        # 2) 계단 (mode=step)
        while mode in ("step", "bump", "rock") and est < goal and ang < top - 1e-6:
            if ask:
                try:
                    ans = input(f"   다음 {min(top, ang + step):.1f}° 로? Enter = 가기, q = 여기서 세우기: ").strip().lower()
                except EOFError:
                    ans = "q"
                if ans == "q":
                    out["why_user"] = f"사용자가 {ang:.1f}° 에서 세움"
                    break
            ang = min(top, ang + step)
            out["steps"] += 1
            go(ang, f"계단 {ang:.1f}")
            if mode == "bump" and ang >= bump_from - 1e-6:
                bump(ang, f"톡톡 {ang:.1f}")
            if mode == "rock":
                n = 0
                while True:
                    e = weigh(f"{ang:.1f}", watch=n < tries)
                    if e is not None:
                        est = e
                        break
                    n += 1
                    say(f"   {ang:6.1f}°  나가기 시작 -> {back:g}° 되돌림 ({n}/{tries})")
                    go(ang - back, f"되돌리기 {n} {ang:.1f}", back_vel)
                    t_end = time.monotonic() + 1.0
                    while time.monotonic() < t_end:
                        read(f"되돌림 기다림 {ang:.1f}")
                        time.sleep(READ_DT)
                    # 되돌린 채로는 재지 않음 (되돌리는 방향은 힘이 크게 다름). 1° 덜 기울인 각도까지 앞으로 가서 재고
                    chk = ang - min(1.0, back / 2)
                    go(chk, f"확인 {n} {chk:.1f}")
                    e = weigh(f"확인 {chk:.1f}")
                    say(f"   {chk:6.1f}°  빠진 양 {e:+5.0f} g  (되돌린 뒤 확인)")
                    if e >= goal:
                        est, ang = e, chk
                        break
                    go(ang, f"다시 기울이기 {n} {ang:.1f}")
                if est >= goal:
                    break
                print(f"   {ang:6.1f}°  빠진 양 {est:+5.0f} g", flush=True)
                continue
            est = weigh(f"{ang:.1f}")
            print(f"   {ang:6.1f}°  빠진 양 {est:+5.0f} g", flush=True)
        # 3) 끝 각도에서도 모자라면 그 자리에서 재며 기다림
        t_hold = time.monotonic()
        while not out.get("why_user") and est < goal and time.monotonic() - t_hold < hold_limit:
            vals, end = [], time.monotonic() + meas
            while time.monotonic() < end:
                v = read(f"재기 끝 {ang:.1f}")
                if v:
                    vals.append(v[0])
                time.sleep(READ_DT)
            if vals:
                est = sum(vals) / len(vals) - state["ref"] - hold_base
                print(f"   {ang:6.1f}°  {time.monotonic() - t_hold:4.1f} s  빠진 양 {est:+5.0f} g", flush=True)
        out["est"], out["angle"] = est, ang
        out["why"] = ("목표 도달" if est >= goal else
                      (f"흔들기 {cycles} 번 해도 모자람" if mode == "shake" else f"끝 각도에서 {hold_limit:g} 초 기다려도 모자람"))
        out["why"] = f"[{mode}] " + out.get("why_user", out["why"])
        print(f"   세우기: {out['why']} (빠진 양 {est:.0f} g, {ang:.1f}°)", flush=True)
        # 4) 세우기 (읽기만 함, 세우는 동안 더 나오는 양은 저울 값과 비교해서 봄)
        go(0.0, "세우기")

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
        est, stop_ang = out["est"], out["angle"]
        est_txt = "-" if est is None else f"{est:.0f} g"
        ang_txt = "-" if stop_ang is None else f"{stop_ang:.1f}°"
        print(f"결과: {result} {error} | 목표 {target:g} g, 세울 때 빠진 양 {est_txt}, 세운 각도 {ang_txt}, "
              f"계단 {out['steps']} 번 | 기록: {LOG_DIR}/pour_target.csv", flush=True)
        try:
            after = pour_db.ask_weights("붓기 후", ("recv",))
        except (KeyboardInterrupt, EOFError):
            after = {}
        recv = after.get("recv")
        if recv is not None:
            poured = recv - 80.0
            print(f"   저울로 부은 양 {poured:.0f} g (받는 병 - 빈 병 80 g) | 목표와 차이 {poured - target:+.0f} g"
                  + ("" if est is None else f" | 세운 뒤 더 나온 양(어림) {poured - est:+.0f} g"), flush=True)
            motion = sum(x[2] for x in log.rows)
            total = (datetime.datetime.now() - datetime.datetime.strptime(started_at, "%Y-%m-%d %H:%M:%S")).total_seconds()
            path, saved = pour_db.save("target_" + log.id, started_at, auto, result, error, round(total, 2), round(motion, 2),
                                       {"a": bottle_g}, after, f"pour_target A {label}", out["angle"], POUR_SLOW, None,
                                       log.robot_g.get("A"), None, CARRY, log.robot_gz.get("A"), None)
            print(f"무게 기록: {path}" if path else f"무게 기록 실패: {saved}", flush=True)
        append_csv("pour_target_runs.csv", {
            "실행ID": log.id, "날짜": started_at, "결과": result, "오류": error, "목표(g)": target, "lead(g)": lead,
            "start(deg)": start, "step(deg)": step, "settle(s)": settle, "meas(s)": meas, "dz(mm)": dz, "병 무게(g)": r2(bottle_g),
            "세운 각도(deg)": r2(out["angle"]), "계단 수": out["steps"], "세울 때 빠진 양(g)": r2(est), "세운 이유": out["why"],
            "받는 병(g)": r2(recv), "저울 부은 양(g)": r2(None if recv is None else recv - 80.0)})
        node.destroy_node()
        rclpy.shutdown()
    sys.exit(code)


if __name__ == "__main__":
    main()
