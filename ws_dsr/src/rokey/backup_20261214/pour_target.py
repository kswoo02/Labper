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
#   mode=live (2026-12-14 추가, 사용자 생각): 원래 붓기처럼 세운 자세부터 끝 각도까지 live_vel(기본 7°/s) 로 멈추지 않고 기울이며
#     0.1 초마다 Fz 를 읽음. (start-15 ~ start-2)° 구간 Fz 평균 = 기준, 움직이는 중 빠진 양 = Fz - 기준.
#     start-2° 부터 win 초 안에 flow_g 넘게 늘거나(확 쏟아짐) 목표에 닿으면: move_stop(부드럽게) -> back° 올림(back_vel) -> 1 초
#     -> 멈춘 각도보다 1° 덜 기울인 곳까지 다시 내려가 멈춰서 정확히 잼 (HOLD_BASE 방식) -> 목표면 세움,
#     모자라면 거기서 다시 같은 속도로 기울임 (사용자 요청). 최대 tries(기본 5) 번, 끝 각도까지 가면 멈춰서 재고 세움
#   ros2 run rokey pour_target target=80 auto max_hold=0 mode=live
#   mode=swing (2026-12-14, 사용자 생각): lo(120)° 와 hi(끝 각도)° 사이를 오가며 맞춤. 0° 로는 안 감.
#     0 -> lo 까지 한 번에 (101~114° 움직이는 중 Fz = 움직이는 중 기준). lo+1 갔다 lo 로 돌아와 멈춰 잰 Fz = 재는 기준.
#     반복: lo -> hi 로 swing_vel 로 내려가며 부음 (움직이는 중 win 초에 flow_g 넘게 늘거나 목표면 바로 멈춤)
#           -> lo 로 back_vel 로 올라와 멈춰 잼 (늘 위에서 올라와 같은 자세, 자갈 안 나오는 각도) -> 목표면 세움. 최대 cycles 번
#     (12-14 고침, 사용자: 115° 기준) lo 기본 115. 재는 건 lo-2 까지 올라갔다 lo 로 '내려와' 멈춘 뒤 (기울이는 방향으로 도착).
#     위에서 올라와 멈춰 재면 정지 마찰에 묻혀 104 g 빠질 때 11 g 로 잼 (20261214_111228). 내려갈 때 처음 0.5 초는 안 보고
#     (멈췄다 움직이면 Fz 약 +100 g 튐) 그 뒤 win 초에 flow_g 넘게 늘거나 목표에 닿으면 바로 멈춤
#   ros2 run rokey pour_target target=80 auto max_hold=0 mode=swing
#   live meas=home (2026-12-14 기본, 사용자 생각): 쏟아짐을 알아채면 멈추고 0°(붓기 전 세운 자세)까지 올려 거기서 잼.
#     붓기 전에 10° 기울였다 0° 로 돌아와 같은 방향으로 도착한 기준 Fz 를 먼저 잼 -> 빠진 양 = 0° Fz - 0° 기준.
#     재는 동안 자갈이 안 나옴 (meas=near 는 예전: 1° 덜 기울인 곳까지 다시 내려가 잼 -> 재려다 또 쏟아짐, 12-14 164 g)
#   mode=wave (2026-12-13 추가, 사용자가 원한 방식): 내려갔다 올라갔다 반복하며 조금씩 내려감.
#     지금 각도 -> +fwd° 내려가기(천천히) -> 재기 -> 목표 아니면 -bk° 올라오기 -> 다시 +fwd° ... (한 번에 fwd-bk° 씩 더 기울어짐)
#     재는 건 늘 내려가서 멈춘 뒤 (기울이는 방향이라 HOLD_BASE 그대로)
#   ros2 run rokey pour_target target=60 auto max_hold=0 mode=wave start=118 fwd=1.5 bk=1.0
#   ros2 run rokey pour_target target=60 auto max_hold=0 mode=rock step=0.5 start=118
#   ros2 run rokey pour_target target=80 auto mode=shake         흔들어 조금씩 (base=119 amp=3 shake_vel=20 idle=2 cycles=20)
#   옵션: start=116 (한 번에 가는 각도), step=1.5 (계단 도), settle=1.0, meas=0.5 (s), max_hold=8 (s), dz=5 (mm)
# [기록] rokey/logs/pour_target.csv : 읽은 값마다 1줄 (단계, 각도, Fz, 그때의 빠진 양 추정)
#        pour.db : 끝난 뒤 받는 병 무게를 물어 note "pour_target A 80g lead0 +5mm" 로 남김
#        /labter/probe : 읽은 값마다 JSON (관제 PC 수집기가 MinIO 녹화에 실음)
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


def move_stop(node, mode=2):
    """dsr_controller2 의 motion/move_stop (2 = 부드럽게 멈춤). 움직이는 중 바로 세울 때. 성공 True"""
    from dsr_msgs2.srv import MoveStop
    cli = node.create_client(MoveStop, "dsr_controller2/motion/move_stop")
    try:
        if not cli.wait_for_service(timeout_sec=1.0):
            return False
        fut = cli.call_async(MoveStop.Request(stop_mode=mode))
        rclpy.spin_until_future_complete(node, fut, timeout_sec=2.0)
        return bool(fut.done() and fut.result() and fut.result().success)
    finally:
        node.destroy_client(cli)


def main():
    args = sys.argv[1:]
    auto, ask = "auto" in args, "ask" in args
    BT = (dict(a.split("=", 1) for a in args if a.startswith("bottle=")).get("bottle", "A")).upper()   # 붓는 병 자리 (12-14 사용자: B 만)
    lift_zero = "lift_zero=0" not in args   # 12-14: 빈손 힘을 병 든 자세에서 잼 (기본 켬, lift_zero=0 이면 예전처럼)
    torque = True                      # 12-14 사용자: 손목 관절 토크도 늘 같이 기록 (pour_target_torque.csv), 화면에도 손목 변화 표시
    opts = dict(a.split("=", 1) for a in args if "=" in a)
    keys = {"target", "lead", "start", "step", "settle", "meas", "max_hold", "dz", "mode", "base", "amp", "shake_vel", "idle", "cycles",
            "bump_mm", "bump_vel", "bumps", "bump_from", "hold_base",
            "back", "back_vel", "flow_g", "tries", "fwd", "bk", "wave_vel", "max_deg", "live_vel", "win", "meas_at", "lo", "hi", "swing_vel", "chunk", "hi_start", "hi_step", "gain_g", "fast_vel", "est_src", "j5_g", "target_is", "lift_zero", "tol", "j5_off", "far_g", "near_g", "near_vel", "bottle"}
    usage = ("쓰는 법: pour_target target=80 [auto] [mode=step|shake|bump|rock|wave|live] [lead=0] [start=116] [step=1.5] [settle=1.0] [meas=0.5] "
             "[max_hold=8] [dz=5] [base=119] [amp=3] [shake_vel=20] [idle=2] [cycles=20] "
             "[bump_mm=3] [bump_vel=30] [bumps=2] [bump_from=120] [hold_base=-64.2] [back=3] [back_vel=15] [flow_g=12] [tries=2] [fwd=1.5] [bk=1.0] [wave_vel=7] [max_deg=123.88] [ask] [torque] [live_vel=7] [win=0.3] [meas_at=home|near] [lo=115] [hi=123.88] [swing_vel=7] [chunk=0] [hi_start=hi] [hi_step=0.5] [gain_g=10] [far_g=40] [near_g=20] [swing: meas_at=home fast_vel=15 est_src=j5|fz j5_g=0.34 j5_off=0 tol=5 near_vel=3 bottle=A|B target_is=total|gravel]")
    if BT not in ("A", "B"):
        sys.exit(usage + "  (bottle 은 A 또는 B)")
    if "target" not in opts or any(a not in ("auto", "ask", "torque", "lift_zero=0") and "=" not in a for a in args) or set(opts) - keys:
        sys.exit(usage)
    try:
        target, lead = float(opts["target"]), float(opts.get("lead", 0))
        start, step = float(opts.get("start", 116)), float(opts.get("step", 1.5))
        _sw = opts.get("mode") == "swing"                    # swing: 0° 에서 1.5 초 기다리고 2 초 평균 (12-14 사용자, 예전 1.0/0.5)
        settle, meas, max_hold = float(opts.get("settle", 1.5 if _sw else 1.0)), float(opts.get("meas", 2.0 if _sw else 0.5)), float(opts.get("max_hold", 8))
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
        live_vel, win = float(opts.get("live_vel", POUR_SLOW)), float(opts.get("win", 0.3))
        meas_at = opts.get("meas_at", "home")
        lo = float(opts.get("lo", 115))
        hi = float(opts.get("hi", opts.get("max_deg", TILT_DEG)))
        swing_vel = float(opts.get("swing_vel", POUR_SLOW))
        chunk = float(opts.get("chunk", 0))                    # swing: 한 번 내려갈 때 이만큼 늘면 멈춤 (0 = 안 씀)
        # swing meas_at=home (12-14 사용자): 붓고 나서 처음 붓기 전 자세(0°)로 돌아와 재고, 다시 lo 까지 fast_vel 로 가서 반복
        swing_home = mode == "swing" and opts.get("meas_at") == "home"
        fast_vel = float(opts.get("fast_vel", 15))
        # swing: 빠진 양 판단 = 손목 J5 관절 토크 변화(mNm) x j5_g (12-14 사용자 결정, 20261214_124524 저울 17 번: 0.32 g/mNm, 오차 ±9 g.
        # Fz 는 늘 약 30 g 적게 잼). est_src=fz 면 예전처럼 Fz
        est_src = opts.get("est_src", "j5")
        # swing: target = 저울 총 무게 (받는 병 80 g 포함) 가 기본 (12-14 사용자 결정). 자갈 목표 = target - 80. target_is=gravel 이면 자갈 그대로
        target_is = opts.get("target_is", "total" if mode == "swing" else "gravel")
        j5_g = float(opts.get("j5_g", 0.34))                  # 12-14: 124524 회차 0.32, 125645 회차 0.36 -> 가운데 0.34
        j5_off = float(opts.get("j5_off", 0))                 # 12-14 144040 저울 8 번: 0.328 x J5 + 8 g 이 rms 3 g (한 번 본 것이라 기본 0)
        tol = float(opts.get("tol", 5))                       # 목표까지 이만큼 이하 남으면 끝 (12-14 144040: 2 g 남기고 한 번 더 부어 +10 g 넘침)
        if mode == "swing":
            back_vel = float(opts.get("back_vel", 15 if swing_home else 10))
            flow_g = float(opts.get("flow_g", 15))
            cycles = int(opts.get("cycles", 1000))             # 12-14 사용자: 횟수 제한 없앰 (목표에 닿거나 ask 에서 q 로 끝냄)
        # swing: 첫 번째는 hi_start 까지만, 지난번에 gain_g 보다 덜 나왔으면 hi_step 씩 더 깊게 (hi 까지)
        # (12-14 실제: 끝 123.88° 까지 가면 첫 왕복에 100~117 g 이 한꺼번에 나옴, 움직이는 중 힘에는 안 보임)
        hi_start = float(opts.get("hi_start", hi))
        hi_step = float(opts.get("hi_step", 0.5))
        gain_g = float(opts.get("gain_g", 10))
        # 남은 양에 따라 깊이 (12-14 사용자): far_g 넘게 남았으면 덜 나올 때 hi_step 의 2 배씩 깊게,
        # near_g 이하 남았는데 지난번에 남은 양보다 많이 나왔으면 hi_step 만큼 얕게 (14:40 마지막 한 번에 17 g -> +10 g 넘침)
        far_g, near_g = float(opts.get("far_g", 40)), float(opts.get("near_g", 20))
        near_vel = float(opts.get("near_vel", 3))             # near_g 이하 남으면 이 속도(°/s)로 내려가고 깊게는 hi_step 의 절반씩 (12-14 사용자: 마지막 정밀하게)
        if mode == "live":                                     # live 기본값: 되돌리기 10°/s, 15 g, 5 번
            back_vel = float(opts.get("back_vel", 10))
            flow_g, tries = float(opts.get("flow_g", 15)), int(opts.get("tries", 5))
    except ValueError:
        sys.exit(usage + "  (숫자로)")
    if not (10 <= target <= 400 and 0 <= lead < target and 60 <= start < TILT_DEG and 0.5 <= step <= 10
            and 0.5 <= settle <= 5 and 0.2 <= meas <= 3 and 0 <= max_hold <= 30 and 0 <= dz <= 30):
        sys.exit(usage + f"  (target 10~400, lead < target, start 60~{TILT_DEG:g}, step 0.5~10, dz 0~30)")
    if not (0.5 <= bump_mm <= 10 and 5 <= bump_vel <= 60 and 1 <= bumps <= 5 and -200 <= hold_base <= 100):
        sys.exit(usage + "  (bump_mm 0.5~10, bump_vel 5~60, bumps 1~5, hold_base -200~100)")
    if not (0.5 <= back <= 15 and 2 <= back_vel <= 30 and 3 <= flow_g <= 100 and 0 <= tries <= 5):
        sys.exit(usage + "  (back 0.5~15, back_vel 2~30, flow_g 3~100, tries 0~5)")
    if mode == "swing" and not (2 <= fast_vel <= 20 and lo + 3 < hi_start <= hi and 0.1 <= hi_step <= 3 and 90 <= lo < hi <= top and lo - 15 >= 60 and 1 <= swing_vel <= 15 and 1 <= cycles <= 1000):
        sys.exit(usage + f"  (swing: fast_vel 2~20, 90 <= lo, lo+3 < hi_start <= hi <= max_deg({top:g}), hi_step 0.1~3, swing_vel 1~15, cycles 1~1000)")
    if target_is not in ("total", "gravel") or (target_is == "total" and target - lead - 80.0 < 10):
        sys.exit(usage + "  (target_is 은 total 또는 gravel, total 이면 target - lead 가 90 g 이상)")
    if est_src not in ("j5", "fz") or not (0.05 <= j5_g <= 2) or not (0 <= tol <= 50) or not (-50 <= j5_off <= 50):
        sys.exit(usage + "  (est_src 은 j5 또는 fz, j5_g 0.05~2, tol 0~50, j5_off -50~50)")
    if meas_at not in ("home", "near"):
        sys.exit(usage + "  (meas_at 은 home 또는 near)")
    if mode == "live" and tries < 1:
        sys.exit(usage + "  (live 는 tries 1 이상)")
    if not (0.5 <= live_vel <= 7 and 0.1 <= win <= 2):
        sys.exit(usage + "  (live_vel 0.5~7, win 0.1~2)")
    if not (TILT_DEG - 30 <= top <= 140 and start < top):
        sys.exit(usage + f"  (max_deg {TILT_DEG - 30:g}~140, start < max_deg)")
    if top > TILT_DEG + 1e-6 and dz < 10:
        sys.exit(usage + f"  (max_deg 가 {TILT_DEG:g}° 보다 크면 입구가 받는 병에 닿을 수 있어 dz=10 이상으로 띄워야 함)")
    if not (0.3 <= bk < fwd <= 10 and 2 <= wave_vel <= 20):
        sys.exit(usage + "  (wave: 0.3 <= bk < fwd <= 10, wave_vel 2~20)")
    if mode not in ("step", "shake", "bump", "rock", "wave", "live", "swing") or not (start <= base0 <= TILT_DEG and 0.5 <= amp <= 10 and base0 - amp >= start - 10
                                              and 2 <= shake_vel <= 40 and 1 <= idle_max <= 10 and (mode == "swing" or 1 <= cycles <= 60)):
        sys.exit(usage + f"  (shake: start <= base <= {TILT_DEG:g}, amp 0.5~10, shake_vel 2~40, idle 1~10, cycles 1~60)")
    base_x = list(pour_move.POUR_X)
    pour_move.POUR_X = base_x[:2] + [base_x[2] + dz] + base_x[3:]     # 이 실행에서만 붓기 위치를 올림 (pour_poses 가 읽음)
    label = f"{target:g}g lead{lead:g} +{dz:g}mm" + (f" max{top:g}" if abs(top - TILT_DEG) > 1e-6 else "") + (f" shake{base0:g}/{amp:g}/{shake_vel:g}" if mode == "shake" else "") \
        + (f" bump{bump_mm:g}mm/{bump_vel:g}/x{bumps}@{bump_from:g} step{step:g} hb{hold_base:g}" if mode == "bump" else "") \
        + (f" rock{back:g}/{back_vel:g} flow{flow_g:g} step{step:g}" if mode == "rock" else "") \
        + (f" wave+{fwd:g}/-{bk:g} v{wave_vel:g}" if mode == "wave" else "") \
        + (f" live{live_vel:g} flow{flow_g:g}/{win:g}s " + ("home" if meas_at == "home" else f"back{back:g}") if mode == "live" else "") \
        + (f" swing{lo:g}-{hi:g} v{swing_vel:g} flow{flow_g:g}" + (f" chunk{chunk:g}" if chunk else "")
           + (f" deep{hi_start:g}+{hi_step:g}" if hi_start < hi else "") if mode == "swing" else "")
    print(f"목표량 붓기: 목표 {target:g} g (세우기 시작 {target - lead:g} g), {start:g}° 까지 한 번에 -> {step:g}° 씩, "
          f"멈추면 {settle:g} 초 기다린 뒤 {meas:g} 초 재기, 끝 {top:g}° 에서 최대 {max_hold:g} 초 | 붓기 위치 +{dz:g} mm", flush=True)
    if mode == "swing":
        print(f"  오가기: " + (f"0° 에서 기준 -> 0 -> {lo:g}° ({fast_vel:g}°/s) -> " if swing_home else
                               f"0 -> {lo:g}° 한 번에 -> {lo - 2:g}° 갔다 {lo:g}° 로 내려와 기준 -> {lo:g}° 에서 ")
              + f"{hi:g}° 로 {swing_vel:g}°/s 로 내려가며 붓고 ({win:g} 초에 {flow_g:g} g 넘게 늘면 바로 멈춤) -> "
              + ("0° 로 돌아와 " if swing_home else f"{lo:g}° 로 올라와 {lo - 2:g}° 갔다 {lo:g}° 로 내려와 ")
              + (f"재기, 최대 {cycles} 번" if cycles < 1000 else "재기, 횟수 제한 없음 (목표에 닿거나 q 로 끝냄)") + (", 한 번 잰 뒤 Enter 로 다음" if ask else "") + (f", 한 번에 {chunk:g} g 늘면 멈춤" if chunk else "")
              + (f"\n  재기: 매번 붓기 전 자세(0°)로 {back_vel:g}°/s 로 돌아와 잼, 다시 {lo:g}° 까지 {fast_vel:g}°/s" if swing_home else "")
              + (f"\n  깊이: 처음 {hi_start:g}° 까지, 지난번에 {gain_g:g} g 보다 덜 나오면 {hi_step:g}° 씩 더 깊게 ({hi:g}° 까지). "
                 f"{far_g:g} g 넘게 남았으면 {2 * hi_step:g}° 씩, {near_g:g} g 이하 남았는데 지난번에 남은 양보다 많이 나왔으면 {hi_step:g}° 얕게"
                 if hi_start < hi else ""), flush=True)
    if mode == "live":
        print(f"  멈추지 않고 {top:g}° 까지 {live_vel:g}°/s, 기준 {start - 15:g}~{start - 2:g}°, {start - 2:g}° 부터 {win:g} 초 안에 "
              f"{flow_g:g} g 넘게 늘면 멈추고 " + (f"0° 로 올려 재기 ({back_vel:g}°/s), " if meas_at == "home" else
                                         f"{back:g}° 올림 ({back_vel:g}°/s) -> 1° 덜 기울인 곳에서 재기, ") +
              f"모자라면 다시 기울임 (최대 {tries} 번)", flush=True)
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
    if os.environ.get("LABTER_RECORD", "1") != "0":
        from std_msgs.msg import String
        pub = node.create_publisher(String, "/labter/probe", 100)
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
            if torque:
                try:
                    ext, jts = dr.get_external_torque(), dr.get_joint_torque()
                    if isinstance(jts, (list, tuple)) and len(jts) >= 6:
                        state["jts"] = [float(x) for x in jts[:6]]
                    trow = {"실행ID": log.id, "순서": k[0], "단계": phase, "t(s)": row["t(s)"], "기울기(deg)": r2(ang), "Fz(g)": r2(fz)}
                    for i in range(6):
                        trow[f"ext{i + 1}(Nm)"] = round(float(ext[i]), 4) if isinstance(ext, (list, tuple)) else ""
                    for i in range(6):
                        trow[f"jts{i + 1}(Nm)"] = round(float(jts[i]), 4) if isinstance(jts, (list, tuple)) else ""
                    append_csv("pour_target_torque.csv", trow)
                except Exception:
                    pass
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
        def mean_fz(phase):
            """멈춘 채 settle 초 기다린 뒤 meas 초 Fz 평균 (g)"""
            end = time.monotonic() + settle
            while time.monotonic() < end:
                read("기다림 " + phase)
                time.sleep(READ_DT)
            vals, tqs, end = [], [], time.monotonic() + meas
            while time.monotonic() < end:
                state["jts"] = None
                v = read("재기 " + phase)
                if v:
                    vals.append(v[0])
                    if state.get("jts"):
                        tqs.append(state["jts"])
                time.sleep(READ_DT)
            if not vals:
                raise RuntimeError("힘을 못 읽음")
            state["tq_mean"] = [sum(t[i] for t in tqs) / len(tqs) for i in range(6)] if tqs else None
            return sum(vals) / len(vals)

        ang, goal, est = 0.0, target - lead - (80.0 if target_is == "total" else 0.0), 0.0
        # 목표 줄 (저울 총 무게 … 빠지면 끝) 은 화면에 안 띄움 (12-14 사용자)
        if mode == "swing":
            if swing_home:
                go(10.0, "기준 10")
                go(0.0, "기준 0", back_vel)
                lo_ref = mean_fz("0° 기준")                          # 재는 기준: 10° 에서 돌아와 0° 에 멈춤 (매번 돌아오는 방향과 같음)
                tq_ref = state.get("tq_mean")
                say(f"   0° 기준 잼: J5 {tq_ref[4]:+.3f} Nm" if tq_ref else f"   0° 기준 잼 (손목 토크 못 읽음, Fz {lo_ref:.0f} g)")   # 12-14 사용자: Fz 표시 뺌 (기록에는 남김)
            else:
                got = go(lo, f"기울이기 0->{lo:g}")
                ref = [fz for fz, a in got if lo - 15.0 <= a <= lo - 2.0]
                if len(ref) < 5:
                    raise RuntimeError(f"기준을 못 잡음 (읽은 값 {len(ref)} 개)")
                state["ref"] = sum(ref) / len(ref)
                go(lo - 2.0, f"기준 {lo - 2:g}", back_vel)
                go(lo, f"기준 {lo:g}")
                lo_ref = mean_fz(f"{lo:g}° 기준")                    # 재는 기준: lo-2 에서 내려와 lo 에 멈춤 (기울이는 방향)
                tq_ref = state.get("tq_mean")
                say(f"   {lo:g}° 재는 기준 Fz {lo_ref:.0f} g")
            m_at = "0°" if swing_home else f"{lo:g}°"
            ang = lo
            hi_n, est_prev = hi_start, 0.0
            last_sc = None                                         # 지난번 넣은 저울 값 (잘못 친 값 막기)
            adj = 0.0                                              # 저울 값을 넣으면 로봇 추정을 저울에 맞춘 차이 (12-14 15:23: J5 가 10 g 적게 재 남은 양을 잘못 봄)
            for n in range(1, cycles + 1):
                out["steps"] = n
                near = n > 1 and goal - est <= near_g
                if n > 1:
                    gain, rem = est - est_prev, goal - est
                    if near and gain > rem:
                        hi_n = max(lo + 4.0, hi_n - hi_step)        # 조금 남았는데 지난번에 그보다 많이 나옴 -> 얕게
                        say(f"   남은 {rem:.0f} g < 지난번 {gain:.0f} g -> {hi_step:g}° 얕게, {near_vel:g}°/s 로 천천히")
                    elif gain < gain_g:
                        hi_n = min(hi, hi_n + (2 * hi_step if rem > far_g else hi_step / 2 if near else hi_step))   # 거의 안 나옴 -> 더 깊게
                est_prev = est
                v_down = min(swing_vel, near_vel) if near else swing_vel
                if swing_home:
                    go(lo, f"기울이기 {n} 0->{lo:g}", fast_vel)
                say(f"   {n:2d} 번째: {lo:g}° -> {hi_n:g}° 까지 내려가기")
                if dr.amovel(posx(pos[:5] + [pos[5] + hi_n]), vel=[POUR_SLOW, v_down],
                             acc=[POUR_SLOW, v_down * 3], ref=dr.DR_BASE) != 0:
                    raise RuntimeError("내려가기 명령 실패")
                ts, hist, trig, k_loop, a_max = time.monotonic(), [], None, 0, lo
                base_c, base_vals = None, []
                while True:
                    k_loop += 1
                    v = read(f"내려가기 {n}")
                    now = time.monotonic() - ts
                    if v:
                        fz, a_now = v
                        a_max = max(a_max, a_now)
                        # 멈춰 있다 움직이기 시작하면 Fz 가 약 +100 g 바뀜 (12-14 실제: 이걸 쏟아짐으로 잘못 봐서 매번 120.5° 에서 멈춤)
                        # -> 처음 0.5 초는 안 봄
                        # 12-14 고침: 처음 기울일 때 기준(state ref)과 비교하면 115° 에서 다시 출발할 때 +113 g 로 잘못 봄 ->
                        # 이번 회차 기준 = 0.5 초 뒤 lo+1 ~ lo+3° (자갈 안 나오는 곳) 움직이는 중 Fz 평균
                        # 움직이는 중 빠진 양 = 지난번 lo 에서 잰 값 + (지금 Fz - 이번 회차 기준)
                        if now >= 0.5 and base_c is None:
                            if a_now <= lo + 3.0:
                                base_vals.append(fz)
                            elif base_vals:
                                base_c = sum(base_vals) / len(base_vals)
                            else:
                                base_c = fz
                        if base_c is not None:
                            d = fz - base_c
                            e_live = est + d
                            hist.append((now, e_live))
                            low = min(h[1] for h in hist if now - h[0] <= win)
                            # 움직이는 중 Fz 로는 목표 판단 안 함 (12-14 14:40 2 번째: 119.7° 에서 "260 g >= 목표" 로 잘못 멈춤, 실제 1 g)
                            if chunk and d >= chunk:
                                trig = f"이번에 +{d:.0f} g >= {chunk:g} g"
                            elif e_live - low >= flow_g:
                                trig = f"쏟아짐 {win:g} 초에 +{e_live - low:.0f} g"
                        if trig or a_now >= hi_n - 0.05:
                            break
                    if k_loop % 5 == 0 and dr.check_motion() == 0:
                        break
                    time.sleep(0.02)
                if trig:
                    if not move_stop(node, 1):
                        raise RuntimeError("움직이는 중 멈추기 실패")
                t_end = time.monotonic() + 1.5
                while dr.check_motion() != 0 and time.monotonic() < t_end:
                    read(f"멈춤 {n}")
                    time.sleep(READ_DT)
                a_stop = float(dr.get_current_posj()[5]) - j6_0
                if swing_home:
                    go(0.0, f"돌아오기 {n}", back_vel)
                else:
                    go(lo - 2.0, f"올라오기 {n}", back_vel)
                    go(lo, f"재러 내려오기 {n}")
                est_fz, ang = mean_fz(f"{m_at} {n}") - lo_ref, a_stop
                tq = state.get("tq_mean")
                d5 = 1000 * (tq[4] - tq_ref[4]) if (tq and tq_ref) else None
                est_j5 = None if d5 is None else j5_g * d5 + j5_off
                if est_src == "j5" and est_j5 is None:
                    say("   !! 손목 토크를 못 읽어 이번엔 Fz 로 판단")
                est = (est_j5 if (est_src == "j5" and est_j5 is not None) else est_fz) + adj
                # 화면: 한 줄로 짧게 (12-14 사용자: Fz 안 씀 -> 화면에서 뺌, csv 에는 남김)
                say(f"   {n:2d} 번째 {a_stop:5.1f}°" + (f" ({trig})" if trig else "") + f" | 자갈 {est:4.0f} g (저울 약 {est + 80:.0f} g)"
                    + (f" | J5 {d5:+4.0f} mNm" if d5 is not None and est is est_j5 else " | J5 못 읽음 -> Fz 로 판단"))
                # 단계별 기록 (12-14 사용자: 단계마다 저울 값도 받아 비교) -> logs/pour_target_steps.csv
                srow = {"실행ID": log.id, "단계": n, "끝 각도(deg)": r2(hi_n), "멈춘 각도(deg)": r2(a_stop),
                        "판단(g)": r2(est), "판단 기준": est_src if est is est_j5 else "fz",
                        "손목 추정(g)": r2(est_j5), "Fz 빠진 양(g)": r2(est_fz), "Fz 변화(N)": round(est_fz * G / 1000, 4)}
                for j in (4, 5, 6):
                    srow[f"J{j} 변화(mNm)"] = r2(1000 * (tq[j - 1] - tq_ref[j - 1])) if (tq and tq_ref) else ""
                srow["받는 병 저울(g)"], srow["저울 부은 양(g)"] = "", ""
                ans = ""
                if ask and est < goal - tol and n < cycles:               # 사용자 요청 (12-14): 한 번 붓고 잰 뒤 저울 입력 / Enter 로 다음 붓기
                    while True:
                        try:
                            ans = input(f"      목표 저울 {goal + 80:.0f} g. 저울 값(병 포함) 넣고 Enter / 그냥 Enter = 다음 붓기 / q = 끝: ").strip().lower()
                        except EOFError:
                            ans = "q"
                        if ans in ("", "q"):
                            break
                        try:
                            sc = float(ans)
                        except ValueError:
                            print("   숫자, Enter, q 중 하나로", flush=True)
                            continue
                        # 잘못 친 값 막기 (12-14: 125645 "155155", 150113 "992" 로 바로 끝나 버림)
                        hi_ok = max(last_sc or 0.0, est + 80.0) + 80.0
                        if not (70.0 <= sc <= hi_ok) or (last_sc is not None and sc < last_sc - 10.0):
                            print(f"   {sc:g} g 이 맞나요? 지난 값({'-' if last_sc is None else f'{last_sc:g}'} g)·로봇 추정({est + 80:.0f} g) 과 너무 다름. "
                                  f"다시 넣어 주세요 (70~{hi_ok:.0f} g)", flush=True)
                            continue
                        last_sc = sc
                        srow["받는 병 저울(g)"], srow["저울 부은 양(g)"] = r2(sc), r2(sc - 80.0)
                        say(f"      저울 자갈 {sc - 80.0:.0f} g | 로봇과 차이 {est - (sc - 80.0):+.0f} g -> 저울 값으로 맞춤")
                        adj += (sc - 80.0) - est                   # 이제부터 저울 값을 기준으로 (남은 양·깊이·끝내기)
                        est = sc - 80.0
                        ans = ""
                        break
                append_csv("pour_target_steps2.csv", srow)                # 칸이 늘어 새 파일 (예전 것: pour_target_steps.csv)
                out["est_j5"], out["j5_mnm"] = est_j5, d5                 # 12-14 사용자: J5 값도 db 에 (pour_runs 마지막 값)
                _, db_err = pour_db.save_step("target_" + log.id, {     # 12-14 사용자: 단계별 J5 값 db 에 -> pour_target_steps 표
                    "step": n, "end_deg": srow["끝 각도(deg)"], "stop_deg": srow["멈춘 각도(deg)"], "est_g": srow["판단(g)"],
                    "est_src": srow["판단 기준"], "est_j5_g": srow["손목 추정(g)"], "est_fz_g": srow["Fz 빠진 양(g)"],
                    "j4_mnm": srow["J4 변화(mNm)"], "j5_mnm": srow["J5 변화(mNm)"], "j6_mnm": srow["J6 변화(mNm)"],
                    "scale_g": srow["받는 병 저울(g)"], "scale_poured_g": srow["저울 부은 양(g)"]})
                if db_err:
                    say(f"   (단계 db 기록 실패: {db_err})")
                sc_in = srow["받는 병 저울(g)"]
                if sc_in != "" and float(sc_in) - 80.0 >= goal - tol:            # 사용자가 넣은 저울 값이 목표에 닿으면 바로 끝 (12-14 사용자)
                    out["why_user"] = f"저울 {float(sc_in):.0f} g >= 목표 {goal + 80.0:.0f} g" if target_is == "total" else \
                        f"저울 부은 양 {float(sc_in) - 80.0:.0f} g >= 목표 {goal:.0f} g"
                    say(f"   저울로 목표 도달 (남은 양 {tol:g} g 이하면 끝) -> 끝")
                    break
                if est >= goal - tol:
                    break
                if ans == "q":
                    out["why_user"] = f"사용자가 {n} 번째 뒤 끝냄"
                    break
            ang = 0.0 if swing_home else lo
        elif mode != "live":
            got = go(start, f"기울이기 0->{start:g}")
            ref = [fz for fz, ang in got if start - 15.0 <= ang <= start - 2.0]
            if len(ref) < 5:
                raise RuntimeError(f"기준을 못 잡음 (읽은 값 {len(ref)} 개)")
            state["ref"] = sum(ref) / len(ref)
            ang = start
            est = weigh(f"{ang:.1f}")
            print(f"   {ang:6.1f}°  빠진 양 {est:+5.0f} g  (자갈이 나오기 전이면 0 근처여야 함)", flush=True)
        home_ref = None
        if mode == "live" and meas_at == "home":
            # 0° 기준: 10° 기울였다 0° 로 돌아와 (붓고 돌아올 때와 같은 방향으로 도착) 잼
            go(10.0, "기준 자세 10")
            go(0.0, "기준 자세 0")
            home_ref = mean_fz("0° 기준")
            say(f"   0° 기준 Fz {home_ref:.0f} g (10° 에서 돌아와 잼)")
        if mode == "live":
            n_back = 0
            while est < goal and ang < top - 1e-6:
                if dr.amovel(posx(pos[:5] + [pos[5] + top]), vel=[POUR_SLOW, live_vel], acc=[POUR_SLOW, live_vel * 2],
                             ref=dr.DR_BASE) != 0:
                    raise RuntimeError("천천히 기울이기 명령 실패")
                ts, hist, base_live, trig, k_loop = time.monotonic(), [], None, None, 0
                est0 = est
                while True:
                    k_loop += 1
                    v = read(f"천천히 {n_back + 1}")
                    now = time.monotonic() - ts
                    if v:
                        fz, a_now = v
                        if base_live is None and n_back == 0:
                            # 처음: 세운 자세부터 기울이는 중 (start-15 ~ start-2)° 의 Fz 평균 = 기준 (멈춘 뒤 재기에도 씀)
                            if start - 15.0 <= a_now <= start - 2.0:
                                hist.append((now, fz))
                            elif a_now > start - 2.0:
                                if len(hist) < 5:
                                    raise RuntimeError(f"기준을 못 잡음 (읽은 값 {len(hist)} 개)")
                                base_live = state["ref"] = sum(h[1] for h in hist) / len(hist)
                                hist = []
                                say(f"   기준 {start - 15:g}~{start - 2:g}° Fz {base_live:.0f} g ({live_vel:g}°/s 로 움직이는 중)")
                        elif base_live is None:
                            # 다시 기울일 때: 같은 방향·같은 속도라 처음 기준을 그대로 씀 (움직이는 중 빠진 양 = Fz - 기준).
                            # 남은 각도가 짧아(1~3°, 0.5 초) 따로 기준을 잡을 틈이 없음. 움직이기 시작 0.25 초는 건너뜀
                            if now >= 0.25 and a_now > start - 2.0:      # 처음과 같은 구간부터만 봄 (낮은 각도는 자세 차이)
                                base_live, est0 = state["ref"], 0.0
                        else:
                            e_live = est0 + (fz - base_live)
                            hist.append((now, e_live))
                            low = min(h[1] for h in hist if now - h[0] <= win)
                            if e_live >= goal:
                                trig = f"목표 {e_live:.0f} g"
                            elif e_live - low >= flow_g:
                                trig = f"쏟아짐 {win:g} 초에 +{e_live - low:.0f} g"
                        if trig or a_now >= top - 0.05:
                            ang = a_now
                            break
                    if k_loop % 5 == 0 and dr.check_motion() == 0:
                        break
                    time.sleep(0.02)
                if not trig:
                    # 끝 각도까지 감: 멈춰서 잼
                    t_end = time.monotonic() + 3.0
                    while dr.check_motion() != 0 and time.monotonic() < t_end:
                        read("끝 멈춤")
                        time.sleep(READ_DT)
                    ang = top
                    if home_ref is not None:
                        go(0.0, "끝에서 0° 로", back_vel)
                        est = mean_fz("0° 끝") - home_ref
                        say(f"   {top:6.1f}° 끝까지 감 -> 0° 에서 잼: 빠진 양 {est:+5.0f} g")
                    else:
                        est = weigh(f"끝 {top:.1f}")
                        say(f"   {top:6.1f}° 끝까지 감  빠진 양 {est:+5.0f} g")
                    break
                n_back += 1
                out["steps"] = n_back
                say(f"   {ang:6.1f}°  {trig} -> 멈추고 " + ("0° 로 올림" if home_ref is not None else f"{back:g}° 올림")
                    + f" ({n_back}/{tries})")
                if not move_stop(node, 1):                     # 1 = 빨리 멈춤 (바로 반응, Ctrl+C 때와 같음)
                    raise RuntimeError("움직이는 중 멈추기 실패")
                t_end = time.monotonic() + 1.5
                while dr.check_motion() != 0 and time.monotonic() < t_end:
                    read(f"멈춤 {n_back}")
                    time.sleep(READ_DT)
                a_stop = float(dr.get_current_posj()[5]) - j6_0
                if home_ref is not None:
                    go(0.0, f"0° 로 올리기 {n_back}", back_vel)
                    est, ang = mean_fz(f"0° {n_back}") - home_ref, a_stop
                    say(f"   {a_stop:6.1f}° 에서 멈춤 -> 0° 에서 잼: 빠진 양 {est:+5.0f} g")
                    if n_back >= tries:
                        break
                    continue
                go(a_stop - back, f"올리기 {n_back} {a_stop - back:.1f}", back_vel)
                t_end = time.monotonic() + 0.3
                while time.monotonic() < t_end:
                    read(f"올림 기다림 {n_back}")
                    time.sleep(READ_DT)
                chk = a_stop - min(1.0, back / 2)
                go(chk, f"확인 {n_back} {chk:.1f}")
                est, ang = weigh(f"확인 {chk:.1f}"), chk
                say(f"   {chk:6.1f}°  멈춰서 잼: 빠진 양 {est:+5.0f} g")
                if n_back >= tries:
                    break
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
            hold_limit = 0.0 if mode in ("live", "swing") else max_hold   # (2026-12-13 고침: 여기서 max_hold 에 대입하면 파이썬이 지역 변수로 봐서 step 방식에서 오류가 났음)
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
        out["why"] = ("목표 도달" if est >= goal - (tol if mode == "swing" else 0) else
                      (f"흔들기 {cycles} 번 해도 모자람" if mode == "shake" else
                       (f"쏟아짐 {out['steps']} 번 / 끝 각도까지 가도 모자람" if mode == "live" else
                        f"{out['steps']} 번 오가도 모자람" if mode == "swing" else
                        f"끝 각도에서 {hold_limit:g} 초 기다려도 모자람")))
        out["why"] = f"[{mode}] " + out.get("why_user", out["why"])
        print(f"   세우기: {out['why']} (빠진 양 {est:.0f} g, {ang:.1f}°)", flush=True)
        # 4) 세우기 (읽기만 함, 세우는 동안 더 나오는 양은 저울 값과 비교해서 봄)
        go(0.0, "세우기")

    result, error, code = "오류", "", 1
    try:
        pour_move.run(node, auto, log, bottles=BT, tilt_probe=probe, lift_zero=lift_zero)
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
        lift = getattr(log, "robot_fixed", {}).get(BT)             # 들 때 로봇 병 무게, 보정식 (Z-174)/1.126 (pour_move)
        if lift is not None:
            print(f"   들 때 로봇이 잰 병 무게 {lift:.0f} g" + ("" if bottle_g is None else
                  f" | 입력한 병 무게 {bottle_g:g} g, 차이 {lift - bottle_g:+.0f} g"), flush=True)
            dtq = getattr(log, "robot_dtq", {}).get(BT)
            # 들 때 무게 기록 (12-14 사용자: 관절 토크로 무게 재기 비교용) -> logs/pour_target_lift.csv
            lrow = {"실행ID": log.id, "병 자리": BT, "입력 병 무게(g)": r2(bottle_g), "Fz 보정 무게(g)": r2(lift),
                    "Z 보정 전(g)": r2(log.robot_gz.get(BT)), "XYZ 보정 전(g)": r2(log.robot_g.get(BT)),
                    "같은 자세 빈손": "예" if lift_zero else "아니오"}
            for j in range(6):
                lrow[f"J{j + 1} 변화(mNm)"] = r2(dtq[j]) if dtq else ""
            append_csv("pour_target_lift.csv", lrow)
            if dtq and bottle_g:
                print(f"   들 때 J5 변화 {dtq[4]:+.0f} mNm -> 입력 무게 기준 {abs(dtq[4]) / bottle_g:.2f} mNm/g "
                      f"(0° 붓기 자세는 약 2.9 mNm/g)", flush=True)
        try:
            after = pour_db.ask_weights("붓기 후", ("recv",))
        except (KeyboardInterrupt, EOFError):
            after = {}
        recv = after.get("recv")
        if recv is not None:
            poured = recv - 80.0
            print(f"   저울로 부은 양 {poured:.0f} g (받는 병 - 빈 병 80 g) | 목표와 차이 "
                  + (f"{recv - target:+.0f} g (저울 총 {recv:.0f} g / 목표 {target:g} g)" if target_is == "total" else f"{poured - target:+.0f} g")
                  + ("" if est is None else f" | 세운 뒤 더 나온 양(어림) {poured - est:+.0f} g"), flush=True)
        # 12-14 사용자: J5 값도 db 에 남기려고 저울 값을 안 넣어도 저장 (recv_after_g 는 비어 있음)
        motion = sum(x[2] for x in log.rows)
        total = (datetime.datetime.now() - datetime.datetime.strptime(started_at, "%Y-%m-%d %H:%M:%S")).total_seconds()
        dtq_bt = getattr(log, "robot_dtq", {}).get(BT)
        path, saved = pour_db.save("target_" + log.id, started_at, auto, result, error, round(total, 2), round(motion, 2),
                                   {BT.lower(): bottle_g}, after, f"pour_target {BT} {label}", out["angle"], POUR_SLOW, None,
                                   log.robot_g.get("A"), log.robot_g.get("B"), CARRY, log.robot_gz.get("A"), log.robot_gz.get("B"),
                                   extra={"est_src": est_src, "j5_g": j5_g, "j5_off": j5_off, "est_g": r2(est),
                                          "est_j5_g": r2(out.get("est_j5")), "j5_mnm": r2(out.get("j5_mnm")),
                                          "lift_j5_mnm": r2(dtq_bt[4]) if dtq_bt else None})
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
