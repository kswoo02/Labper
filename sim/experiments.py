# -*- coding: utf-8 -*-
# ============================================================
# 붓기 시뮬레이션 실험
#   python3 experiments.py calib      : 실제와 같은 고정 붓기(123.88°, 7°/s, 2 s)로 마찰값 보정
#   python3 experiments.py fixed      : 보정한 값으로 고정 붓기, 무게별 반복
#   python3 experiments.py loop       : 반복 붓기(붓고 -> 세워서 재고 -> 반복) 를 측정 흔들림별로
# 결과: results/*.json (한 실행 한 줄)
# ============================================================
import json
import math
import os
import sys
import time
from multiprocessing import Pool

import pour_sim as P

HERE = os.path.dirname(os.path.abspath(__file__))
RES = os.path.join(HERE, "results")

TILT_DEG, POUR_SPEED, HOLD = 123.88, 7.0, 2.0     # 실제 pour_move 값

# 실제 pour.db (pour_unit A, 닿는 자세) 무게별 평균: 병 포함 무게 -> 부은 양 (g)
REAL = {250: 2, 280: 3, 330: 12, 400: 38, 430: 58, 450: 67, 480: 80, 500: 92, 550: 156, 600: 160}


def fixed_pour(args):
    """실제와 같은 고정 붓기 한 번"""
    total, fr, roll, seed, d = args
    t0 = time.time()
    s = P.PourSim(total - P.BOTTLE_EMPTY_G, gravel_d=d, friction=fr, roll=roll, seed=seed)
    log = []
    s.rotate_to(TILT_DEG, POUR_SPEED, log)
    s.hold(HOLD, log)
    at_end = s.poured_g()
    s.rotate_to(0, POUR_SPEED, log)
    s.settle(0.5)
    # 처음 나온 각도 (1 g 넘게 빠진 첫 기록)
    g0 = log[0][2]
    onset = next((a for t, a, g in log if g0 - g > s.m1 * 1.5), None)
    return dict(kind="fixed", total=total, friction=fr, roll=roll, seed=seed, d=d,
                poured=round(s.poured_g(), 1), poured_at_hold_end=round(at_end, 1),
                onset_deg=onset, real=REAL.get(total), wall_s=round(time.time() - t0, 1))


def loop_pour(args):
    """반복 붓기: 기준 재기 -> (기울였다 세우고 재기) 반복 -> 목표에 가까우면 끝.
    로봇 측정 = 병 안 자갈 무게 + 정규분포 흔들림(noise_sd).
    각도는 처음 START 에서 시작해 매번 남은 양에 따라 STEP 만큼 더 깊이."""
    total, target, noise, fr, roll, seed, d, start, step_max, tol = args
    t0 = time.time()
    s = P.PourSim(total - P.BOTTLE_EMPTY_G, gravel_d=d, friction=fr, roll=roll, seed=seed)
    # 기준: 30° 살짝 기울였다 세운 뒤 잼 (실제에서 마찰 방향을 맞추려는 동작. 시뮬레이션에서는 의미 없지만 시간에 넣음)
    s.rotate_to(30, 20)
    s.rotate_to(0, 20)
    s.hold(1.0)
    ref = s.robot_measure(noise)
    angle, rounds, hist = start, 0, []
    while rounds < 12:
        rounds += 1
        s.rotate_to(angle, POUR_SPEED if angle > 60 else 20)
        s.hold(1.0)
        s.rotate_to(0, 20)
        s.hold(1.0)                                   # 세운 뒤 1 s 기다렸다 잼
        est = ref - s.robot_measure(noise)            # 로봇이 생각하는 부은 양
        hist.append(dict(angle=round(angle, 1), est=round(est, 1), true=round(s.poured_g(), 1)))
        left = target - est
        if left <= tol:
            break
        # 다음 각도: 남은 양이 많으면 크게, 적으면 작게 더 기울임
        angle = min(150.0, angle + max(1.0, min(step_max, step_max * left / target)))
    true = s.poured_g()
    return dict(kind="loop", total=total, target=target, noise=noise, friction=fr, roll=roll, seed=seed, d=d,
                start=start, step_max=step_max, tol=tol, rounds=rounds, est=round(hist[-1]["est"], 1),
                poured=round(true, 1), err=round(true - target, 1), sim_s=round(s.t, 1), hist=hist,
                wall_s=round(time.time() - t0, 1))


def run(fn, jobs, out):
    os.makedirs(RES, exist_ok=True)
    path = os.path.join(RES, out)
    with Pool(4) as pool, open(path, "a") as fp:
        for r in pool.imap_unordered(fn, jobs):
            fp.write(json.dumps(r, ensure_ascii=False) + "\n")
            fp.flush()
            print(json.dumps({k: v for k, v in r.items() if k != "hist"}, ensure_ascii=False), flush=True)


if __name__ == "__main__":
    what = sys.argv[1] if len(sys.argv) > 1 else "calib"
    if what == "calib":
        jobs = [(tot, fr, roll, 0, 0.008) for fr in (0.8, 1.2) for roll in (0.0005, 0.001, 0.002) for tot in (330, 400, 450, 500, 550)]
        run(fixed_pour, jobs, "calib.jsonl")
