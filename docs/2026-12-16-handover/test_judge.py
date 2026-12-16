# -*- coding: utf-8 -*-
# test_judge: handover 의 놓기 판단(ReleaseJudge)을 가짜 힘(FakeForce)으로 로봇 없이 시험 (2026-12-16)
# [실행] labper 를 source 한 터미널에서  python3 test_judge.py
#   경우마다 같은 흉내를 seed 를 바꿔 20 번씩 (가짜 흔들림 2 %) 돌리고, 기대와 다르면 실패로 셈
import sys

from labper.handover import G, FakeForce, ReleaseJudge

LOAD_N = 0.300 * G      # 통 무게 300 g
DT = 0.1                # handover 기본 읽기 간격
CASES = [
    # (이름, [(초, 흉내)], 시험 시간(초), 기대: "release" 면 놓아야 함 / "keep" 면 안 놓아야 함, 놓아야 할 이른·늦은 시각)
    ("사람이 잡고 들어 올림", [(1.0, "lift")], 6.0, "release", (1.3, 2.5)),
    ("옆에서 툭 침", [(1.0, "tap")], 6.0, "keep", None),
    ("툭 두 번 연달아 침", [(1.0, "tap"), (1.3, "tap")], 6.0, "keep", None),
    ("살짝만 받침 (30 %)", [(1.0, "part")], 6.0, "keep", None),
    ("위에서 누름", [(1.0, "push")], 6.0, "keep", None),
    ("들었다가 바로 내려놓음", [(1.0, "lift"), (1.25, "reset")], 6.0, "keep", None),
    ("살짝 받쳤다가 들어 올림", [(1.0, "part"), (3.0, "lift")], 8.0, "release", (3.2, 4.5)),
    ("아무도 안 옴 (시간 초과 뒤 계속 기다림)", [], 35.0, "keep", None),
]


def run_case(plan, dur, seed, timeout=30.0):
    fake = FakeForce(LOAD_N, seed=seed)
    base = sum(fake.read(0.0) for _ in range(10)) / 10       # handover 처럼 먼저 기준을 잡음
    judge = ReleaseJudge(base, LOAD_N, 0.5, 0.4, timeout, 0.0)
    plan, t, timed_out = list(plan), 0.0, False
    while t <= dur:
        while plan and t >= plan[0][0]:
            fake.put(plan.pop(0)[1], t)
        res = judge.update(t, fake.read(t))
        if res == "release":
            return "release", t, timed_out
        if res == "timeout":
            timed_out = True
        t = round(t + DT, 6)
    return "keep", None, timed_out


def main():
    fails = 0
    for name, plan, dur, want, window in CASES:
        got = [run_case(plan, dur, seed) for seed in range(20)]
        bad = [g for g in got if g[0] != want or (window and not window[0] <= g[1] <= window[1])]
        times = [g[1] for g in got if g[1] is not None]
        extra = f", 놓은 시각 {min(times):.1f}~{max(times):.1f} 초" if times else ""
        if name.startswith("아무도"):
            extra += f", 시간 초과 알림 {sum(g[2] for g in got)}/20"
            bad += [g for g in got if not g[2]]
        fails += bool(bad)
        print(f"{'통과' if not bad else '실패'}  {name}: 기대 {'놓음' if want == 'release' else '안 놓음'}, "
              f"맞음 {20 - len(bad)}/20{extra}")
    print(f"\n{'모두 통과' if not fails else f'실패 {fails} 경우'}")
    sys.exit(1 if fails else 0)


if __name__ == "__main__":
    main()
