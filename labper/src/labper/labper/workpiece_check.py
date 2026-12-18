# -*- coding: utf-8 -*-
# ============================================================
# workpiece_check: 컨트롤러 get_workpiece_weight 를 손목 J4·저울과 비교 (2026-12-18 사용자: 본 코드에 넣지 말고 따로)
#   full_test 를 그대로 돌리면서, 실행할 때만 밖에서 세 곳에 읽기를 끼워 넣음. cup_pour·full_test·pour_move 파일은 안 바꿈.
#     1) 빈손 기준을 잰 직후 (붓는 자세, 빈손): reset_workpiece_weight -> 5 번 읽기
#     2) 컵 든 기준을 잰 직후 (wrist_weigh 다음): 5 번 읽기 -> 손목 J4 컵 무게·저울 컵 무게와 함께
#     3) 붓기마다 기록 한 줄(cup_pour6.csv)을 쓸 때 (세운 자세): 5 번 읽기 -> 로봇·저울 나온 양과 함께
#   둘째 컵도 빈손 기준을 새로 잼 (컵마다 reset 하려고, 앞 컵 값 다시 쓰기를 끔)
#   단위는 확인 안 됨 -> 받은 값 그대로 logs/workpiece.csv 에 적음. 3 초 동안 답이 없으면 그 실행에서는 더 안 물음
# !! 로봇과 그리퍼가 움직임. 비상정지 버튼에 손을 두고 실행할 것 !!
#
# [실행] full_test 와 같은 옵션 (part 에 pour 가 있어야 함, 보통 scale 과 같이)
#   ros2 run labper workpiece_check part=pour b=100 scale speed=100
# ============================================================
import re
import sys
import time

import rclpy
import DR_init

from labper import cup_pour, full_test, pour_move
from labper.pour_move import append_csv, r2

N, GAP = 5, 0.3     # 한 번 잴 때 읽는 횟수, 간격 (초)


class Workpiece:
    """dsr_controller2 의 force/get·reset_workpiece_weight. 한 번이라도 답이 없으면 더 보내지 않음 (CLAUDE.md)"""

    def __init__(self, node):
        from dsr_msgs2.srv import GetWorkpieceWeight, ResetWorkpieceWeight
        self.node, self.dead = node, False
        self.req_get, self.req_reset = GetWorkpieceWeight.Request, ResetWorkpieceWeight.Request
        self.cli_get = node.create_client(GetWorkpieceWeight, "dsr_controller2/force/get_workpiece_weight")
        self.cli_reset = node.create_client(ResetWorkpieceWeight, "dsr_controller2/force/reset_workpiece_weight")

    def _call(self, cli, req):
        if self.dead:
            return None
        if not cli.wait_for_service(timeout_sec=2.0):
            print("   !! workpiece: 서비스를 못 찾음 -> 이번 실행은 안 잼", flush=True)
            self.dead = True
            return None
        fut = cli.call_async(req)
        rclpy.spin_until_future_complete(self.node, fut, timeout_sec=3.0)
        if not fut.done() or fut.result() is None:
            print("   !! workpiece: 3 초 동안 답이 없음 -> 이번 실행은 더 안 물음", flush=True)
            self.dead = True
            return None
        return fut.result()

    def reset(self):
        r = self._call(self.cli_reset, self.req_reset())
        return bool(r and r.success)

    def read(self):
        """N 번 읽은 평균, 가장 큰 차이. 음수(오류)는 뺌. 못 읽으면 (None, None)"""
        vals = []
        for i in range(N):
            r = self._call(self.cli_get, self.req_get())
            if r is None:
                break
            if r.weight >= 0.0:
                vals.append(float(r.weight))
            if i < N - 1:
                time.sleep(GAP)
        if not vals:
            return None, None
        return sum(vals) / len(vals), max(vals) - min(vals)


_wp = None
_cup = {}           # 자리 -> {"empty": 빈손 값, "cup": 컵 든 처음 값}


def wp():
    global _wp
    if _wp is None:
        _wp = Workpiece(DR_init.__dsr__node)
    return _wp


def f5(v):
    return None if v is None else round(v, 5)


def row(run_id, site, what, v, spread, base, robot, scale):
    append_csv("workpiece.csv", {"실행ID": run_id, "자리": site, "무엇": what, "workpiece": f5(v), "흔들림": f5(spread), "기준": f5(base),
                                 "차이": None if v is None or base is None else f5(v - base),
                                 "로봇(g)": r2(robot), "저울(g)": r2(scale), "시각": time.strftime("%Y-%m-%d %H:%M:%S")})


def hook():
    """cup_pour·pour_move·full_test 의 함수를 이 실행 동안만 감쌈 (파일은 그대로)"""
    run0 = pour_move.run

    def run(*a, **kw):
        probe = kw.get("empty_probe")
        if probe is not None:
            def empty(**k):                      # reuse 속성이 없으므로 둘째 컵도 새로 잼
                probe(**k)
                name, log = k.get("name"), k.get("log")
                ok = wp().reset()
                time.sleep(0.5)
                v, sp = wp().read()
                _cup[name] = {"empty": v}
                print(f"   workpiece {name} 빈손: reset {'됨' if ok else '안 됨'}, 값 {v} (흔들림 {sp})", flush=True)
                row(getattr(log, "id", None), name, "빈손 (reset 뒤)", v, sp, None, None, None)
            kw["empty_probe"] = empty
        return run0(*a, **kw)

    pour_move.run = run

    weigh0 = cup_pour.wrist_weigh

    def wrist_weigh(st, coef, q0, log):
        weigh0(st, coef, q0, log)
        site = st.get("site")
        v, sp = wp().read()
        c = _cup.setdefault(site, {})
        c["cup"] = v
        j4 = None if st.get("cup") is None or st.get("cup_src") != "J4" else st["cup"] + cup_pour.CUP_G
        sc = st.get("scale_cup")
        print(f"   workpiece {site} 컵 든 값 {v} (빈손 {c.get('empty')}, 흔들림 {sp}) | 손목 J4 "
              + ("-" if j4 is None else f"{j4:.0f} g") + " | 저울 " + ("-" if sc is None else f"{sc:.0f} g") + " (컵 포함)", flush=True)
        row(log.id, site, "컵 든 처음 (컵 포함 g 비교)", v, sp, c.get("empty"), j4, sc)

    cup_pour.wrist_weigh = wrist_weigh

    csv0 = cup_pour.append_csv

    def append(name, data):
        csv0(name, data)
        if name != "cup_pour6.csv":
            return
        site, n = data.get("자리"), data.get("단계")
        v, sp = wp().read()
        base = _cup.get(site, {}).get("cup")
        robot, scale = data.get("로봇 누적(g)"), data.get("저울 총(g)")         # 로봇: 나온 자갈 g, 저울 총: 받는 병 포함
        scale = None if scale is None else scale - cup_pour.EMPTY_G
        print(f"   workpiece {site} {n}번 뒤 {v} (컵 든 처음 {base}, 차이 "
              + ("-" if v is None or base is None else f"{v - base:+.5f}") + ") | 로봇 나온 양 "
              + ("-" if robot is None else f"{robot:.0f} g") + " | 저울 나온 양 " + ("-" if scale is None else f"{scale:.0f} g"), flush=True)
        row(data.get("실행ID"), site, f"{n}번 붓기 뒤 (나온 양 g 비교)", v, sp, base, robot, scale)

    cup_pour.append_csv = append

    full_test.SCALE_SHOW = re.compile(full_test.SCALE_SHOW.pattern + "|workpiece")   # scale 화면에도 보이게


def main():
    if not any(a.startswith("part=") and "pour" in a for a in sys.argv[1:]):
        sys.exit("쓰는 법: workpiece_check part=pour b=100 scale speed=100  (full_test 와 같은 옵션, part 에 pour 가 있어야 함)")
    hook()
    print("workpiece 비교: 빈손에서 reset, 컵 든 뒤·붓기마다 get_workpiece_weight 를 읽어 logs/workpiece.csv 에 남김", flush=True)
    full_test.logged("workpiece_check")


if __name__ == "__main__":
    main()
