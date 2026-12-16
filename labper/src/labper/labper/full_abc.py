# -*- coding: utf-8 -*-
# ============================================================
# full_abc: 컵 자리 A (0,0), B (0,1), C (0,2) 중 두 개까지 골라 붓는 통합 실행 (12-16 사용자: full_test 와 따로). 웹이 부르는 것도 이것.
#   full_test (A·B 만) 를 복사해 만듦. 다른 점: C 자리, 뚜껑 놓는 자리 (2,3), 걸레질이 C 받침을 피하고 (0,2)·(0,3) 칸을 안 닦음.
#   full_test 는 뚜껑을 C 자리에 내려놓으니, C 에 컵이나 받침이 있으면 full_test 를 쓰지 말 것
# 아래는 full_test 설명 그대로: full_process 시험본 (2026-12-15 사용자). 순서·옵션은 full_process 와 같고, 필요 없는 동선만 뺐음. 좌표 개선도 여기서.
#   full_process(웹 시작 포함)와 개별 프로그램은 예전 길 그대로. 짧은 길은 이 파일이 short / skip_open 을 줄 때만 씀
#   뺀 것:
#     A/B 확인 끝   : 시작좌표로 복귀 -> 없앰. 마지막 병 위에서 바로 통 위로
#     통 확인       : 시작좌표, 벌리기, Z 450, Z 520(갈 때·올 때), 시작좌표로 내려오기 -> 없앰
#     뚜껑 열기     : 시작좌표, 벌리기, 물러난 위쪽 -> 없앰 (Z 450 에서 바로 뚜껑 위로)
#                     뚜껑 들고 물러나기 + 놓을 자리 쪽으로 -> 한 번에
#     붓기          : 첫 벌리기 -> 없앰 (열기 끝에서 이미 벌림)
#     섞기 -> 걸레질 : 섞기 끝 시작좌표 위·시작좌표, 걸레질 첫 시작좌표 -> 없앰. 통 위 높은 곳(Z 520)에서 바로 걸레 위로 관절 이동
#                     (출발 전에 그 관절 이동을 충돌 모형으로 보고, 걸리면 예전처럼 시작좌표 위·시작좌표를 거침). 끝은 시작좌표
#   걸레질 (12-15 사용자): 맨 끝. 시작 전에 Enter 를 기다림 (나중에 웹 닦기 신호로 바꿀 자리, auto 여도 기다림. nonstop 이면 안 기다림, 12-16 사용자)
#     (1,3) 병 여유는 wipe_move 기본 50 mm. 옵션: wipe_move 와 같은 이름 (press= vel= pitch= m13= 등)
#   붓는 통 (12-16 사용자): A·B 자리에 병 대신 컵. 잡는 자리·붓는 자리·붓는 방법은 cup_pour 와 같음 (cup_pour.run_full), 관절 값으로만 판단.
#     드는 높이만 40 mm 늘려서 자리 위 높이(Z 344.7)와 앞뒤 길은 병 때와 같음. 병으로 하려면 full_process
#   남긴 것: 병에서 똑바로 올라가기 (그대로 옆으로 가면 손가락이 병을 침), 시작좌표 위 Z 450 (통 위에서 뚜껑 위로 바로 가면 병과 7 mm),
#            놓을 자리 앞 (뚜껑 위에서 바로 가면 든 뚜껑이 통에 부딪힘)  <- 12-15 가상 로봇 계산
# !! 로봇과 그리퍼가 움직임. 비상정지 버튼에 손을 두고 실행할 것 !!
#
# [실행] full_process 와 같은 옵션
#   ros2 run labper full_abc a=50 b=50                동작마다 Enter (처음에는 이걸로). a·b = 컵마다 쏟을 자갈 g (10~150)
#   ros2 run labper full_abc a=50 c=50                A·B·C 중 두 개 골라 붓기 (12-16 사용자). C 자리 = (0,2), 뚜껑은 (2,3) 에 놓음: 그 칸을 비울 것
#   ros2 run labper full_abc a=50 b=50 auto           처음에 Enter 한 번
#   ros2 run labper full_abc a=50 b=50 nonstop        Enter 없이 5초 세고 출발해 걸레질까지 끝까지 (컵 무게도 안 물음 -> cup_a= cup_b= 로 줄 것)
#                                                       충돌 복구, 뚜껑이 높은 곳에서 멈춤 같은 안전 확인은 그대로 Enter 를 기다림
#   cup_a=198 cup_b=198                                 자갈 담은 컵 무게 (컵 18 g 포함). 안 주면 물어봄 (nonstop 은 198 로 봄)
#   ros2 run labper full_abc part=open                통 확인 + 뚜껑 열기만
#   ros2 run labper full_abc part=wipe                걸레질만 (지금 자리에서 걸레 위로, 막히면 시작좌표 위·시작좌표를 거침)
#   nocheck 를 주거나 열기를 안 하면 그 앞뒤는 예전 길로 감
# [중단] Ctrl+C : 그 자리에서 멈추고 종료. 다시 할 때는 part= 로 남은 부분만
# [기록] full_process 와 같은 곳 (full_runs.csv 등) + 화면 내용 run_logs/
# ============================================================
import datetime
import builtins
import contextlib
import os
import sys
import time

import rclpy
from rclpy.signals import SignalHandlerOptions
import DR_init

from labper import collision, cup_pour, lid_close, pour_move, run_signal, shake_move, wipe_move
from labper.run_log import Log
from labper.pour_move import ROBOT_ID, RunLog, append_csv, r2, stop_robot


# --- 좌표 시험: 줄 앞의 # 을 지우고 값을 바꾸면 이 파일에서만 바뀜 (지금 적힌 값 = 원래 값) ---
# shake_move.MIX_XYZ = [525.0, -200.0, 520.0]      # 섞는 곳
# shake_move.START_UP_Z = 450.0                    # 시작좌표 위 높이
# pour_move.POUR_X = [605.13, -130.49, 271.59, 155.59, -88.06, -93.56]   # 붓기 위치 (실제 도착은 Z +10)

# --- 컵 자리 A (0,0), B (0,1), C (0,2) 중 두 개를 골라 부음 (12-16 사용자) ---
SITES = "ABC"                                        # 붓는 순서. C 하나만 부으면 시작좌표를 거침 (뚜껑 놓은 곳 -> C 는 받는 통과 44 mm 로 가까움, 계산)
MAX_CUPS = 2
# 팔 모양(관절값 차이) 검사는 이 프로그램에서만 끔 (12-16 사용자: 시험용이라 빼기). C 위 -> 붓는 곳은 첫 칸에 J4 가 30° 돌아 기준 20° 에 걸리지만
# 촘촘히 보면 이어지는 길임 (계산). 도달·관절 한계·손목 특이점·병과 간격 검사는 그대로
pour_move.CHECK_JUMP = shake_move.CHECK_JUMP = False
shake_move.BOTTLES.append(pour_move.C_X[:2])         # 통·뚜껑을 옮기는 길 검사에 C 자리도 넣음 (병 높이로 봐서 넉넉함)
wipe_move.BOTTLES[(0, 2)] = (718.0, -79.0)           # 걸레질은 C 받침을 피해 감 (안 고른 컵도 꽂혀 있을 수 있어 늘)
wipe_move.SKIP_CELLS.add((0, 3))                     # C 받침에 막혀 닿는 길이 없음 -> (0,2), (0,3) 은 안 닦음

# --- 뚜껑 놓는 자리: (1,2) (12-16 사용자 확인). 앞서 (2,3) 으로 옮겼던 값은 아래 주석에 남김 ---
# 주의: (1,2) 는 C 컵을 잡을 때 그리퍼가 뚜껑 위 약 10 mm 로 내려옴 (계산, 실제 확인 안 됨). C 를 쓸 때 닿는지 실제 로봇에서 봐야 함
# 값은 lid_open / lid_close 의 PLACE_X, PLACE_J 와 같음 (가상 로봇에서만 시험함)
# 예전 (2,3): LID_PLACE_X = [418.0, -229.0, 20.44, 122.66, -177.32, -51.45], LID_PLACE_J = [-28.82, 19.78, 97.86, -1.45, 60.01, -202.24], BACK/HIGH = 0.0, 340.0
LID_PLACE_X = [573.25, -71.21, 20.44, 122.66, -177.32, -51.45]
LID_PLACE_J = [-6.52, 33.04, 77.84, -2.25, 67.44, -179.80]
LID_PLACE_BACK, LID_PLACE_HIGH = 200.0, 225.0


@contextlib.contextmanager
def lid_place(module):
    """lid_open / lid_close 의 뚜껑 놓는 자리를 이 안에서만 바꿈 (걸레질도 lid_close 의 옛 값을 기준 자세로 써서 되돌려야 함)"""
    keep = module.PLACE_X, module.PLACE_J, module.PLACE_BACK, module.PLACE_HIGH
    module.PLACE_X, module.PLACE_J = list(LID_PLACE_X), list(LID_PLACE_J)
    module.PLACE_BACK, module.PLACE_HIGH = LID_PLACE_BACK, LID_PLACE_HIGH
    try:
        yield
    finally:
        module.PLACE_X, module.PLACE_J, module.PLACE_BACK, module.PLACE_HIGH = keep


def open_lid(node, auto, log, short=False):
    """labper 의 lid_open 을 고치지 않고 그대로 부름 (1번 뚜껑 = 격자 (3,1) 빈 통).
    통 잡는 좌표(BODIES)만 비워서, 뚜껑을 열어 놓는 곳에 내려놓고 그리퍼를 벌리는 데(1~14단계)까지만 함"""
    try:
        from labper import lid_open
    except ImportError:
        raise RuntimeError("labper 패키지를 못 찾음: source ~/ws_cobot_pjt/R_D2/labper/install/setup.bash")
    lid_open.BODIES = {}
    run_signal.phase("open 뚜껑 열고 내려놓기")    # lid_open 은 자기 단계 신호를 내지 않음
    with lid_place(lid_open):
        lid_open.run(node, 1, auto, None, 1.0, None, short=short)


def close_lid(node, auto, log, **kw):
    with lid_place(lid_close):
        lid_close.run(node, auto, log, **kw)


def wait_wipe_signal():
    """걸레질 시작 신호. 지금은 Enter (12-15 사용자: 웹 닦기 신호는 아직 없음 -> 만들면 여기를 바꿈). auto 여도 기다림 (nonstop 은 main 에서 안 부름)"""
    input("\n걸레질 시작 신호 대기: Enter = 걸레질 시작 (Ctrl+C = 여기서 끝냄) ")


def write_wipe(log, res, err):
    if getattr(log, "wipe", None):                       # 계획 전에 멈췄으면 기록할 것 없음
        opt, groups, out, started_at = log.wipe
        wipe_move.write_run(log, opt, groups, out, res, err, started_at, "통합 실행")


PARTS = {
    "open": ("뚜껑 열고 내려놓기 (빈 통)", "open_", open_lid, lambda log, res, err: None),
    "pour": ("컵 붓기 (A·B·C 중 고른 컵 -> 빈 통, 목표량)", "", None, lambda log, res, err: log.finish(res, err, "통합 실행")),   # run 은 main 에서 (목표량)
    "lid": ("뚜껑 닫기", "lid_", close_lid, lambda log, res, err: lid_close.write_run(log, res, err, "통합 실행")),
    "shake": ("통 잡고 기울여 섞기", "shake_", shake_move.run,
              lambda log, res, err: shake_move.write_run(log, res, err, "통합 실행")),
    "wipe": ("걸레질 (바닥 닦기)", "wipe_", None, write_wipe),            # run 은 main 에서 (옵션)
}
ORDER = ["open", "pour", "lid", "shake", "wipe"]
WHERE = {"A": "A 자리 (격자 0,0)", "B": "B 자리 (격자 1,0)", "C": "C 자리 (격자 2,0)", "통": "빈 통 자리 (격자 3,1)"}


class Missing(RuntimeError):
    pass


def check_bottles(node, auto, chosen, goals):
    """시작 전 통 확인 (12-14 사용자): 들지 않고 잡았다 바로 놓아 봄. 하나라도 없으면 시작좌표로 돌아와 Missing 을 냄 (wait_bottles 가 기다렸다 다시 봄)"""
    need = set(goals) if "pour" in chosen else set()
    if any(n in chosen for n in ("open", "lid", "shake")):
        need.add("통")
    if not need:                                         # 걸레질만: 확인할 통 없음
        return
    found = {}
    if need & set(SITES):
        with cup_pour.full_coords():                     # 컵 높이에서 잡아 봄 (12-16)
            pour_move.run(node, auto, RunLog(auto, prefix="check_"), bottles="".join(b for b in SITES if b in need), check=found,
                          to_home="통" not in need)
    if "통" in need:
        shake_move.run(node, auto, RunLog(auto, prefix="check_"), check=found,
                       short={"above": bool(need & set(SITES)), "stay": "open" in chosen})
    missing = [b for b in (*SITES, "통") if b in found and not found[b]]
    if missing:
        print("\n" + "!" * 60, flush=True)
        for b in missing:
            print(f"!! 통이 없음: {WHERE[b]}", flush=True)
        print("!! 작업을 시작하지 않고 시작좌표에서 기다림", flush=True)
        print("!" * 60, flush=True)
        raise Missing("통이 없음: " + ", ".join(WHERE[b] for b in missing))
    print("통 확인: 모두 있음 -> 작업 시작", flush=True)


def wait_bottles(node, auto, chosen, goals):
    """통 확인. 없으면 끝내지 않고 기다렸다가, 답(터미널 Enter, 웹은 '다시 확인' 버튼)을 받으면 통 확인을 처음부터 다시 함 (12-16 사용자).
    모두 있으면 돌아와서 작업을 끝까지 이어 감. 그만두려면 Ctrl+C (웹은 비상정지)"""
    while True:
        try:
            return check_bottles(node, auto, chosen, goals)
        except Missing as e:
            run_signal.phase("check_0 통을 넣기를 기다림")
            collision.wait_answer(str(e), "   통을 넣고 손을 뺀 뒤 Enter: 바로 로봇이 움직여 통 확인부터 다시 하고 끝까지 감  (그만두려면 Ctrl+C) ")
        print("\n========== [시작 전] 통이 있는지 다시 확인 ==========", flush=True)
        if "pour" in chosen:
            cup_pour.check_start(node)                   # 기다리는 동안 로봇·그리퍼가 바뀌었을 수 있음


WORDS = ("auto", "nonstop", "nocheck")   # = 없이 쓰는 옵션
NONSTOP_WAIT = 5      # nonstop: 출발 전에 세는 초 (이때 Ctrl+C 로 취소)
STEP_ASK = "Enter 를 누르면 진행"   # 각 프로그램이 단계마다 묻는 말


def skip_step_asks():
    """auto: 각 프로그램(pour_move, lid_close, shake_move)은 그대로 두고, 단계 진행을 묻는 Enter 만 건너뜀.
    다른 질문(뚜껑이 걸렸을 때 확인 등)은 그대로 물어봄"""
    real_input = builtins.input

    def ask(prompt=""):
        if STEP_ASK in str(prompt):
            print(str(prompt).replace(f"  - {STEP_ASK}", ""), flush=True)
            return ""
        return real_input(prompt)

    builtins.input = ask
    return real_input


def main():
    args = [{"non_stop": "nonstop", "non-stop": "nonstop"}.get(a.lower(), a.lower() if a.lower() in WORDS else a)
            for a in sys.argv[1:]]   # non_stop 처럼 써도 됨 (12-14 사용자가 non_stop 으로 쳐서 Enter 단계 실행이 됨)
    bad = [a for a in args if "=" not in a and a not in WORDS and not a.startswith("-")]
    if bad:   # 모르는 말은 조용히 무시하지 않고 멈춤 (잘못 쳐서 auto 가 꺼진 채 도는 일 막기)
        sys.exit(f"모르는 말: {', '.join(bad)}  (쓸 수 있는 것: {', '.join(WORDS)}, a=, b=, c=, part=..., 걸레질 옵션 press= 등)")
    nonstop = "nonstop" in args      # 시작 Enter 도 없이 5초 세고 출발
    auto = "auto" in args or nonstop
    chosen = ORDER
    for a in [a for a in args if a.startswith("part=")]:
        names = [n.strip() for n in a[5:].split(",") if n.strip()]
        if not names or any(n not in PARTS for n in names):
            sys.exit("쓰는 법: part=open,pour,lid,shake,wipe 중에서 고르기 (예: part=lid,shake)")
        chosen = [n for n in ORDER if n in names]
    opts = dict(a.split("=", 1) for a in args if "=" in a and not a.startswith("part="))
    wopt = None
    wkeys = {k: opts.pop(k) for k in list(opts) if k in wipe_move.KEYS}   # 걸레질 옵션 (붓기 옵션과 이름이 안 겹침)
    if "wipe" in chosen:
        try:
            wopt = wipe_move.parse_opts(wkeys)
            wopt["groups"] = wipe_move.plan(wopt)          # 출발 전에 계획 (약 6 초). 걸레질 때 이것을 씀
        except (ValueError, RuntimeError) as e:
            sys.exit(wipe_move.USAGE.replace("wipe_move [plan|check|grab|dry] [auto]", "full_abc ... (걸레질 옵션)") + f"  ({e})")
    elif wkeys:
        sys.exit(f"걸레질 옵션 {', '.join(wkeys)} 은 part 에 wipe 가 있을 때만")
    goals, cups = {}, {}
    if "pour" in chosen:
        usage = ("쓰는 법: full_abc a=50 b=50 [cup_a=198] [cup_b=198] [auto|nonstop] [part=...]  "
                 "(a·b·c 중 두 개까지 = 컵마다 쏟을 자갈 g, 하나만 주면 그 컵만. cup_a·cup_b·cup_c = 자갈 담은 컵 무게 g, 컵 포함)")
        try:
            for k in SITES.lower():
                if k in opts:
                    goals[k.upper()] = float(opts.pop(k))
                if f"cup_{k}" in opts:
                    cups[k.upper()] = float(opts.pop(f"cup_{k}"))
        except ValueError as e:
            sys.exit(usage + f"  ({e})")
        if len(goals) > MAX_CUPS:
            sys.exit(usage + f"  (컵은 {MAX_CUPS} 개까지)")
        if not goals or opts or set(cups) - set(goals) or not all(10 <= g <= 150 for g in goals.values()):
            sys.exit(usage + (f"  (모르는 옵션: {', '.join(opts)})" if opts else "  (a·b·c 는 10~150 g, cup_a·cup_b·cup_c 는 붓는 컵만)"))
        normal = cup_pour.CUP_STD + cup_pour.CUP_G
        for k, g in goals.items():
            low = max(40.0, g + 10.0) + cup_pour.CUP_G
            top, asked = 300.0 + cup_pour.CUP_G, k not in cups
            while True:
                if asked:
                    try:
                        t = "" if nonstop else input(f"{k} 자리 컵 무게 (컵 포함) 넣고 Enter. 그냥 Enter = {normal:g}: ").strip()
                        cups[k] = float(t) if t else normal
                    except ValueError:
                        print("   숫자로", flush=True)
                        continue
                    except (KeyboardInterrupt, EOFError):
                        print("\n취소 (로봇은 안 움직임)", flush=True)
                        sys.exit(1)
                if low <= cups[k] <= top:
                    break
                msg = f"{k} 컵 {cups[k]:g} g: 컵 포함 {low:.0f}~{top:.0f} g 이어야 {g:g} g 을 쏟을 수 있음"
                if not asked or nonstop:
                    sys.exit(msg)
                print("   " + msg, flush=True)
        print("붓기 목표: " + ", ".join(f"{k} 컵 {cups[k]:g} g (컵 포함) 에서 {g:g} g" for k, g in goals.items())
              + f" -> 받는 병 {cup_pour.EMPTY_G + sum(goals.values()):g} g (병 포함, 뚜껑 빼고)", flush=True)
    elif opts:
        sys.exit(f"모르는 옵션: {', '.join(opts)}")

    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    node = rclpy.create_node("full_abc", namespace=ROBOT_ID)
    DR_init.__dsr__node = node
    t0 = time.monotonic()
    run_id = datetime.datetime.now().strftime("%Y%m%d_%H%M%S")
    done, times, result, error, code = [], {}, "오류", "", 1
    sig = None
    mode = ""
    if auto:
        print(f"자동 실행: {' -> '.join(PARTS[n][0] for n in chosen)}", flush=True)
        print("!! 로봇과 그리퍼가 끝까지 멈추지 않고 움직임. 비상정지 버튼에 손을 둘 것 !!", flush=True)
        try:
            if nonstop:
                for n in range(NONSTOP_WAIT, 0, -1):
                    print(f"{n}초 뒤 출발 (Ctrl+C = 취소)", flush=True)
                    time.sleep(1.0)
            else:
                input("Enter 를 누르면 시작 (Ctrl+C = 취소)")
        except (KeyboardInterrupt, EOFError):
            print("\n취소", flush=True)
            node.destroy_node()
            rclpy.shutdown()
            sys.exit(1)
        skip_step_asks()
    sig = run_signal.RunSignal("full_process").start()    # 통합 실행 전체를 한 번에 녹화. 관제 PC·HMI 가 통합 실행으로 알아보게 이름은 full_process (full_fast 와 같음)
    try:
        if "pour" in chosen:
            cup_pour.check_start(node)                   # 그리퍼가 잠겼거나 자리에 내려가 있으면 시작하지 않음
        if "nocheck" not in args:
            print("\n========== [시작 전] 통이 있는지 확인 ==========", flush=True)
            wait_bottles(node, auto, chosen, goals)
        for k, name in enumerate(chosen, 1):
            title, prefix, run, write = PARTS[name]
            if name == "pour":
                run = lambda node, auto, log, **kw: cup_pour.run_full(node, auto, log, goals, cups, **kw)
            if name == "wipe":
                run = lambda node, auto, log, **kw: wipe_move.run_full(node, auto, log, wopt, **kw)
            # 부분 사이에 시작좌표 들르지 않기 (12-14 저녁 사용자: 쓸데없는 궤적 빼기, 백업 backup_20261214_1740)
            prev = chosen[k - 2] if k > 1 else None
            nxt = chosen[k] if k < len(chosen) else None
            kw = {"open": {"short": "nocheck" not in args},     # 통 확인이 시작좌표 위(Z 450)에서 끝나 있음
                  "pour": {"from_here": prev == "open" and next(iter(goals), "") != "C", "to_home": nxt != "lid", "skip_open": prev == "open"},   # C 하나만이면 시작좌표를 거침
                  "lid": {"from_here": prev == "pour"}, "shake": {"from_here": prev == "lid", "to_home": nxt != "wipe"},
                  "wipe": {"from_here": True}}.get(name, {})    # 어디서든 지금 자리에서 검사한 관절 이동 (part=wipe 로 다시 할 때도)
            print(f"\n========== [{k}/{len(chosen)}] {title} ==========", flush=True)
            if name == "wipe":
                if nonstop:
                    print("nonstop: 걸레질 신호를 기다리지 않고 바로 시작", flush=True)
                else:
                    wait_wipe_signal()
            log = RunLog(auto, prefix=prefix)
            res, err = "오류", ""
            try:
                run(node, auto, log, **kw)
                res = "완료"
            except (KeyboardInterrupt, EOFError):
                res, err = "중단", "Ctrl+C"
                raise
            except Exception as e:
                err = str(e)
                raise
            finally:
                log.end(res)
                mode = log.mode or mode
                times[name] = sum(r[2] for r in log.rows)
                try:
                    write(log, res, err)
                except OSError as e:
                    print(f"기록 실패: {e}", flush=True)
            done.append(name)
        code, result = 0, "완료"
        print("\n========== 모두 완료 ==========", flush=True)
    except (KeyboardInterrupt, EOFError):
        print("\n중단", flush=True)
        result, error = "중단", "Ctrl+C"
        stop_robot(node)
    except Exception as e:
        print(f"\n오류로 멈춤: {e}", flush=True)
        error = str(e)
        stop_robot(node)
    finally:
        sig.stop(result)      # 동작이 끝났으니 녹화도 끝 (메모 입력 시간은 빼기)
        note = ""
        if result == "완료" and not auto:
            try:
                note = input("메모 (예: 부은 양, 뚜껑 상태, 섞인 정도. 없으면 Enter): ").strip()
            except (KeyboardInterrupt, EOFError):
                pass
        left = [n for n in chosen if n not in done]
        row = {"실행ID": run_id, "날짜": datetime.datetime.now().strftime("%Y-%m-%d %H:%M:%S"), "로봇": mode,
               "auto": int(auto), "결과": result, "오류/중단 내용": error,
               "한 부분": ",".join(done), "못 한 부분": ",".join(left),
               "전체 시간(s)": r2(time.monotonic() - t0),
               "붓기 동작(s)": r2(times.get("pour")), "뚜껑 동작(s)": r2(times.get("lid")),
               "섞기 동작(s)": r2(times.get("shake")), "메모": note}
        try:
            append_csv("full_runs.csv", row)
            print(f"기록: full_runs.csv (전체 {row['전체 시간(s)']} s)", flush=True)
        except OSError as e:
            print(f"기록 실패: {e}", flush=True)
        if left and result != "완료":
            print(f"다시 할 때: ros2 run labper full_abc part={','.join(left)}", flush=True)
        node.destroy_node()
        rclpy.shutdown()
    sys.exit(code)


def logged():
    """화면 기록(run_logs)만 붙임. 실행 신호는 main 의 RunSignal 이 내므로 Log 쪽은 끔 (pour_test 와 같은 방식)"""
    old = os.environ.get("LABPER_RECORD")
    os.environ["LABPER_RECORD"] = "0"
    run_log = Log("full_abc")
    if old is None:
        del os.environ["LABPER_RECORD"]
    else:
        os.environ["LABPER_RECORD"] = old
    result = "오류"
    try:
        main()
    except SystemExit as e:
        result = "완료" if e.code in (0, None) else "오류"
        raise
    except Exception as e:
        run_log.error(e)
        raise
    finally:
        run_log.close(result)


if __name__ == "__main__":
    logged()
