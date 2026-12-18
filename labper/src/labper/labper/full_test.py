# -*- coding: utf-8 -*-
# ============================================================
# full_test: full_process 시험본 (2026-12-15 사용자). 순서·옵션은 full_process 와 같고, 필요 없는 동선만 뺐음. 좌표 개선도 여기서.
#   컵 자리 (12-16 사용자): A (0,0), B (0,1), C (0,2) 중 두 개까지 골라 부음. 연 뚜껑은 (2,3) 에 놓음 (예전 자리 (0,2) 가 C 자리라 옮김).
#   걸레질은 C 받침을 피하고 (0,2)·(0,3) 칸을 안 닦음. 통이 없으면 끝내지 않고 기다렸다가 Enter 에 없던 자리만 다시 확인함
#   건네기 (12-16 사용자): 섞은 통을 내려놓지 않고 옆(3번 열 바깥)에 선 사람에게 팔을 뻗어 내밀고, 사람이 위로 들어 올리면 놓음 (handover). 그다음 걸레질. 웹은 아직 이 부분을 안 보냄
#   빈 통 넣기 (12-17 저녁 사용자): 사람에게서 빈 통을 받지 않음. 건네고 물러난 뒤 고정 자리 (696, -241.8) 의 2 cm 받침 위에 선 빈 통을
#     TCP Z 123, 자세 (179, -89, -88) 로 잡아 (1,3) 받침에 넣음 (handover fetch, handback.fetch). 그다음 걸레질.
#     실행 전에 그 자리에 빈 통을 세워 둘 것. 넣기 없이 하려면 nofetch. (예전: 사람에게서 넛지로 받아 책상에 둠 -> full_test 에서 뺌)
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
# [실행] full_process 와 같은 옵션. 속도: speed=100 (1~100) 을 붙이면 작업 말고 이동이 full_fast 처럼 빨라짐, 안 붙이면 원래 속도
#   ros2 run labper full_test a=50 b=50                동작마다 Enter (처음에는 이걸로). a·b = 컵마다 쏟을 자갈 g (10~150)
#   ros2 run labper full_test a=50 c=50                A·B·C 중 두 개 골라 붓기 (12-16 사용자). C 자리 = (0,2), 뚜껑은 (2,3) 에 놓음: 그 칸을 비울 것 (lid=12 면 (1,2))
#   ros2 run labper full_test a=50 b=50 auto           처음에 Enter 한 번
#   ros2 run labper full_test a=50 b=50 nonstop        Enter 없이 바로 출발해 걸레질까지 끝까지 (컵 무게도 안 물음)
#                                                       충돌 복구, 뚜껑이 높은 곳에서 멈춤 같은 안전 확인은 그대로 Enter 를 기다림
#                                                       컵 무게는 넣지 않음: 늘 로봇이 손목 관절로 잰 값을 씀 (못 재면 그 컵은 붓지 않고 제자리에 놓고 멈춤, 12-16 사용자)
#   ros2 run labper full_test part=pour c=50 nocheck nonstop hold   컵을 들고 붓는 위치까지만 가서 멈춤. Enter 를 누르면 붓지 않고 제자리에 놓음
#   ros2 run labper full_test a=50 c=50 nonstop speed=50   빈손 이동만 최대의 50 % 로 (1~100). 물건 든 이동·내려놓기·무게 재기·붓기는 그대로
#   ros2 run labper full_test part=pour b=100 scale ref=1   컵 든 기준 재기 방법 비교 (ref=1 한 번=기본, wait 두 번 움직이고 첫 값만, 2 두 번 평균)
#   ros2 run labper full_test part=pour b=100 scale speed=100 wp   위와 같고, 컨트롤러 get_workpiece_weight 도 읽어 비교 (logs/workpiece.csv, 12-18)
#   ros2 run labper full_test part=pour a=50 scale speed=100   저울 확인: 붓기 전 컵 무게, 기울일 때마다 받는 병 무게를 물어 로봇 값과 비교·기록 (측정 개선용)
#   ros2 run labper full_test part=hand,wipe nonstop   (1,3) 에 놓인 통을 집어 사람에게 건네고, 고정 자리의 빈 통을 (1,3) 에 넣고, 걸레질 (load_g= 로 통 무게를 줄 수 있음)
#   ros2 run labper full_test a=50 c=50 nonstop nofetch   건네기만 하고 빈 통은 안 넣음
#   빈 통 자리는 handback.DEFAULTS 의 pick_x·pick_y·pick_z·stand, 넣는 받침 TCP xy 는 in_x·in_y (full_test 옵션으로는 못 바꿈)
#   ros2 run labper full_test part=open,pour,lid,shake,wipe a=50 c=50 nonstop   건네기 없이 (섞은 통을 제자리에 내려놓음)
#   ros2 run labper full_test part=open                통 확인 + 뚜껑 열기만
#   ros2 run labper full_test part=wipe                걸레질만 (먼저 홈(시작좌표)으로 간 뒤 걸레 위로. 지금 자리에서 바로 가려면 here 를 붙임) (12-17 사용자)
#   ros2 run labper full_test a=50 c=50 nocup          시작 전 컵(A·B·C) 잡아 보기를 뺌 (받는 통만 봄). 기본은 컵도 봄 (12-18 사용자: 다시 켬. check 는 옛 옵션, 있어도 됨)
#   nocheck 를 주거나 열기를 안 하면 그 앞뒤는 예전 길로 감
# [중단] Ctrl+C : 그 자리에서 멈추고 종료. 다시 할 때는 part= 로 남은 부분만
# [기록] full_process 와 같은 곳 (full_runs.csv 등) + 화면 내용 run_logs/
# ============================================================
import datetime
import builtins
import contextlib
import os
import re
import sys
import time

import rclpy
from rclpy.signals import SignalHandlerOptions
import DR_init

from labper import collision, cup_pour, handback, handover, lid_close, link, pour_move, run_log, run_signal, shake_move, wipe_move
from labper.run_log import Log
from labper.pour_move import ROBOT_ID, RunLog, append_csv, r2, stop_robot


# --- 좌표 시험: 줄 앞의 # 을 지우고 값을 바꾸면 이 파일에서만 바뀜 (지금 적힌 값 = 원래 값) ---
# shake_move.MIX_XYZ = [525.0, -200.0, 520.0]      # 섞는 곳
# shake_move.START_UP_Z = 450.0                    # 시작좌표 위 높이
# pour_move.POUR_X = [605.13, -130.49, 271.59, 155.59, -88.06, -93.56]   # 붓기 위치 (실제 도착은 Z +10)

# --- 컵 자리 A (0,0), B (0,1), C (0,2) 중 두 개를 골라 부음 (12-16 사용자) ---
SITES = "ABC"                                        # 붓는 순서. C 하나만 부으면 시작좌표를 거침 (뚜껑 놓은 곳 -> C 는 받는 통과 44 mm 로 가까움, 계산)
MAX_CUPS = 2
shake_move.BOTTLES.append(pour_move.C_X[:2])         # 통·뚜껑을 옮기는 길 검사에 C 자리도 넣음 (병 높이로 봐서 넉넉함)
wipe_move.BOTTLES[(0, 2)] = (718.0, -79.0)           # 걸레질은 C 받침을 피해 감 (안 고른 컵도 꽂혀 있을 수 있어 늘)

wipe_move.BOTTLES[(0, 3)] = (handback.DEFAULTS["pick_x"], handback.DEFAULTS["pick_y"])   # 빈 통이 서 있던 2 cm 받침 (12-17 사용자). 어차피 안 닦는 칸

# --- 뚜껑 놓는 자리: 예전 자리 (0,2) 가 C 자리라 옮김 (12-16 사용자). 높이·손목 방향은 예전 자리와 같고 관절값은 계산값 ---
# 늘 (2,3) (12-16 14:56 뒤 사용자. 그 전에는 (1,2) 였고, 거기는 C 컵을 잡을 때 그리퍼가 뚜껑 위 약 10 mm, 계산). lid=12 를 주면 (1,2)
# (2,3) 은 바로 앞이 받는 통이라 물러나는 곳이 로봇 쪽이 아니라 똑바로 340 mm 위 (200, 225 면 통에 걸림, 계산)
# 이름 -> (좌표, 관절값, 로봇 쪽으로 물러나는 거리, 위로). 관절값은 실행할 때 fkin 으로 5 mm 안인지 다시 봄 (lid_open, lid_close)
LID_PLACES = {
    "12": ([568.0, -79.0, 20.44, 122.66, -177.32, -51.45], [-7.62, 32.47, 78.34, -2.19, 67.47, -180.93], 200.0, 225.0),
    # 12-17 사용자가 뚜껑을 잡고 내려와 key_move 로 딴 값. 옛 값(계산) [418.0, -229.0, 20.44, 122.66, -177.32, -51.45], [-28.82, 19.78, 97.86, -1.45, 60.01, -202.24]
    "23": ([424.12, -218.24, 22.49, 4.68, 179.12, -152.96], [-28.52, 20.72, 96.05, 0.40, 62.49, -186.11], 0.0, 340.0),
}
LID_FILE = os.path.join(pour_move.LOG_DIR, "lid_place.txt")   # 열 때 놓은 자리. 다 닫으면 지움 (part=lid 로 따로 닫을 때 씀)
lid_at = ["23"]                                               # 이번 실행의 뚜껑 자리 (main 에서 정함)


def saved_lid():
    """지난 열기에서 뚜껑을 놓은 자리 ("12", "23"). 놓아 둔 것이 없으면 None"""
    try:
        with open(LID_FILE) as f:
            name = f.read().strip()
    except OSError:
        return None
    return name if name in LID_PLACES else None


def choose_lid(chosen, want):
    """뚜껑 자리를 정함. want = lid= 옵션 (없으면 None). 열지 않고 닫기만 하면 지난번에 놓은 자리"""
    if want is not None and want not in LID_PLACES:
        raise ValueError("lid= 는 12 나 23")
    return want or (None if "open" in chosen else saved_lid()) or "23"


@contextlib.contextmanager
def lid_place(module):
    """lid_open / lid_close 의 뚜껑 놓는 자리를 이 안에서만 바꿈 (걸레질도 lid_close 의 옛 값을 기준 자세로 써서 되돌려야 함)"""
    names = ("PLACE_X", "PLACE_J", "PLACE_BACK", "PLACE_HIGH")
    keep = [getattr(module, n) for n in names]
    for n, v in zip(names, LID_PLACES[lid_at[0]]):
        setattr(module, n, list(v) if isinstance(v, list) else v)
    try:
        yield
    finally:
        for n, v in zip(names, keep):
            setattr(module, n, v)


def open_lid(node, auto, log, short=False):
    """labper 의 lid_open 을 고치지 않고 그대로 부름 (1번 뚜껑 = 격자 (3,1) 빈 통).
    통 잡는 좌표(BODIES)만 비워서, 뚜껑을 열어 놓는 곳에 내려놓고 그리퍼를 벌리는 데(1~14단계)까지만 함"""
    try:
        from labper import lid_open
    except ImportError:
        raise RuntimeError("labper 패키지를 못 찾음: source ~/ws_cobot_pjt/R_D2/labper/install/setup.bash")
    lid_open.BODIES = {}
    run_signal.phase("open 뚜껑 열고 내려놓기")    # lid_open 은 자기 단계 신호를 내지 않음
    os.makedirs(pour_move.LOG_DIR, exist_ok=True)
    with open(LID_FILE, "w") as f:                # 놓기 전에 적음 (놓은 뒤 멈춰도 남게)
        f.write(lid_at[0])
    with lid_place(lid_open):
        lid_open.run(node, 1, auto, None, 1.0, None, short=short)


def close_lid(node, auto, log, **kw):
    with lid_place(lid_close):
        lid_close.run(node, auto, log, **kw)
    if os.path.exists(LID_FILE):
        os.remove(LID_FILE)


def wait_wipe_signal():
    """걸레질 시작 신호. 지금은 Enter (12-15 사용자: 웹 닦기 신호는 아직 없음 -> 만들면 여기를 바꿈). auto 여도 기다림 (nonstop 은 main 에서 안 부름)"""
    input("\n걸레질 시작 신호 대기: Enter = 걸레질 시작 (Ctrl+C = 여기서 끝냄) ")


def write_wipe(log, res, err):
    if getattr(log, "wipe", None):                       # 계획 전에 멈췄으면 기록할 것 없음
        opt, groups, out, started_at = log.wipe
        wipe_move.write_run(log, opt, groups, out, res, err, started_at, "통합 실행")


HAND_MIN_N, HAND_HOLD = 3.0, 0.6    # 건네기에서 놓는 기준: 위로 드는 힘이 통 무게의 절반, 적어도 3 N (약 300 g) 이고 이만큼(초) 이어질 때.
                                    # 12-17: 판단은 그대로, 판단 뒤 1 초 더 쥐고 있다가 벌림 (handover open_wait)
                                    # 통이 가벼워서(약 200 g) 절반(1 N)이면 힘 값 흔들림에 저절로 놓을 수 있음. 그래서 살짝 힘주어 들어야 놓음
HAND_WAIT = 5                      # 사람이 통을 가져간 뒤 걸레질 전에 기다리는 초


def hand_options(goals, load=None):
    """handover 의 값. 통 무게 = load_g= 로 준 값, 없으면 빈 병 + 부은 목표량 (뚜껑 빼고), 붓기를 안 하면 handover 기본값"""
    P, _ = handover.options(["fake=auto"] + ([f"load_g={load}"] if load else []))
    if not load and goals:
        P["load_g"] = cup_pour.EMPTY_G + sum(goals.values())
    n = P["load_g"] / 1000.0 * handover.G
    P["drop"], P["hold"] = max(P["drop"], HAND_MIN_N / n), HAND_HOLD
    return P


def hand_over(node, auto, log, P, holding=False, fetch=True, to_home=True):
    """섞은 통을 옆에 선 사람에게 내밀고 있다가 사람이 받쳐 들면 놓음 (handover, 12-16 사용자: 섞기 다음, 걸레질 앞).
    holding: 섞기가 통을 든 채 끝남. 아니면 (1,3) 에 놓인 통을 잡는 것부터 (part=hand,wipe 로 이어 할 때)
    fetch: 놓고 물러난 뒤 고정 자리의 빈 통을 집어 (1,3) 받침에 넣음 (12-17 저녁 사용자). 아니면 물러나 시작좌표로"""
    log.hand = [{}, P, ("섞기에서 이어서" if holding else "pick") + (" fetch" if fetch else "")]
    log.phase = lambda name: None
    log.hand[0] = handover.run(node, log, P, held=holding, from_high=holding, pick=not holding, fetch=fetch,
                                 to_home=to_home)      # 다음이 걸레질이면 시작좌표에 안 들르고 높은 곳에서 끝 (12-17 사용자)
    log.mode = log.hand[0]["mode"]


def refuse_if_holding(node):
    """건네기부터 다시 시작할 때: 그리퍼가 통을 문 채면 시작하지 않음 (첫 동작이 그리퍼 벌리기라 들고 있던 통이 떨어짐)"""
    import DSR_ROBOT2 as dr
    link.guard(node, dr)
    while not dr._ros2_get_robot_system.wait_for_service(timeout_sec=2.0):
        print(f"기다리는 중: {dr._ros2_get_robot_system.srv_name}", flush=True)
    if dr.get_robot_system() != 0:
        return
    rg = pour_move.Gripper()
    if rg.status() & rg.GRIPPED:
        raise RuntimeError("그리퍼가 무언가를 잡고 있음: 이대로 시작하면 벌리면서 떨어뜨림. 손으로 통을 받치고 key_move 로 그리퍼를 연 뒤, 통을 (1,3) 에 놓고 다시 실행")


def write_hand(log, res, err):
    if getattr(log, "hand", None):
        handover.write_run(*log.hand, res, err)


PARTS = {
    "open": ("뚜껑 열고 내려놓기 (빈 통)", "open_", open_lid, lambda log, res, err: None),
    "pour": ("컵 붓기 (A·B·C 중 고른 컵 -> 빈 통, 목표량)", "", None, lambda log, res, err: log.finish(res, err, "통합 실행")),   # run 은 main 에서 (목표량)
    "lid": ("뚜껑 닫기", "lid_", close_lid, lambda log, res, err: lid_close.write_run(log, res, err, "통합 실행")),
    "shake": ("통 잡고 기울여 섞기", "shake_", shake_move.run,
              lambda log, res, err: shake_move.write_run(log, res, err, "통합 실행")),
    "hand": ("사람에게 통 건네기 (+ 고정 자리의 빈 통을 (1,3) 에 넣기)", "hand_", None, write_hand),      # run 은 main 에서 (통 무게)
    "wipe": ("걸레질 (바닥 닦기)", "wipe_", None, write_wipe),            # run 은 main 에서 (옵션)
}
ORDER = ["open", "pour", "lid", "shake", "hand", "wipe"]
WHERE = {"A": "A 자리 (격자 0,0)", "B": "B 자리 (격자 0,1)", "C": "C 자리 (격자 0,2, B 바로 옆)", "통": "받는 통 자리 (격자 1,3)"}   # 뚜껑·걸레·웹과 같은 표기


class Missing(RuntimeError):
    pass


def check_bottles(node, auto, chosen, goals, only=None):
    """시작 전 통 확인 (12-14 사용자): 들지 않고 잡았다 바로 놓아 봄. 하나라도 없으면 시작좌표로 돌아와 Missing 을 냄 (wait_bottles 가 기다렸다 다시 봄).
    only: 이 자리들만 봄 (다시 확인할 때). 반환: 시작좌표 위(Z 450)에서 끝났으면 True (받는 통까지 확인한 경우) -> 열기의 짧은 길을 쓸 수 있음"""
    need = set(goals) if "pour" in chosen else set()
    if any(n in chosen for n in ("open", "lid", "shake", "hand")):
        need.add("통")
    if only is not None:
        need &= only
    if not need:                                         # 걸레질만: 확인할 통 없음
        return False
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
        e = Missing("통이 없음: " + ", ".join(WHERE[b] for b in missing))
        e.sites = set(missing)
        raise e
    print("통 확인: 모두 있음 -> 작업 시작", flush=True)
    return "통" in need


def wait_bottles(node, auto, chosen, goals, cups=False):
    """통 확인. 없으면 끝내지 않고 기다렸다가, 답(터미널 Enter, 웹은 '다시 확인' 버튼)을 받으면 없던 자리만 다시 확인함 (12-16 사용자).
    모두 있으면 돌아와서 작업을 끝까지 이어 감. 반환은 check_bottles 와 같음. 그만두려면 Ctrl+C (웹은 비상정지)
    cups: 컵(A·B·C)도 봄. 평소에는 받는 통만 (12-17 사용자: 컵 있는지 확인 빼기). 컵이 없으면 붓기에서 잡은 폭으로 알고 안 부음"""
    only = None if cups else {"통"}
    while True:
        try:
            return check_bottles(node, auto, chosen, goals, only)
        except Missing as e:
            only = e.sites
            run_signal.phase(f"check_0 {e}")               # "통이 없음: C 자리 .." 웹이 이 말을 보고 알림 창을 띄움 (backend robot.py)
            collision.wait_answer(str(e), "   통을 넣고 손을 뺀 뒤 Enter: 바로 로봇이 움직여 없던 자리만 다시 확인하고 끝까지 감  (그만두려면 Ctrl+C) ")
        run_signal.phase("check_1 없던 자리만 다시 확인")   # 웹 알림 창을 닫음
        print(f"\n========== [시작 전] 없던 자리만 다시 확인: {', '.join(b for b in (*SITES, '통') if b in only)} ==========", flush=True)
        if "pour" in chosen:
            cup_pour.check_start(node)                   # 기다리는 동안 로봇·그리퍼가 바뀌었을 수 있음


FREE_MAX_J, FREE_MAX_LINE = 90.0, 1000.0     # speed=100 일 때 빈손 이동 (deg/s, mm/s). 관절은 12-16 사용자: 60 % (처음 150, 그다음 105)
SCALE_SHOW = re.compile(r"│|workpiece|한 번 더 잼|붓기 끝|붓기 목표|저울 확인|오류|중단|!!|모두 완료|다시 할 때|기록:|Traceback|Error|숫자|너무 다름|무게를 넣어야|^\s*\S*Error")
WORDS = ("auto", "nonstop", "nocheck", "hold", "scale", "nofetch", "here", "check", "nocup", "wp")   # = 없이 쓰는 옵션
RUB = 350.0           # 걸레 문지르는 속도 (mm/s). vel= 을 안 주면 늘 이 값 (12-16 사용자: 350 고정). wipe_move 따로 돌릴 때는 70
NONSTOP_WAIT = 0      # nonstop: 출발 전에 세는 초. 0 = 바로 시작 (12-16 사용자, 그 전 5)
STEP_ASK = "Enter 를 누르면 진행"   # 각 프로그램이 단계마다 묻는 말


FAST_DONE = False     # full_fast 가 이미 든 이동 속도를 올렸으면 True (두 번 올리지 않게)


def set_speed(text):
    """speed=50 : 이동 속도를 원래와 최대 사이 50 % 로 (1~100). 안 쓰면 원래 속도.
    12-16 17:50 사용자: full_test 에서도 speed=100 을 쓸 수 있게 -> 빈손 이동(최대 관절 150°/s, 직선 1000 mm/s)에 더해
    컵·통·뚜껑·걸레를 든 이동과 자리에 내리고 올리기도 full_fast 값까지 올림. 붓기·무게 재기·뚜껑 돌리기·닿기·걸레 문지르기·건네기는 그대로"""
    try:
        pct = float(text)
    except ValueError:
        pct = 0.0
    if not 1 <= pct <= 100:
        sys.exit("speed= 는 1~100 (빈손 이동 속도, 최대의 %)")
    from labper import lid_open
    if not FAST_DONE:
        from labper import full_fast
        full_fast.apply(pct / 100)
    for m in (lid_open, pour_move, lid_close, shake_move):
        m.FREE_J, m.FREE_LINE = max(m.VEL_J, FREE_MAX_J * pct / 100), max(m.FAST, FREE_MAX_LINE * pct / 100)
    print(f"이동 속도 {pct:g} % (빈손 관절 {shake_move.FREE_J:g}°/s, 직선 {shake_move.FREE_LINE:g} mm/s). 빈손으로 컵·통에 내려갈 때는 가까이(컵 8 cm, 통 16 cm 위)까지만 빠름.", flush=True)


def ask_cup_scale(goals):
    """scale: 시작 전에 컵마다 저울 값(컵 포함)을 물음. 그냥 Enter 면 그 컵은 비교 안 함 (12-16 사용자: 더 정확한 측정)"""
    print("\n저울 확인 (scale): 붓기 전 컵 무게를 넣고, 붓는 동안 기울일 때마다 받는 병(뚜껑 뺀 채, 병 포함) 저울 값을 넣음", flush=True)
    out = {}
    for k in goals:
        while True:
            s = input(f"   {k} 컵을 저울에 올린 값 (컵 포함 g, 모르면 그냥 Enter): ").strip()
            if not s:
                out[k] = None
                break
            try:
                v = float(s)
            except ValueError:
                print("   !! 숫자로", flush=True)
                continue
            if cup_pour.CUP_G <= v <= cup_pour.CUP_TOP:      # 12-17: 적은 값도 받음 (전엔 말없이 다시 물었음: 안내 줄이 scale 화면에서 숨겨짐)
                out[k] = v
                if v < cup_pour.CUP_G + goals[k] + 10:
                    print(f"   !! {k} 컵 {v:.0f} g: 자갈이 모자람 ({cup_pour.CUP_G + goals[k] + 10:.0f} g 이상 필요). 로봇이 재서 붓지 않을 것", flush=True)
                break
            print(f"   !! {cup_pour.CUP_G:.0f}~{cup_pour.CUP_TOP:.0f} g 사이로 (컵 포함)", flush=True)
    return out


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
    nonstop = "nonstop" in args or "scale" in args      # 시작 Enter 도 없이 바로 출발. scale 은 저울 값만 묻고 단계마다 Enter 를 안 기다림 (12-16 사용자)
    if "scale" in args and run_log._current is not None:   # 화면은 무게에 관한 줄만 (12-16 사용자: 로그 간단하게). 기록 파일에는 다 남음
        run_log._current.brief = SCALE_SHOW
    auto = "auto" in args or nonstop
    chosen = ORDER
    for a in [a for a in args if a.startswith("part=")]:
        names = [n.strip() for n in a[5:].split(",") if n.strip()]
        if not names or any(n not in PARTS for n in names):
            sys.exit("쓰는 법: part=open,pour,lid,shake,hand,wipe 중에서 고르기 (예: part=lid,shake)")
        chosen = [n for n in ORDER if n in names]
    opts = dict(a.split("=", 1) for a in args if "=" in a and not a.startswith("part="))
    if "speed" in opts:
        set_speed(opts.pop("speed"))
    if "ref" in opts:                       # 컵 든 기준 재기 방법 (12-17 사용자: 원인 가리기 시험). 1 (기본) | wait | 2
        ref = opts.pop("ref")
        if ref not in cup_pour.REFS:
            sys.exit("ref= 는 1 (한 번), wait (두 번 움직이고 첫 값만), 2 (두 번 평균). 기본 1")
        cup_pour.REF = ref
        print(f"컵 든 기준 재기: ref={ref} -> 기록 이름 {cup_pour.method_name()}", flush=True)
    wopt = None
    wkeys = {k: opts.pop(k) for k in list(opts) if k in wipe_move.KEYS}   # 걸레질 옵션 (붓기 옵션과 이름이 안 겹침)
    if "wipe" in chosen:
        wkeys.setdefault("vel", f"{RUB:g}")
        try:
            wopt = wipe_move.parse_opts(wkeys)
            wopt["groups"] = wipe_move.plan(wopt)          # 출발 전에 계획 (약 6 초). 걸레질 때 이것을 씀
        except (ValueError, RuntimeError) as e:
            sys.exit(wipe_move.USAGE.replace("wipe_move [plan|check|grab|dry] [auto]", "full_test ... (걸레질 옵션)") + f"  ({e})")
    elif wkeys:
        sys.exit(f"걸레질 옵션 {', '.join(wkeys)} 은 part 에 wipe 가 있을 때만")
    if "wp" in args:                        # 12-18 사용자: 컨트롤러 workpiece 무게를 손목 J4·저울과 비교 (logs/workpiece.csv)
        if "pour" not in chosen:
            sys.exit("wp (workpiece 비교) 는 part 에 pour 가 있을 때만")
        cup_pour.WP = True
        print("workpiece 비교: 빈손에서 reset, 컵 든 뒤·붓기마다 get_workpiece_weight 를 읽어 logs/workpiece.csv 에 남김", flush=True)
    want_lid = opts.pop("lid", None)
    if "scale" in args and "pour" not in chosen:
        sys.exit("scale (저울 확인) 은 part 에 pour 가 있을 때만")
    if "hold" in args and chosen != ["pour"]:
        sys.exit("hold (붓는 위치에서 멈춤) 는 part=pour 일 때만")
    load = opts.pop("load_g", None)
    if load is not None and "hand" not in chosen:
        sys.exit("load_g= (건넬 통 무게 g) 는 part 에 hand 가 있을 때만")
    goals = {}
    if "pour" in chosen:
        usage = ("쓰는 법: full_test a=50 b=50 [auto|nonstop] [part=...]  "
                 "(a·b·c 중 두 개까지 = 컵마다 쏟을 자갈 g, 하나만 주면 그 컵만. 컵 무게는 로봇이 재므로 넣지 않음)")
        try:
            for k in SITES.lower():
                if k in opts:
                    goals[k.upper()] = float(opts.pop(k))
        except ValueError as e:
            sys.exit(usage + f"  ({e})")
        if len(goals) > MAX_CUPS:
            sys.exit(usage + f"  (컵은 {MAX_CUPS} 개까지)")
        if not goals or opts or not all(10 <= g <= 150 for g in goals.values()):
            sys.exit(usage + (f"  (모르는 옵션: {', '.join(opts)})" if opts else "  (a·b·c 는 10~150 g)"))
        print("붓기 목표: " + ", ".join(f"{k} 컵에서 {g:g} g" for k, g in goals.items())
              + f" -> 받는 병 {cup_pour.EMPTY_G + sum(goals.values()):g} g (병 포함, 뚜껑 빼고)", flush=True)
    elif opts:
        sys.exit(f"모르는 옵션: {', '.join(opts)}")
    scale = ask_cup_scale(goals) if "scale" in args else None

    if "hand" in chosen:
        try:
            hopt = hand_options(goals, load)
        except ValueError as e:
            sys.exit(f"load_g= 는 건넬 통 무게 (g, 50~2000)  ({e})")
        print(f"건네기: 통 {hopt['load_g']:g} g 로 봄. 위로 드는 힘이 {hopt['drop'] * hopt['load_g'] / 1000 * handover.G:.1f} N 이상 {hopt['hold']:g} 초 이어지면 놓음", flush=True)

    try:
        lid_at[0] = choose_lid(chosen, want_lid)
    except ValueError as e:
        sys.exit(str(e))
    if "open" in chosen or "lid" in chosen:
        print(f"뚜껑 놓는 자리: 격자 ({lid_at[0][0]},{lid_at[0][1]})  x {LID_PLACES[lid_at[0]][0][0]:g}, y {LID_PLACES[lid_at[0]][0][1]:g}", flush=True)

    # 팔 모양(관절값 차이) 검사는 C 컵을 부을 때만 끔 (12-16 사용자): C 위 -> 붓는 곳은 첫 칸에 J4 가 30° 돌아 기준 20° 에 걸리지만
    # 촘촘히 보면 이어지는 길임 (계산). 도달·관절 한계·손목 특이점 검사는 그대로
    pour_move.CHECK_JUMP = "C" not in goals

    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    node = rclpy.create_node("full_test", namespace=ROBOT_ID)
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
        if chosen[0] == "hand":
            refuse_if_holding(node)
        above = False
        cups = "nocup" not in args                       # 컵 확인 다시 기본 (12-18 사용자). nocup 이면 받는 통만 (12-17 저녁에는 check 를 줄 때만)
        if "nocheck" not in args and (cups or any(n in chosen for n in ("open", "lid", "shake", "hand"))):
            print("\n========== [시작 전] 통이 있는지 확인 ==========", flush=True)
            above = wait_bottles(node, auto, chosen, goals, cups)
        for k, name in enumerate(chosen, 1):
            title, prefix, run, write = PARTS[name]
            if name == "pour":
                run = lambda node, auto, log, **kw: cup_pour.run_full(node, auto, log, goals, hold="hold" in args, scale=scale, **kw)
            if name == "wipe":
                run = lambda node, auto, log, **kw: wipe_move.run_full(node, auto, log, wopt, **kw)
            if name == "hand":
                run = lambda node, auto, log, **kw: hand_over(node, auto, log, hopt, **kw)
            # 부분 사이에 시작좌표 들르지 않기 (12-14 저녁 사용자: 쓸데없는 궤적 빼기, 백업 backup_20261214_1740)
            prev = chosen[k - 2] if k > 1 else None
            nxt = chosen[k] if k < len(chosen) else None
            kw = {"open": {"short": above},     # 통 확인이 시작좌표 위(Z 450)에서 끝났을 때만 짧은 길. 컵만 다시 확인했으면 시작좌표에서 끝나 예전 길
                  "pour": {"from_here": prev == "open" and next(iter(goals), "") != "C", "to_home": nxt != "lid", "skip_open": prev == "open"},   # C 하나만이면 시작좌표를 거침
                  "lid": {"from_here": prev == "pour"}, "shake": {"from_here": prev == "lid", "to_home": nxt != "wipe", "keep": nxt == "hand",
                                                                  "weigh": "scale" in args},      # 통 무게 재기는 저울 시험 때만 (12-17 사용자)
                  "hand": {"holding": prev == "shake", "fetch": "nofetch" not in args, "to_home": nxt != "wipe"},
                  "wipe": {"from_here": len(chosen) > 1 or "here" in args}}.get(name, {})    # 다른 부분 뒤에 이어 하면 지금 자리에서 검사한 관절 이동. 닦기만 따로 하면 홈(시작좌표)으로 먼저 가서 시작 (12-17 사용자). here 를 주면 닦기만 해도 지금 자리에서
            print(f"\n========== [{k}/{len(chosen)}] {title} ==========", flush=True)
            if name == "wipe":
                if prev == "hand" and auto:                  # 방금 사람이 통을 가져간 자리도 닦음: 손을 뺄 시간 (받기를 했어도: 사람이 책상 옆에 있음)
                    run_signal.phase("handover 손을 빼고 물러나세요 (곧 걸레질)")   # 웹 화면에 보임
                    for n in range(HAND_WAIT, 0, -1):
                        print(f"!! 손을 빼고 물러나세요: {n}초 뒤 걸레질 준비 (Ctrl+C = 여기서 끝냄)", flush=True)
                        time.sleep(1.0)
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
            print(f"다시 할 때: ros2 run labper full_test part={','.join(left)}", flush=True)
        node.destroy_node()
        rclpy.shutdown()
    sys.exit(code)


def logged(name="full_test", run=None):
    """화면 기록(run_logs)만 붙임. 실행 신호는 main 의 RunSignal 이 내므로 Log 쪽은 끔 (pour_test 와 같은 방식)"""
    old = os.environ.get("LABPER_RECORD")
    os.environ["LABPER_RECORD"] = "0"
    run_log = Log(name)
    if old is None:
        del os.environ["LABPER_RECORD"]
    else:
        os.environ["LABPER_RECORD"] = old
    result = "오류"
    try:
        (run or main)()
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
