# -*- coding: utf-8 -*-
"""로봇이 보내는 두 신호를 읽는 규칙을 한 곳에 모은다. 웹 서버(backend)와 HMI 가 같이 씀 — 한쪽만 고쳐 어긋나지 않게 여기 둔다.
 - /labper/run    : 실행 하나의 시작·진행·끝. JSON {"run","event":"start|alive|end","name","phase", 있을 때만 "total", 끝날 때 "result"}. 옛 신호(total 없음)도 받는다.
 - /labper/runner : web_runner 의 상태 (state, phase, result ...)
ROS 를 모른다 (순수 함수라 단독으로 시험할 수 있다)."""
import json
import re

RUN_TOPIC = "/labper/run"        # labper/run_signal.py 와 같은 이름
RUNNER_TOPIC = "/labper/runner"  # web_runner 가 자기 상태를 보내는 곳
DEFAULT_DOMAIN = 60
QOS_DEPTH = 50                   # 보내는 쪽과 같게 (RELIABLE, TRANSIENT_LOCAL)


def parse(data):
    """/labper/run 신호 글 -> dict (run, event, name, phase, total 은 항상 채움). 해석할 수 없으면 None."""
    try:
        d = json.loads(data)
    except (ValueError, TypeError):
        return None
    if not isinstance(d, dict) or not d.get("run"):
        return None
    try:
        total = int(d.get("total") or 0)
    except (ValueError, TypeError):
        total = 0
    return {**d, "run": d["run"], "event": str(d.get("event") or ""), "name": str(d.get("name") or ""),
            "phase": str(d.get("phase") or ""), "total": total}


ALIVE_S = 3.5                                   # web_runner 는 1초마다 상태를 보낸다. 이보다 오래 안 오면 꺼진 것
MIX_KEYS = ("open", "pour", "lid", "shake", "hand")      # '혼합 시작' 이 하는 부분 (순서대로)
WIPE_KEY = "wipe"
PART_KEYS = MIX_KEYS + (WIPE_KEY,)              # full_process 의 part= 이름
GOAL_MIN, GOAL_MAX = 50, 150                    # 컵마다 쏟는 양 (g). 최소 50 (12-18 사용자: 50 아래는 안 됨)
PICK_N = 2                                      # 혼합을 시작하려면 A·B·C 중 골라야 하는 컵 수

PROGRAM_NAMES = {"pour_move": "붓기",
                 "lid_open": "뚜껑 열기",
                 "slot_move": "슬롯 이동",
                 "key_move": "키 이동",
                 "pour": "붓기",
                 "lid_close": "뚜껑 닫기",
                 "full_process": "전체 과정",
                 "full_process2": "전체 과정",
                 "sig_test": "신호 시험",
                 "테스트": "시험",
                 "shake_move": "섞기"}      # 프로그램 이름 -> 화면 이름
FULL_PROCESS = ("full_process", "full_process2")   # full_process2 는 앞에 뚜껑 열기가 붙은 옛 판 (옛 기록용)


def program_label(name):
    return PROGRAM_NAMES.get(name, name or "작업")


def is_full_process(name):
    """통합 실행인가"""
    return name in FULL_PROCESS


def part_of(phase):
    """단계 이름 -> 부분 이름. 시작 전(통 확인)이거나 알 수 없으면 None.
    붓기 단계는 '9 ..' 또는 '3/10 ..' 처럼 숫자로 시작하고, 건네기는 'handover ..', 나머지는 open ..., lid_3 ..., shake_2 ..."""
    sp = split_phase_name((phase or "") + " ")      # 설명 없이 '9' 만 와도 읽히게 빈칸을 붙임
    key = (sp[0] or "pour") if sp else None
    return key if key in PART_KEYS else None


def alive(received_at, now):
    """상태를 받은 지 얼마 안 됐는가 (실행 노드가 켜져 있는가)"""
    return received_at is not None and now - received_at < ALIVE_S


def version_differs(mine, status):
    """로봇 쪽(web_runner)이 다른 버전의 코드로 도는가. 어느 한쪽이라도 모르면 (옛 web_runner 는 안 알림) False"""
    robot = (status or {}).get("version")
    return bool(mine and robot and mine != robot)


def restart_parts(status):
    """중단·오류로 끝난 작업의 남은 부분 (멈춘 부분의 처음부터). 이어 할 것이 없으면 [].
    붓기에서 끝났으면 []: 이미 부은 양을 몰라 목표량을 또 붓게 된다. 닦기는 따로 하는 일이라 닦기만 다시."""
    if not status or status.get("state") != "idle" or status.get("result") not in ("중단", "오류"):
        return []
    part = part_of(status.get("phase"))
    if part == "pour" or part is None:
        return []
    if part == WIPE_KEY:
        return [WIPE_KEY]
    return list(MIX_KEYS[MIX_KEYS.index(part):])


# ---- 단계 이름 해석 (backend 와 HMI 가 같이 씀) ----
# 전체 과정은 통 확인 -> 뚜껑 열기 -> 붓기 -> 뚜껑 닫기 -> 섞기 -> 건네기, 닦기는 따로. 단계 이름 꼴:
#   붓기 '9 설명' · '9/27 설명', 접두 'check_3 ..' 'lid_3 ..' 'shake_2 ..' 'wipe_11 ..', 번호 없음 'open ..' 'handover ..'
# 부분마다 번호가 1부터 다시 시작하므로 PART_BASE 를 더해 전체 순서가 이어지게 한다.
PART_BASE = {"check": -200, "open": -100, "": 0, "lid": 100, "shake": 200, "hand": 300, "wipe": 400}
PART_LABEL = {"check": "통 확인", "open": "뚜껑 열기", "": "붓기", "lid": "뚜껑 닫기", "shake": "섞기", "hand": "건네기", "wipe": "닦기"}
UNNUMBERED = ("open", "hand")                          # 번호 없이 'open 설명' · 'handover 설명' 으로 오는 부분
PHASE_RE = re.compile(r"^\s*(?:(check|open|lid|shake|wipe)_)?(\d+)(?:\s*/\s*(\d+))?\s+(.*)$")
OPEN_RE = re.compile(r"^\s*(open|handover)\s+(.*)$")


def split_phase_name(ph):
    """'lid_3 설명' -> ("lid", 3, 0, "설명"), '9/27 설명' -> ("", 9, 27, "설명"), 'handover 설명' -> ("hand", 0, 0, "설명").
    번호가 없는 이름이면 None. (부분 키, 단계 번호, 전체 단계 수(모르면 0), 설명)"""
    m = PHASE_RE.match(ph or "")
    if m:
        return (m.group(1) or "", int(m.group(2)), int(m.group(3) or 0), m.group(4))
    o = OPEN_RE.match(ph or "")
    return ("open" if o.group(1) == "open" else "hand", 0, 0, o.group(2)) if o else None


def sig_fields(phase):
    """보내는 쪽(로봇)이 신호에 싣는 값 {"part","step","text","total"}. 해석할 수 없으면 {} (옛 받는 쪽과 같게 필드를 생략)."""
    sp = split_phase_name(phase)
    if not sp:
        return {}
    out = {"part": sp[0] or "pour", "step": sp[1], "text": sp[3]}
    if sp[2]:
        out["total"] = sp[2]
    return out


def split_signal(d):
    """받은 신호(parse 결과) -> split_phase_name 과 같은 (부분 키, 번호, 전체 수, 설명) 또는 None.
    신호에 part 가 있으면 그대로 쓰고(로봇이 이미 계산), 없으면(옛 신호) 단계 이름을 해석한다."""
    part = d.get("part")
    if part is not None and "step" in d:
        key = "" if part == "pour" else str(part)
        if key in PART_LABEL:
            try:
                return (key, int(d["step"] or 0), int(d.get("total") or 0), str(d.get("text") or ""))
            except (ValueError, TypeError):
                pass
    sp = split_phase_name(d.get("phase"))
    if sp and sp[1] and not sp[2]:              # 전체 수만 실어 보내던 신호
        try:
            return (sp[0], sp[1], int(d.get("total") or 0), sp[3])
        except (ValueError, TypeError):
            pass
    return sp
