# -*- coding: utf-8 -*-
"""web_runner 의 상태(/labper/runner) 를 읽는 규칙. 웹 서버(backend)와 HMI 가 같이 씀 — 한쪽만 고쳐 어긋나지 않게 여기 한 곳에 둔다.
ROS 를 모른다 (순수 함수라 단독으로 시험할 수 있다)."""
ALIVE_S = 3.5                                   # web_runner 는 1초마다 상태를 보낸다. 이보다 오래 안 오면 꺼진 것
MIX_KEYS = ("open", "pour", "lid", "shake", "hand")      # '혼합 시작' 이 하는 부분 (순서대로)
WIPE_KEY = "wipe"


def part_of(phase):
    """단계 이름 -> 부분 이름. 시작 전(통 확인)이거나 알 수 없으면 None.
    붓기 단계는 '9 ..' 또는 '3/10 ..' 처럼 숫자로 시작하고, 건네기는 'handover ..', 나머지는 open ..., lid_3 ..., shake_2 ..."""
    head = (phase or "").split(" ")[0]
    if head.isdigit() or "/" in head and head.split("/")[0].isdigit():
        return "pour"
    if head == "handover":
        return "hand"
    key = head.split("_")[0]
    return key if key in ("open", "lid", "shake", "wipe") else None


def alive(received_at, now):
    """상태를 받은 지 얼마 안 됐는가 (실행 노드가 켜져 있는가)"""
    return received_at is not None and now - received_at < ALIVE_S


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
