"""작업 이름과 단계 이름(/labper/run 신호)을 화면에 쓸 말로 바꾼다. 신호를 듣는 것은 signals.py."""
import re


NAMES = {"pour_move": "붓기", "lid_open": "뚜껑 열기", "lid_close": "뚜껑 닫기", "shake_move": "섞기",
         "full_process": "전체 과정", "full_process2": "전체 과정", "slot_move": "슬롯 이동", "key_move": "키 이동"}
# 전체 과정(full_process)은 붓기 -> 뚜껑 닫기 -> 섞기. 단계 이름이 '9 설명' / 'lid_3 설명' / 'shake_2 설명' 꼴이다.
# full_process2 는 시작 전 통 확인을 'check_3 설명' 으로 낸다.
FULL_PROCESS = ("full_process", "full_process2")   # full_process2 는 앞에 뚜껑 열기가 붙은 판
PART_LABEL = {"check": "통 확인", "open": "뚜껑 열기", "": "붓기", "lid": "뚜껑 닫기", "shake": "섞기", "hand": "건네기", "wipe": "닦기"}
_PHASE = re.compile(r"^\s*(?:(check|open|lid|shake|wipe)_)?(\d+)(?:\s*/\s*(\d+))?\s+(.*)$")
_OPEN = re.compile(r"^\s*(open|handover)\s+(.*)$")            # 뚜껑 열기 부분은 번호 없이 'open 설명' 으로 온다


def describe(name, phase):
    """작업 이름, 단계 이름 -> {"label","part","step","total","text"}. 전체 과정이 아니면 part 는 None."""
    m = _PHASE.match(phase or "")
    out = {"label": NAMES.get(name, name or "작업"), "part": None, "step": None, "total": 0, "text": phase or ""}
    o = None if m else _OPEN.match(phase or "")
    if o:
        out["text"] = o.group(2)
        if name in FULL_PROCESS:
            out["part"] = PART_LABEL["open" if o.group(1) == "open" else "hand"]
    if m:
        out["step"], out["total"], out["text"] = int(m.group(2)), int(m.group(3) or 0), m.group(4)
        if name in FULL_PROCESS:
            out["part"] = PART_LABEL[m.group(1) or ""]
    return out
