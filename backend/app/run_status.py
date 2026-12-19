"""작업 이름과 단계 이름(/labper/run 신호)을 화면에 쓸 말로 바꾼다. 신호를 듣는 것은 signals.py, 단계 이름 해석은 labper/runner_status.py (HMI 와 같이 씀)."""
import os
import sys

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "..", "labper", "src", "labper"))      # 앞에 둔다: 빌드된 옛 labper 가 먼저 잡히지 않게
from labper.runner_status import PART_LABEL, UNNUMBERED, split_signal      # noqa: E402


NAMES = {"pour_move": "붓기", "lid_open": "뚜껑 열기", "lid_close": "뚜껑 닫기", "shake_move": "섞기",
         "full_process": "전체 과정", "full_process2": "전체 과정", "slot_move": "슬롯 이동", "key_move": "키 이동"}
# 전체 과정(full_process)은 붓기 -> 뚜껑 닫기 -> 섞기. 단계 이름이 '9 설명' / 'lid_3 설명' / 'shake_2 설명' 꼴이다.
# full_process2 는 시작 전 통 확인을 'check_3 설명' 으로 낸다.
FULL_PROCESS = ("full_process", "full_process2")   # full_process2 는 앞에 뚜껑 열기가 붙은 판


def describe(name, phase, sig=None):
    """작업 이름, 단계 이름 -> {"label","part","step","total","text"}. 전체 과정이 아니면 part 는 None.
    sig: 받은 /labper/run 신호. 로봇이 부분·단계를 실어 보냈으면 그것을 쓰고, 없으면 단계 이름을 해석한다."""
    sp = split_signal({**(sig or {}), "phase": phase})
    out = {"label": NAMES.get(name, name or "작업"), "part": None, "step": None, "total": 0, "text": phase or ""}
    if sp:
        key, step, total, text = sp
        out.update(step=None if key in UNNUMBERED and not step else step, total=total, text=text)
        if name in FULL_PROCESS:
            out["part"] = PART_LABEL[key]
    return out
