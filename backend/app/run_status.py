"""작업 이름과 단계 이름(/labper/run 신호)을 화면에 쓸 말로 바꾼다. 신호를 듣는 것은 signals.py, 단계 이름 해석은 labper/runner_status.py (HMI 와 같이 씀)."""
import os
import sys

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "..", "labper", "src", "labper"))      # 앞에 둔다: 빌드된 옛 labper 가 먼저 잡히지 않게
from labper.runner_status import PART_LABEL, UNNUMBERED, is_full_process, program_label, split_phase_name, split_signal      # noqa: E402,F401


def describe(name, phase, sig=None):
    """작업 이름, 단계 이름 -> {"label","part","action","step","total","text"}. 전체 과정이 아니면 part(화면 이름)·action(단계 키)은 None.
    sig: 받은 /labper/run 신호. 로봇이 부분·단계를 실어 보냈으면 그것을 쓰고, 없으면 단계 이름을 해석한다."""
    sp = split_signal({**(sig or {}), "phase": phase})
    out = {"label": program_label(name), "part": None, "action": None, "step": None, "total": 0, "text": phase or ""}
    if sp:
        key, step, total, text = sp
        out.update(step=None if key in UNNUMBERED and not step else step, total=total, text=text)
        if is_full_process(name):
            out["part"], out["action"] = PART_LABEL[key], key or "pour"
    return out
