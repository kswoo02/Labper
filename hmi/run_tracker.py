"""/labper/run 신호(JSON 문자열)로 지금 어떤 작업이 돌고 있는지 추적한다. ROS·Qt 를 모른다(시험하기 쉽게).

신호: {"run": 실행 id, "event": "start"|"alive"|"end", "name": 프로그램, "phase": 단계, "result": 완료/중단/오류}
 - alive 는 2초마다 온다. timeout_s 동안 신호가 없으면 '끊김'으로 닫는다. 다른 run 이 오면 앞의 것을 '끊김'으로 닫는다.
 - 단계 이름이 '9/17 설명' 꼴이면 번호(9)와 전체(17)를 뽑아 진행률을 낸다.
"""
import json
import time

from runs_store import PART_BASE, PART_LABEL, UNNUMBERED, is_full_process, split_phase_name      # 단계 이름 해석은 labper/runner_status.py (runs_store 가 찾는 경로를 맞춘다)
from labper.runner_status import split_signal

NAMES = {"pour_move": "붓기", "lid_open": "뚜껑 열기", "lid_close": "뚜껑 닫기", "shake_move": "섞기",
         "full_process": "전체 과정", "full_process2": "전체 과정", "slot_move": "슬롯 이동", "key_move": "키 이동"}


def korean(name):
    return NAMES.get(name, name or "작업")


def split_phase(phase):
    """'9/17 설명' -> (9, 17, '설명'), '9 설명' -> (9, 0, '설명') (전체 수를 모르면 0). 번호가 없으면 (None, None, 원문)."""
    sp = split_phase_name(phase)
    return sp[1:] if sp and sp[0] == "" else (None, None, phase or "")


class RunTracker:
    def __init__(self, timeout_s=10.0):
        self.timeout_s = timeout_s
        self.runs = {}             # 실행 id -> {"id","name","phase","t0","last","phase_t0"} (시각은 monotonic). 여러 개가 동시에 신호를 낼 수 있다
        self.last = None           # {"name","result","at"(time.time)}
        self.events = []           # 로그에 남길 일 [(레벨, 문구)]. 작업 시작·단계가 바뀔 때마다·끝(결과). take_events() 로 가져가면 비움

    @property
    def cur(self):
        """화면에 보여 줄 하나. 키 이동은 켜 두기만 하고 계속 신호를 내므로 다른 작업이 있으면 그쪽을 우선하고, 같은 부류면 가장 최근 시작한 것."""
        if not self.runs:
            return None
        return max(self.runs.values(), key=lambda r: (r["name"] != "key_move", r["t0"]))

    def _close(self, rid, result, now_wall):
        c = self.runs.pop(rid, None)
        if c:
            self.last = {"name": c["name"], "result": result, "at": now_wall}
            if c["name"] != "key_move":
                level = "ERROR" if result == "오류" else "WARN" if result in ("중단", "끊김") else "INFO"
                why = " (신호가 끊겨 끝난 것으로 봄: 로봇 프로그램이 꺼졌거나 네트워크가 끊겼는지 확인)" if result == "끊김" else ""
                self.events.append((level, f"작업 끝: {korean(c['name'])} · {result}{why} — 마지막 단계: {self.line(c)}"))

    def line(self, c):
        """실행 하나의 지금 단계를 한 줄로. 예: '붓기 · 6단계 붓기: 그 자리에서 ...'"""
        v = self._view(c, 0.0)
        head = v["label"] + (f" · {v['part']}" if v["part"] else "")
        if v["part"]:
            tail = (f"{v['step']}단계 " if v["step"] else "") + v["text"]
        elif v["num"] is not None:
            tail = f"{v['num']}" + (f"/{v['total']}" if v["total"] else "") + f"단계 {v['text']}"
        else:
            tail = v["text"]
        return f"{head} · {tail}".rstrip(" ·") if tail else head

    def take_events(self):
        out, self.events = self.events, []
        return out

    def on_message(self, text, now=None, wall=None):
        now = time.monotonic() if now is None else now
        wall = time.time() if wall is None else wall
        try:
            m = json.loads(text)
            rid, ev = m.get("run"), m.get("event")
        except (ValueError, AttributeError):
            return
        if not rid:
            return
        if ev == "end":
            if rid in self.runs:
                self._close(rid, m.get("result") or "완료", wall)
            return
        c = self.runs.get(rid)
        if not c:
            c = self.runs[rid] = {"id": rid, "name": m.get("name") or "", "phase": "", "sig": {}, "t0": now, "last": now, "phase_t0": now}
            if c["name"] != "key_move":
                self.events.append(("INFO", f"작업 시작: {korean(c['name'])}"))
        c["last"] = now
        new_phase = m.get("phase") or c["phase"] if ev == "alive" else (m.get("phase") or "")
        if new_phase != c["phase"]:
            c["phase_t0"] = now
        c["phase"] = new_phase
        if m.get("phase") or ev != "alive":      # 단계 없이 온 진행 신호면 앞 단계를 그대로 둔다
            c["sig"] = m
        if new_phase and new_phase != c.get("logged") and c["name"] != "key_move":
            c["logged"] = new_phase
            self.events.append(("INFO", f"진행: {self.line(c)}"))        # 단계가 바뀔 때마다 한 줄

    def snapshot(self, now=None, wall=None):
        """화면에 줄 값. {"cur": {...} 또는 None, "last": {...} 또는 None}"""
        now = time.monotonic() if now is None else now
        wall = time.time() if wall is None else wall
        for rid in [r["id"] for r in self.runs.values() if now - r["last"] > self.timeout_s]:
            self._close(rid, "끊김", wall)
        c = self.cur
        cur = None
        if c:
            cur = self._view(c, now)
        return {"cur": cur, "last": dict(self.last) if self.last else None}

    def _view(self, c, now):
        """실행 하나 -> 화면·로그용 값 {"label","phase","num","total","text","part","step","elapsed","phase_elapsed",...}"""
        num, total, text = split_phase(c["phase"])
        sp = split_signal({**c["sig"], "phase": c["phase"]})       # 로봇이 부분·단계를 실어 보냈으면 그것을, 없으면 단계 이름을 해석
        part = step = None
        if sp and sp[1] == 0 and sp[0] not in UNNUMBERED:
            sp = None
        if sp:                                       # 통합 실행이면 지금 어느 부분(붓기·뚜껑 닫기·섞기)인지, 부분 안에서 몇 번째 단계인지
            step, text, total = sp[1], sp[3], sp[2]
            num = PART_BASE[sp[0]] + sp[1]           # 부분마다 번호가 1부터 다시 시작하므로 부분 순서를 더해 이어 붙인다
            if is_full_process(c["name"]):
                part = PART_LABEL[sp[0]]
        return {"name": c["name"], "label": korean(c["name"]), "phase": c["phase"],
               "num": num, "total": total, "text": text, "part": part, "step": step, "elapsed": now - c["t0"],
               "phase_elapsed": now - c["phase_t0"]}
