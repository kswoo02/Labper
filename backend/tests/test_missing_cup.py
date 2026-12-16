"""컵·통이 없어 기다릴 때 웹 알림 창에 보낼 값 (터미널에서 돌린 것, 웹에서 돌린 것)."""
import json
import os
import sys
import time
from types import SimpleNamespace

sys.path.insert(0, os.path.join(os.path.dirname(__file__), "..", "app"))
import robot  # noqa: E402
import server  # noqa: E402

WHAT = "통이 없음: C 자리 (격자 0,2, B 바로 옆)"


def say(d, run, phase, event="alive"):
    d._on_run(SimpleNamespace(data=json.dumps({"run": run, "event": event, "phase": phase})))


def test_missing_follows_the_run_signal():
    d = robot.DsrDriver.__new__(robot.DsrDriver)
    assert d.missing() == ""
    say(d, "r1", "check_0 " + WHAT)
    assert d.missing() == WHAT
    say(d, "r0", "", "end")                       # 다른 실행의 끝은 상관없음
    assert d.missing() == WHAT
    say(d, "r1", "check_1 없던 자리만 다시 확인")
    assert d.missing() == ""
    say(d, "r1", "check_0 " + WHAT)
    say(d, "r1", "check_0 " + WHAT, "end")        # Ctrl+C
    assert d.missing() == ""
    say(d, "r1", "check_0 " + WHAT)
    d._missing["at"] = time.time() - 60           # 신호가 끊김
    assert d.missing() == ""


def test_snapshot_tells_terminal_from_web():
    lab = server.Labper(lambda: None)
    st = {"id": "w", "state": "running", "waiting": True, "wait_what": WHAT}
    lab.driver = SimpleNamespace(missing=lambda: WHAT, runner_status=lambda: st)
    lab.state = "ready"
    assert lab._missing() == {"what": WHAT, "web": False}
    lab.state = "running"
    assert lab._missing() == {"what": WHAT, "web": True}
    st["wait_what"] = "충돌"                       # 충돌 복구 대기는 컵 알림이 아님
    assert lab._missing() is None
    st["waiting"] = False
    assert lab._missing() is None
