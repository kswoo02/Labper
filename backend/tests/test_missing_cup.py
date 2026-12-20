"""컵·통이 없어 기다릴 때 웹 알림 창에 보낼 값 (터미널에서 돌린 것, 웹에서 돌린 것)."""
import os
import sys
from types import SimpleNamespace

sys.path.insert(0, os.path.join(os.path.dirname(__file__), "..", "app"))
import server  # noqa: E402
from signals import Signals  # noqa: E402

WHAT = "통이 없음: C 자리 (격자 0,2, B 바로 옆)"


def say(sig, run, phase, event="alive", now=100.0):
    sig.on_run({"run": run, "name": "full_process", "event": event, "phase": phase}, now=now)


def test_missing_follows_the_run_signal():
    sig = Signals()
    assert sig.missing(100) == ""
    say(sig, "r1", "check_0 " + WHAT)
    assert sig.missing(101) == WHAT
    say(sig, "r0", "", "end")                       # 다른 실행의 끝은 상관없음
    assert sig.missing(101) == WHAT
    say(sig, "r1", "check_1 없던 자리만 다시 확인")
    assert sig.missing(101) == ""
    say(sig, "r1", "check_0 " + WHAT)
    say(sig, "r1", "check_0 " + WHAT, "end")        # Ctrl+C
    assert sig.missing(101) == ""
    say(sig, "r1", "check_0 " + WHAT)
    assert sig.missing(160) == ""                   # 신호가 끊김


def test_snapshot_tells_terminal_from_web():
    lab = server.Labper(lambda: None)
    st = {"id": "w", "state": "running", "waiting": True, "wait_what": WHAT}
    lab.driver = SimpleNamespace(runner_status=lambda: st)
    lab.signals.missing = lambda: WHAT
    lab.state = "ready"
    assert lab._missing() == {"what": WHAT, "web": False}
    lab.state = "running"
    assert lab._missing() == {"what": WHAT, "web": True}
    st["wait_what"] = "충돌"                       # 충돌 복구 대기는 컵 알림이 아님
    assert lab._missing() is None
    st["waiting"] = False
    assert lab._missing() is None
