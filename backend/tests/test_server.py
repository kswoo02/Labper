"""서버 상태 흐름: 시작 -> 실행 노드에 명령 -> 진행 -> 끝. 로봇·ROS 없이 가짜 드라이버로."""
import os
import sys

import pytest

sys.path.insert(0, os.path.join(os.path.dirname(__file__), "..", "app"))
import server  # noqa: E402


class Fake:
    name = "가짜"

    def __init__(self):
        self.sent, self.runner, self.stopped = [], {"state": "idle"}, 0

    def joints(self):
        return None

    def start_process(self, rid, parts, goals):
        self.sent.append((rid, parts, dict(goals)))

    def runner_status(self):
        return self.runner

    def stop(self):
        self.stopped += 1


@pytest.fixture
def app(monkeypatch):
    monkeypatch.setattr(server, "read_status", lambda: None)
    l = server.Labper(lambda: None)
    l.driver, l.state = Fake(), "ready"
    return l


def report(app, state, result="", phase="", message="", rid=None):
    app.driver.runner = {"state": state, "id": rid or app.run_id, "result": result, "phase": phase, "message": message}
    app.follow_run()


def test_start_sends_parts_and_follows_progress(app):
    app.handle({"type": "start"})
    assert app.state == "running"
    assert app.driver.sent == [(app.run_id, ["open", "pour", "lid", "shake"], {"a": 120, "b": 120})]
    report(app, "running", phase="check_2 A 위로")
    assert (app.current, app.done) == (0, 0)
    report(app, "running", phase="open 뚜껑 열고 내려놓기")
    assert (app.current, app.done) == (1, 1)
    report(app, "running", phase="9 붓기 위치로")
    assert (app.current, app.done) == (2, 2)
    report(app, "running", phase="lid_3 이동")
    assert (app.current, app.done) == (3, 3)
    report(app, "running", phase="shake_2 흔들기")
    assert (app.current, app.done) == (4, 4)
    report(app, "idle", result="완료")
    assert (app.state, app.current, app.done) == ("ready", -1, 5)


def test_goals_are_set_from_screen_and_bad_values_ignored(app):
    app.handle({"type": "set", "goals": {"a": 90}})
    assert app.goals == {"a": 90.0, "b": 120}
    app.handle({"type": "set", "goals": {"b": 999}})
    app.handle({"type": "set", "goals": {"b": "abc"}})
    assert app.goals == {"a": 90.0, "b": 120}
    app.handle({"type": "start"})
    assert app.driver.sent[-1][2] == {"a": 90.0, "b": 120}
    app.handle({"type": "set", "goals": {"a": 50}})         # 동작 중에는 바꾸지 않음
    assert app.goals["a"] == 90.0


def test_start_needs_the_runner(app):
    app.driver.runner = None
    app.handle({"type": "start"})
    assert app.state == "ready" and app.driver.sent == []
    assert app.snapshot()["runner"] is False


def test_failure_and_refusal_show_the_reason(app):
    for result in ("오류", "거부", "중단"):
        app.state = "ready"
        app.handle({"type": "start"})
        report(app, "idle", result=result, message="이유")
        assert app.state == "error" and "이유" in app.message


def test_estop_stops_and_stays_locked(app):
    app.handle({"type": "start"})
    app.handle({"type": "estop"})
    assert app.driver.stopped == 1
    report(app, "idle", result="중단")
    assert app.state == "estop"


def test_reset_waits_until_the_run_has_ended(app):
    app.handle({"type": "start"})
    app.handle({"type": "estop"})
    report(app, "running")
    app.handle({"type": "reset"})
    assert app.state == "estop"                       # 아직 도는 중이면 풀지 않는다
    report(app, "idle", result="중단")
    app.handle({"type": "reset"})
    assert app.state == "ready"


def test_silent_runner_is_reported_and_stop_sent(app, monkeypatch):
    app.handle({"type": "start"})
    app.started_at -= server.ACK_TIMEOUT_S + 1        # 시작 명령에 답이 없음
    app.follow_run()
    assert app.state == "error" and app.driver.stopped == 1
    app.state = "ready"
    app.handle({"type": "start"})
    report(app, "running")
    app.driver.runner = None                          # 도중에 신호가 끊김
    app.follow_run()
    assert app.state == "error" and "멈췄는지" in app.message
