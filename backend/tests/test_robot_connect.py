"""웹 서버가 로봇에 붙을 때: 답이 사라져도 굳지 않고, 도는 작업의 모드를 건드리지 않는다 (12-19)"""
from types import SimpleNamespace as NS

import pytest

pytest.importorskip("rclpy")
import robot  # noqa: E402


class Client:
    def __init__(self, log, name, reply, lost=0):
        self.log, self.name, self.reply, self.lost = log, name, reply, lost
        self.srv_type = NS(Request=lambda **f: f)

    def call_async(self, req):
        self.log.append((self.name, *req.values()))
        self.lost -= 1
        return NS(done=lambda ok=self.lost < 0: ok, result=lambda: self.reply)

    def remove_pending_request(self, f):
        pass


def prepare(monkeypatch, tool="Tool Weight", tcp="GripperDA_v1", state=1, lost=None, tool_ok=True):
    monkeypatch.setattr("rclpy.spin_until_future_complete", lambda *a, **k: None)
    log, lost = [], lost or {}
    ok = NS(success=True)
    c = lambda name, reply: Client(log, name, reply, lost.get(name, 0))
    dsr = NS(_ros2_get_robot_state=c("state", NS(robot_state=state)), _ros2_get_current_tool=c("tool?", NS(info=tool)),
             _ros2_get_current_tcp=c("tcp?", NS(info=tcp)), _ros2_set_robot_mode=c("mode", ok),
             _ros2_set_current_tool=c("tool", NS(success=tool_ok)), _ros2_set_current_tcp=c("tcp", ok))
    d, error = robot.DsrDriver(), None
    try:
        d._prepare(dsr, None)
    except robot.RobotError as e:
        error = str(e)
    return log, error


def test_mode_is_left_alone_when_the_tool_is_already_set(monkeypatch):
    log, error = prepare(monkeypatch)
    assert error is None and [x[0] for x in log] == ["state", "tool?", "tcp?"]


def test_empty_tool_is_set_and_ends_in_auto(monkeypatch):
    log, error = prepare(monkeypatch, tool="", tcp="")
    assert error is None and log[3:] == [("mode", 0), ("tool", "Tool Weight"), ("tcp", "GripperDA_v1"), ("mode", 1)]


def test_lost_answer_is_asked_again(monkeypatch):
    log, error = prepare(monkeypatch, tool="", lost={"tool": 2})
    assert error is None and log.count(("tool", "Tool Weight")) == 3 and log[-1] == ("mode", 1)


@pytest.mark.parametrize("bad", [{"lost": {"tool": 9}}, {"tool_ok": False}])
def test_failure_still_goes_back_to_auto(monkeypatch, bad):
    log, error = prepare(monkeypatch, tool="", **bad)
    assert error and log[-1] == ("mode", 1)


def test_moving_robot_is_not_switched_to_manual(monkeypatch):
    log, error = prepare(monkeypatch, tool="", state=2)
    assert error and not any(x[0] == "mode" for x in log)


def ask_state(monkeypatch, lost=0, ready=True):
    waits = []
    monkeypatch.setattr("rclpy.spin_until_future_complete", lambda *a, **k: waits.append(k["timeout_sec"]))
    cli = Client([], "state", NS(robot_state=1, success=True), lost)
    cli.service_is_ready = lambda: ready
    d = robot.DsrDriver()
    d._dsr, d._connected = NS(_ros2_get_robot_state=cli), True
    return d.robot_state(), waits


def test_state_question_never_waits_forever(monkeypatch):
    """묻는 중에 로봇 연결이 꺼져도 돌아와야 비상정지 해제를 보낼 수 있다 (12-20)"""
    assert ask_state(monkeypatch) == (1, [3.0])
    assert ask_state(monkeypatch, lost=1) == (1, [3.0, 3.0])        # 답 하나가 사라진 것으로는 끊긴 것으로 보지 않음
    assert ask_state(monkeypatch, lost=9) == (None, [3.0, 3.0])
    assert ask_state(monkeypatch, ready=False) == (None, [])        # 연결이 꺼져 있으면 바로
