"""로봇 프로그램이 끝없이 굳지 않고, 화면이 꺼져도 정지 명령까지 가는지 (12-17 웹 바닥 닦기가 굳은 일)"""
import inspect

import pytest

pytest.importorskip("rclpy")


@pytest.mark.parametrize("name", ["lid_open", "pour_move", "lid_close", "shake_move", "handover", "wipe_move"])
def test_every_robot_part_limits_how_long_it_waits(name):
    """통합 실행의 모든 부분은 로봇에게 처음 묻기 전에 link.guard 를 부름 (그 뒤 물음은 15 초까지만 기다림)"""
    import importlib
    src = inspect.getsource(importlib.import_module(f"labper.{name}").run)
    assert "link.guard(node, dr)" in src
    assert "dr.get_robot_state()" not in src or src.index("link.guard(node, dr)") < src.index("dr.get_robot_state()")


@pytest.mark.parametrize("brief", [None, "!!"])
def test_closed_screen_does_not_stop_the_program(brief, monkeypatch, tmp_path):
    import re
    from labper import run_log

    class Closed:
        def write(self, text):
            raise BrokenPipeError(32, "Broken pipe")
        flush = lambda self: self.write("")

    log = run_log.Log.__new__(run_log.Log)
    log.screen, log.file, log._buf, log.rec = Closed(), open(tmp_path / "x.log", "w"), "", None
    log.brief = re.compile(brief) if brief else None
    print("!! 중단", file=log, flush=True)            # 오류가 나면 안 됨
    assert "중단" in (tmp_path / "x.log").read_text()


def test_stop_while_waiting_shortens_later_waits(monkeypatch):
    """답이 막힌 채 중단하면, 정리하는 동안의 다음 물음은 AFTER_S 초만 기다림"""
    from labper import link

    class Never:
        done = lambda self: False

    now = [0.0]
    monkeypatch.setattr(link.time, "monotonic", lambda: now[0])
    calls = []

    def spin(node, future, executor, timeout):
        calls.append(1)
        now[0] += timeout
        if len(calls) == 6:
            raise KeyboardInterrupt
    monkeypatch.setattr(link.rclpy, "spin_until_future_complete", spin)
    r = link._Rclpy()
    with pytest.raises(KeyboardInterrupt):
        r.spin_until_future_complete(None, Never())
    t = now[0]
    with pytest.raises(link.LinkLost):
        r.spin_until_future_complete(None, Never())
    assert now[0] - t <= link.AFTER_S + 0.5


class Fut:
    def __init__(self):
        self.ok, self.val = False, None
    done = lambda self: self.ok
    exception = lambda self: None
    result = lambda self: self.val

    def set_result(self, v):
        self.ok, self.val = True, v


def ask(monkeypatch, name, answers_from):
    """answers_from 번째 물음부터 답하는 서비스"""
    from labper import link
    now, sent = [0.0], []
    monkeypatch.setattr(link.time, "monotonic", lambda: now[0])

    class Cli:
        srv_name = "/dsr01/dsr_controller2/x/" + name

        def call_async(self, request):
            f = Fut()
            sent.append(request)
            if len(sent) >= answers_from:
                f.set_result("답")
            return f
    monkeypatch.setattr(link.rclpy, "spin_until_future_complete", lambda n, f, e, t: now.__setitem__(0, now[0] + t))
    cli, r = Cli(), link._Rclpy()
    link.remember(cli)
    link.remember(cli)                                # 두 번 불러도 한 번만 감쌈
    f = cli.call_async("물음")
    return link, r, f, sent, now


def test_read_question_is_asked_again(monkeypatch):
    link, r, f, sent, now = ask(monkeypatch, "get_robot_state", 2)
    r.spin_until_future_complete(None, f)
    assert f.result() == "답" and sent == ["물음"] * 2 and now[0] <= 3.0


@pytest.mark.parametrize("name", ["move_line", "move_joint", "task_compliance_ctrl", "release_force", "set_robot_mode"])
def test_commands_are_never_sent_again(monkeypatch, name):
    link, r, f, sent, now = ask(monkeypatch, name, 2)
    with pytest.raises(link.LinkLost, match=name):
        r.spin_until_future_complete(None, f)
    assert len(sent) == 1


def test_start_checks_also_limit_how_long_they_wait():
    """12-17 18:42 실제: 통합 실행의 첫 검사가 guard 앞이라 160 초 멈춤"""
    import inspect

    from labper import cup_pour, full_process
    for f, first in ((cup_pour.check_start, "dr.get_robot_system()"), (full_process.refuse_if_holding, "dr.get_robot_system()")):
        src = inspect.getsource(f)
        assert src.index("link.guard(node, dr)") < src.index(first)


@pytest.mark.parametrize("state, name, domain, found", [
    ("T", "ros2_control_node", "60", True), ("S", "ros2_control_node", "60", False),
    ("T", "ros2_control_node", "99", False), ("T", "vim", "60", False)])
def test_frozen_driver_is_found(state, name, domain, found, monkeypatch, tmp_path):
    from labper import link
    monkeypatch.setenv("ROS_DOMAIN_ID", "60")
    d = tmp_path / "501"
    d.mkdir()
    (tmp_path / "self").mkdir()
    (tmp_path / "502").mkdir()                        # 그 사이 꺼진 것
    (d / "cmdline").write_bytes(f"/opt/x/{name}\0--ros-args\0".encode())
    (d / "stat").write_text(f"501 (ros2 (x) node) {state} 500 1 1")
    (d / "environ").write_bytes(f"A=1\0ROS_DOMAIN_ID={domain}\0".encode())
    assert link.frozen(str(tmp_path)) == ([501, 500] if found else [])
