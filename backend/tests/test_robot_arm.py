"""robot_common.Arm: 여러 단계가 같이 쓰는 정지와 힘 읽기"""
from types import SimpleNamespace as NS

import pytest

pytest.importorskip("rclpy")
pytest.importorskip("dsr_msgs2")
from labper import robot_common  # noqa: E402


class Cli:
    def __init__(self, name, log, there=True):
        self.srv_name, self.log, self.there = name, log, there

    def wait_for_service(self, timeout_sec):
        self.log.append(("있나", self.srv_name))
        return self.there

    def call_async(self, req):
        self.log.append(("정지", req.stop_mode))


SERVICES = ("task_compliance_ctrl", "set_desired_force", "release_force", "release_compliance_ctrl", "get_tool_force")


@pytest.fixture
def robot(monkeypatch):
    log, clock = [], [0.0]
    monkeypatch.setattr(robot_common.rclpy, "spin_until_future_complete", lambda *a, **k: log.append(("답 기다림", k["timeout_sec"])))
    monkeypatch.setattr(robot_common, "time", NS(monotonic=lambda: clock[0], sleep=lambda s: (log.append(("쉼", s)), clock.__setitem__(0, clock[0] + s))))
    dr = NS(DR_BASE=0, moving=2, get_tool_force=lambda ref: [1, 2, 3, 4, 5, 6], **{"_ros2_" + n: Cli(n, log) for n in SERVICES})

    def check_motion():
        dr.moving -= 1
        return 2 if dr.moving >= 0 else 0
    dr.check_motion = check_motion
    return NS(log=log, dr=dr, node=NS(create_client=lambda typ, name: Cli(name, log)))


def test_halt_sends_soft_stop_and_waits(robot):
    arm = robot_common.Arm(robot.node, robot.dr, poll=0.1)
    arm.ready()
    assert robot.log == [("있나", "dsr_controller2/motion/move_stop")]
    robot.log.clear()
    arm.halt()
    assert robot.log == [("정지", 2), ("답 기다림", 2.0), ("쉼", 0.1), ("쉼", 0.1)]


def test_halt_gives_up_when_robot_keeps_moving(robot):
    arm = robot_common.Arm(robot.node, robot.dr)
    arm.ready()
    robot.dr.moving = 10 ** 6
    with pytest.raises(RuntimeError, match="비상정지"):
        arm.halt()


def test_press_needs_every_force_service(robot):
    arm = robot_common.Arm(robot.node, robot.dr)
    arm.ready(press=True)
    assert [n for _, n in robot.log] == ["dsr_controller2/motion/move_stop", *SERVICES]
    robot.dr._ros2_release_force.there = False
    with pytest.raises(RuntimeError, match="서비스가 없음: release_force"):
        arm.ready(press=True)


def test_force_and_average(robot):
    arm = robot_common.Arm(robot.node, robot.dr)
    assert arm.force() == arm.rest_force() == [1.0, 2.0, 3.0, 4.0, 5.0, 6.0] and not robot.log      # 쉬지 않고 이어 읽음
    robot_common.Arm(robot.node, robot.dr, rest_gap=0.1).rest_force()
    assert robot.log == [("쉼", 0.1)] * 5
    robot.dr.get_tool_force = lambda ref: -1
    with pytest.raises(RuntimeError, match="힘 값"):
        arm.force()


def test_one_gripper_and_stop_for_all():
    from labper import cup_pour, lid_close, lid_open, pour_move, shake_move, slot_move
    for m in (lid_close, lid_open, pour_move, shake_move, slot_move):
        assert m.Gripper is robot_common.Gripper and m.stop_robot is robot_common.stop_robot
    assert cup_pour.stop_robot is robot_common.stop_robot


# ---- 예전에 각 파일에 있던 코드와 로봇에 보내는 순서가 같은지 ----
PRESS = [0.0, 0.0, -7.0, 0.0, 0.0, 0.0]


@pytest.fixture
def press(robot, monkeypatch):
    log, dr = robot.log, robot.dr
    dr.DR_FC_MOD_REL = 1
    dr.task_compliance_ctrl = lambda stiff, t: log.append(("순응", stiff, t)) or 0
    dr.set_desired_force = lambda f, d, t, mod: log.append(("누름", f, d, t, mod)) or 0
    dr.release_force = lambda t: log.append(("힘 끔", t)) or 0
    dr.release_compliance_ctrl = lambda: log.append(("순응 끔",)) or 0
    robot.stopped = False
    monkeypatch.setattr(robot_common.collision, "stopped", lambda d: robot.stopped)
    dr.moving = 0
    robot.arm = robot_common.Arm(robot.node, dr)
    robot.arm.ready()
    log.clear()
    return robot


OFF = [("정지", 2), ("답 기다림", 2.0), ("힘 끔", 0.3), ("쉼", 0.4), ("순응 끔",), ("쉼", 0.3)]


@pytest.mark.parametrize("settle,extra", [(0.0, []), (0.6, [("쉼", 0.6)])])
def test_soft_presses_and_always_turns_off(press, settle, extra):
    on = [("순응", "s", 0.5), ("쉼", 0.6), ("누름", PRESS, [0, 0, 1, 0, 0, 0], 0.5, 1), *extra]
    with pytest.raises(KeyboardInterrupt):
        with press.arm.soft("s", 7.0, settle=settle):
            press.log.append("일")
            raise KeyboardInterrupt
    assert press.log == [*on, "일", *OFF]


def test_soft_without_press_does_not_touch_force(press):
    with press.arm.soft("s"):
        pass
    assert not any(x[0] in ("누름", "힘 끔") for x in press.log) and ("순응 끔",) in press.log


def test_soft_sends_nothing_when_controller_stopped_the_robot(press):
    """충돌로 멈춘 상태에서 정지·힘 풀기를 보내면 컨트롤러가 막힌다 (12-18)"""
    with press.arm.soft("s", 7.0):
        press.log.clear()
        press.stopped = True
    assert press.log == []


def test_soft_reports_when_it_cannot_turn_off(press):
    press.dr.release_compliance_ctrl = lambda: -1
    with pytest.raises(RuntimeError, match="^못 끔$"):
        with press.arm.soft("s", fail="못 끔"):
            pass


@pytest.mark.parametrize("name", ["finish", "finish_lid"])
def test_finish(press, monkeypatch, name):
    motion = iter([0, 2, 0, 2, 0, 0, 0, 0, 0, 0])      # 늦게 출발하고, 중간에 잠깐 0 이 나옴
    press.dr.check_motion = lambda: next(motion)
    press.dr.get_robot_state = lambda: 1
    hit = [False]
    monkeypatch.setattr(robot_common.collision, "check", lambda node, dr, what: hit[0])
    assert getattr(press.arm, name)("이동") is True
    press.dr.check_motion = lambda: 0
    hit[0] = True
    assert getattr(press.arm, name)("이동") is False      # 복구했으니 다시 보낼 것
    hit[0] = False
    press.dr.get_robot_state = lambda: 3
    with pytest.raises(RuntimeError, match="이동 중 로봇이 멈춤"):
        getattr(press.arm, name)("이동")


def test_override_restores_after_error():
    """값 바꾸기는 with 안에서만. 오류가 나도 되돌리고, 없는 이름이면 아무것도 안 바꿈"""
    m = NS(A=1, B=[2])
    with pytest.raises(ValueError):
        with robot_common.override(m, A=5, B=[6]):
            assert (m.A, m.B) == (5, [6])
            raise ValueError
    assert (m.A, m.B) == (1, [2])
    with pytest.raises(AttributeError):
        with robot_common.override(m, A=5, TYPO=1):
            pass
    assert m.A == 1


def ready_robot(monkeypatch, log, tool=(0,), system=0):
    monkeypatch.setattr(robot_common, "time", NS(sleep=lambda s: None, monotonic=lambda: 0.0))
    tool = list(tool)
    monkeypatch.setattr(robot_common, "dsr_set_mode", lambda n, m: log.append(("모드", m)) or 0)
    monkeypatch.setattr(robot_common, "dsr_set_tool", lambda n, t: tool.pop(0) if len(tool) > 1 else tool[0])
    monkeypatch.setattr(robot_common, "dsr_set_tcp", lambda n, t: log.append(("TCP", t)) or 0)
    return NS(get_robot_state=lambda: 5, get_robot_system=lambda: system, _ros2_movej=Cli("movej", log),
              _ros2_config_create_tcp=Cli("c", log), _ros2_config_delete_tcp=Cli("d", log),
              del_tcp=lambda n: 0, add_tcp=lambda n, p: log.append(("등록", n)) or 0)


def test_set_tool_retries_then_stops(monkeypatch):
    log = []
    dr = ready_robot(monkeypatch, log, tool=(-1, 0))
    assert robot_common.set_tool_tcp(None, dr, True) == robot_common.settings.TCP      # 첫 번째만 실패 -> 다시 해서 됨
    assert [m for k, m in log if k == "모드"] == [0, 1, 0, 1]
    with pytest.raises(RuntimeError, match="툴 설정 실패"):
        robot_common.set_tool_tcp(None, ready_robot(monkeypatch, [], tool=(-1,)), True)
    log.clear()
    assert robot_common.set_tool_tcp(None, ready_robot(monkeypatch, log), False) == robot_common.settings.TCP_SIM
    assert ("등록", robot_common.settings.TCP_SIM) in log


def test_wait_ready_needs_standby(monkeypatch):
    dr = ready_robot(monkeypatch, [])
    with pytest.raises(RuntimeError, match="대기 상태가 아님"):
        robot_common.wait_ready(dr, ("movej",))
    dr.get_robot_state = lambda: 1
    assert robot_common.wait_ready(dr, ("movej",)) is True
    dr.get_robot_system = lambda: -1
    with pytest.raises(RuntimeError, match="확인하지 못함"):
        robot_common.wait_ready(dr, ("movej",))
