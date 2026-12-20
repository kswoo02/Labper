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
