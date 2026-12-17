"""/rt_topic 값: TCP 힘은 토픽이 오면 서비스로 묻지 않고, 모터 토크는 오래되면 비운다 (ROS 노드 없이 콜백만)."""
import os
import sys
import time
from types import SimpleNamespace

os.environ.setdefault("QT_QPA_PLATFORM", "offscreen")
sys.path.insert(0, os.path.dirname(__file__))
import ros_worker  # noqa: E402


def msg(*v):
    return SimpleNamespace(data=list(v))


def test_force_topic_sets_force_and_bad_values_are_dropped():
    w = ros_worker.RosWorker()
    w._on_rt_force(msg(1, 2, 3, 4, 5, 6))
    assert w._force == [1.0, 2.0, 3.0] and time.monotonic() - w._rt_force_stamp < 1
    w._on_rt_force(msg(float("nan"), 0, 0, 0, 0, 0))          # 숫자가 아닌 값은 버림
    w._on_rt_force(msg(1, 2))                                  # 6개가 아니면 버림
    assert w._force == [1.0, 2.0, 3.0]


def test_motor_torque_is_kept_and_stale_stamp_is_old():
    w = ros_worker.RosWorker()
    assert w._motor_torque is None
    w._on_rt_motor(msg(0, -27, -27, 4, 0, 0))
    assert w._motor_torque == [0.0, -27.0, -27.0, 4.0, 0.0, 0.0]
    assert w._rt_force_stamp == 0.0                            # 토픽이 안 온 힘은 서비스로 묻는 쪽(오래된 것으로 봄)
    assert time.monotonic() - w._rt_force_stamp > ros_worker.RT_STALE_S
