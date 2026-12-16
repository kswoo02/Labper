"""RG2 그리퍼 폭을 ROS 토픽(/dsr01/gripper_joint_states)의 손가락 관절 각도에서 구한다. ROS·Qt 를 모른다.

식은 OnRobot 드라이버(ws_dsr/src/onrobot-ros2 의 _baseOnRobotRG.py jointValueToWidth, RG2 상수)와 같다.
드라이버는 Compute Box 가 알려 준 폭을 같은 식의 역으로 각도로 바꿔 내므로 여기서는 그 반대로 계산한다.
토픽에는 '잡음' 상태가 없다 (각도와, 동작 중일 때만 0 이 아닌 effort 뿐).
"""
import math

L1, L3, THETA1, THETA3, DY = 0.108505, 0.055, 1.41371, 0.76794, -0.0144      # RG2


def width_mm(angle):
    """손가락 관절 각도 [rad] -> 손가락 사이 폭 [mm]"""
    return (math.cos(angle + THETA3) * L3 + DY + L1 * math.cos(THETA1)) * 2 * 1000.0


def reading(names, positions, efforts):
    """gripper_joint_states 한 개 -> {ok, width, busy, gripped, error}. 손가락 관절이 없으면 ok False."""
    try:
        i = next(k for k, n in enumerate(names) if n.endswith("finger_joint") and "knuckle" not in n and "inner" not in n)
        return {"ok": True, "width": width_mm(positions[i]),
                "busy": bool(efforts) and abs(efforts[i]) > 0.0, "gripped": None, "error": None}
    except (StopIteration, IndexError):
        return {"ok": False, "width": None, "busy": False, "gripped": None, "error": "손가락 관절이 토픽에 없음"}
