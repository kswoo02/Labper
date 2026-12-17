"""RG2 그리퍼 폭을 /dsr01/gripper_joint_states 의 손가락 관절 각도에서 구한다 (ROS 를 모른다).
식은 hmi/gripper_topic.py 와 같다 (OnRobot 드라이버 jointValueToWidth 의 RG2 상수). 웹 3D 가 이 폭으로 손가락을 움직인다."""
import math

L1, L3, THETA1, THETA3, DY = 0.108505, 0.055, 1.41371, 0.76794, -0.0144      # RG2
MAX_MM = 125.0                                                                # 이보다 넓으면 잘못 읽은 값


def width_mm(angle):
    """손가락 관절 각도 [rad] -> 손가락 사이 폭 [mm]"""
    return (math.cos(angle + THETA3) * L3 + DY + L1 * math.cos(THETA1)) * 2 * 1000.0


def width_of(names, positions):
    """gripper_joint_states 한 개 -> 폭 [mm]. 손가락 관절이 없거나 값이 이상하면 None."""
    try:
        i = next(k for k, n in enumerate(names) if n.endswith("finger_joint") and "knuckle" not in n and "inner" not in n)
        w = width_mm(float(positions[i]))
    except (StopIteration, IndexError, TypeError, ValueError):
        return None
    return round(w, 1) if 0.0 <= w <= MAX_MM else None
