import math
from gripper_topic import reading, width_mm


def test_width_matches_driver_formula_at_open_and_closed():
    assert abs(width_mm(0.0) - 84.277) < 0.01                       # 각도 0
    open_angle = math.acos((0.110 / 2 - (-0.0144) - 0.108505 * math.cos(1.41371)) / 0.055) - 0.76794
    assert abs(width_mm(open_angle) - 110.0) < 0.01                 # RG2 최대 폭 110 mm


def test_reading_picks_finger_joint_and_busy_from_effort():
    names = ["rg2_finger_joint", "rg2_left_inner_knuckle_joint", "rg2_left_inner_finger_joint"]
    r = reading(names, [0.236, 0.2, 0.1], [0.0, 0.0, 0.0])
    assert r["ok"] and abs(r["width"] - 64.2) < 0.1 and not r["busy"] and r["gripped"] is None
    assert reading(names, [0.236, 0.2, 0.1], [20.0, 20.0, 20.0])["busy"]
    assert not reading(["x"], [0.0], [])["ok"]
