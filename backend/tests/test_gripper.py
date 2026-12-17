"""웹 3D 손가락: gripper_joint_states 각도 -> 폭 [mm], 서버 snapshot 의 gripper."""
import os
import sys

sys.path.insert(0, os.path.join(os.path.dirname(__file__), "..", "app"))
sys.path.insert(0, os.path.join(os.path.dirname(__file__), "..", "..", "hmi"))
import gripper  # noqa: E402
import gripper_topic  # noqa: E402  (HMI 와 같은 식인지 맞춰 본다)
import server  # noqa: E402

NAMES = ["rg2_finger_joint", "rg2_left_inner_knuckle_joint", "rg2_left_inner_finger_joint", "rg2_right_outer_knuckle_joint"]


def test_width_formula_matches_the_hmi():
    for a in (-0.5, -0.2, 0.0, 0.3, 0.6, 0.78):
        assert gripper.width_mm(a) == gripper_topic.width_mm(a)


def test_real_open_reading_is_the_rg2_max_width():
    w = gripper.width_of(NAMES, [-0.4793387958496728, 0.4793, -0.4793, 0.4793])
    assert 109 < w < 112                              # 실제 로봇에서 읽은 열린 값 (RG2 최대 폭 110 mm)


def test_only_the_finger_joint_is_used_not_knuckles():
    assert gripper.width_of(["rg2_left_inner_knuckle_joint"], [0.1]) is None
    assert gripper.width_of(NAMES, [0.3, 9, 9, 9]) == round(gripper.width_mm(0.3), 1)


def test_bad_readings_give_none():
    assert gripper.width_of([], []) is None
    assert gripper.width_of(NAMES, []) is None
    assert gripper.width_of(NAMES, [float("nan")]) is None
    assert gripper.width_of(NAMES, [3.0]) is None          # 폭이 음수가 되는 이상한 각도


class Drv:
    name = "가짜"
    mm = 41.5

    def joints(self): return None
    def runner_status(self): return {"state": "idle"}
    def gripper(self): return self.mm


def test_snapshot_carries_the_gripper_width_or_none(monkeypatch):
    monkeypatch.setattr(server, "read_status", lambda: None)
    l = server.Labper(lambda: None)
    l.driver, l.state = Drv(), "ready"
    assert l.snapshot()["gripper"] == 41.5
    l.driver.mm = None
    assert l.snapshot()["gripper"] is None
    del Drv.gripper                                          # 옛 드라이버(토픽 없음)
    try:
        assert l.snapshot()["gripper"] is None
    finally:
        Drv.gripper = lambda self: self.mm


def test_driver_answers_before_it_is_connected():
    """연결 중에 화면이 snapshot 을 만들어도(gripper·joints 를 물어도) 오류가 나지 않는다 (12-17 실제로 스레드가 죽었음)."""
    import robot
    d = robot.DsrDriver()
    assert d.gripper() is None and d.joints() is None


def test_screen_update_thread_survives_an_error(monkeypatch, capsys):
    import threading
    import time as _t
    l = server.Labper(lambda: None)
    calls = {"n": 0}

    def boom():
        calls["n"] += 1
        if calls["n"] == 1:
            raise RuntimeError("일부러")
    l.follow_run = boom
    monkeypatch.setattr(_t, "sleep", lambda s: None)
    t = threading.Thread(target=l.stream_joints, daemon=True); t.start()
    deadline = _t.monotonic() + 2
    while calls["n"] < 3 and _t.monotonic() < deadline:
        _real = _t.monotonic()
    assert calls["n"] >= 3                                   # 오류 뒤에도 계속 돎
    assert "화면 갱신 중 오류" in capsys.readouterr().out
