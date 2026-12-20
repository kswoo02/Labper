"""link.guard: 다른 로봇 연결이 있는지 보는 시간. job_worker.plan_ahead: 닦는 길 미리 계산"""
from types import SimpleNamespace as NS

import pytest

pytest.importorskip("rclpy")
from labper import job_worker, link  # noqa: E402


def waited(monkeypatch, age=None, counts=(1,), there=(True,)):
    """guard 가 기다린 시간(초). age: 노드가 켜진 지 몇 초"""
    now, counts, there = [100.0], list(counts), list(there)
    monkeypatch.setattr(link, "time", NS(monotonic=lambda: now[0]))
    monkeypatch.setattr(link, "_checked", False)
    monkeypatch.setattr(link, "frozen", lambda: [])
    monkeypatch.setattr(link, "connections", lambda n, s: counts.pop(0) if len(counts) > 1 else counts[0])
    monkeypatch.setattr(link.rclpy, "spin_once", lambda n, timeout_sec: now.__setitem__(0, now[0] + timeout_sec))

    def wait(timeout_sec):
        ok = there.pop(0) if len(there) > 1 else there[0]
        now[0] += 0 if ok else timeout_sec
        return ok
    dr = NS(rclpy=None, _ros2_get_robot_state=NS(wait_for_service=wait, srv_name="s"), get_robot_state=lambda: 1)
    node = NS() if age is None else NS(labper_since=100.0 - age)
    link.guard(node, dr)
    return now[0] - 100.0


def test_new_node_still_waits(monkeypatch):
    assert waited(monkeypatch) >= link.SETTLE_S                     # 터미널에서 바로 켠 프로그램
    assert waited(monkeypatch, age=0.5) >= link.SETTLE_S            # 방금 켠 실행기


def test_resident_node_does_not_wait(monkeypatch):
    assert waited(monkeypatch, age=60) < 0.5


def test_resident_node_waits_when_unsure(monkeypatch):
    assert waited(monkeypatch, age=60, there=(False, True)) >= 1.0 + link.SETTLE_S     # 로봇 연결이 방금 켜짐
    assert waited(monkeypatch, age=60, counts=(2, 2, 1)) >= link.SETTLE_S              # 둘이 보였음
    with pytest.raises(link.LinkLost, match="2 개 켜져"):
        waited(monkeypatch, age=60, counts=(2,))


def test_plan_is_ready_before_the_first_wipe(monkeypatch, tmp_path):
    """미리 계산한 것을 full_process 의 닦기가 그대로 씀 (옵션이 달라져 다시 계산하면 안 됨)"""
    pytest.importorskip("numpy")
    from labper import full_process, wipe_move
    monkeypatch.setenv("HOME", str(tmp_path))
    assert job_worker.plan_ahead().wait(timeout=60) == 0
    monkeypatch.setattr(wipe_move, "PLAN_FILE", str(tmp_path / ".cache/labper/wipe_plan.pkl"))
    monkeypatch.setattr(wipe_move, "make_plan", lambda *a: pytest.fail("다시 계산함"))
    assert wipe_move.plan(wipe_move.parse_opts({"vel": f"{full_process.RUB:g}"}))
