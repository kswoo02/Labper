"""명령을 치면 바로 시작: 세는 시간이 없고, 걸레질 계획은 저장한 것을 다시 쓰되 조건이 바뀌면 새로 계산한다."""
import pytest

full_process = pytest.importorskip("labper.full_process")
from labper import wipe_move  # noqa: E402


def test_no_countdown():
    assert full_process.NONSTOP_WAIT == 0


def test_plan_is_reused_until_something_changes(tmp_path, monkeypatch):
    made = []
    monkeypatch.setattr(wipe_move, "PLAN_FILE", str(tmp_path / "a" / "plan.pkl"))
    monkeypatch.setattr(wipe_move, "make_plan", lambda *a: made.append(a) or ([a], {"links": [], "back": []}))
    first = wipe_move.saved_plan(60, 45, 15, 20)
    assert wipe_move.saved_plan(60, 45, 15, 20) == first and len(made) == 1
    wipe_move.saved_plan(80, 45, 15, 20)
    assert len(made) == 2
    monkeypatch.setitem(wipe_move.BOTTLES, (2, 2), (418.0, -79.0))
    wipe_move.saved_plan(80, 45, 15, 20)
    assert len(made) == 3
    (tmp_path / "a" / "plan.pkl").write_bytes(b"broken")
    wipe_move.saved_plan(80, 45, 15, 20)
    assert len(made) == 4
