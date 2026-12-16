import os
import sys

sys.path.insert(0, os.path.join(os.path.dirname(__file__), "..", "..", "labper", "src", "labper"))
from labper.record_pub import record_name  # noqa: E402


def test_record_name_has_no_extension():
    assert record_name("cup_pour6.csv") == "cup_pour6"
    assert record_name("cup_pour6") == "cup_pour6"
    assert record_name("/a/b/check_steps.csv") == "check_steps"
    assert record_name("") == "" and record_name(None) == ""


def test_listener_accepts_new_and_old_kind(monkeypatch):
    sys.path.insert(0, os.path.join(os.path.dirname(__file__), "..", "app"))
    import record_listener
    seen = []
    monkeypatch.setattr(record_listener.weight, "write_cup_estimate", lambda est: seen.append(est))
    row = {"실행ID": "r9", "단계": 1, "로봇 누적(g)": 20.0}
    for kind in ("row", "csv"):
        record_listener.RecordListener.handle({"kind": kind, "name": "cup_pour6", "row": row})
    record_listener.RecordListener.handle({"kind": "step", "name": "cup_pour6", "row": row})
    assert len(seen) == 2
