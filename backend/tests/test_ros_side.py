"""실행 신호·기록을 진짜 ROS 로 보내고 받아 봄. 이 PC 안에서만 (로봇 쪽 네트워크로 안 나가게)"""
import os
import sys
import time

import pytest

pytest.importorskip("rclpy")
pytest.importorskip("sensor_msgs")
sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "app"))
import signals  # noqa: E402
from record_listener import RecordListener  # noqa: E402
from run_listener import RunListener, RunRecorder  # noqa: E402
from labper import pg_sink, record_pub, run_log, run_signal  # noqa: E402


@pytest.fixture(autouse=True)
def only_this_pc(monkeypatch):
    for k, v in (("ROS_DOMAIN_ID", "91"), ("ROS_AUTOMATIC_DISCOVERY_RANGE", "LOCALHOST"), ("LABPER_RECORD", "1"), ("RD2_RECORD_SERVICES", "0")):
        monkeypatch.setenv(k, v)
    for k in ("ROS_DISCOVERY_SERVER", "ROS_SUPER_CLIENT"):
        monkeypatch.delenv(k, raising=False)


def until(ok, s=10.0):
    end = time.time() + s
    while not ok() and time.time() < end:
        time.sleep(0.05)
    return ok()


def test_signals_and_records_arrive(monkeypatch, tmp_path):
    from labper.record_pub import record_name
    got, rows = [], []
    web = signals.Signals()
    real = web.on_run
    web.on_run = lambda m: (got.append(m), real(m))
    cup = web.on_record
    web.on_record = lambda m: (rows.append(m), cup(m))
    web.listen()
    rec = RunRecorder(str(tmp_path / "runs"))
    runs = RunListener(rec)
    runs.start()
    monkeypatch.setattr(pg_sink, "enabled", lambda: True)
    saved = []
    monkeypatch.setattr(pg_sink, "send_record", lambda r: saved.append(r) or True)
    records = RecordListener()
    records.start()
    try:
        sig = run_signal.RunSignal("full_process").start()
        run_signal.phase("pour [3/20] A 잡기", 20)
        assert until(lambda: any("잡기" in m["phase"] for m in got)) and until(lambda: rec.status()["recording"])
        assert web.external()["name"] == "full_process"
        sig.stop("완료")
        assert until(lambda: got[-1]["event"] == "end") and got[-1]["result"] == "완료" and web.external() is None
        assert until(lambda: not rec.status()["recording"])
        assert record_pub.publish("row", {"g": 78}, "cup_pour6.csv")
        assert until(lambda: saved) and until(lambda: rows)
        assert saved[0]["name"] == record_name("cup_pour6.csv") and saved[0]["row"] == {"g": 78}
        # 따로 돌린 프로그램(Log 의 JointRecorder)도 같은 모양의 신호를 냄
        one = run_log.JointRecorder(str(tmp_path / "j.jsonl"), "r2", "handover")
        one.start()
        one.phase = "handover 통을 잡고 위로 들어 올리세요"
        assert until(lambda: any(m["run"] == "r2" and m["event"] == "alive" and m["phase"] for m in got))
        one.stop("중단")
        assert until(lambda: got[-1]["run"] == "r2" and got[-1]["event"] == "end") and not (one.error or sig.error)
        a = next(m for m in got if m["run"] == "r2" and m["event"] == "alive" and m["phase"])
        assert a == run_signal.body("r2", "alive", "handover", a["phase"])
    finally:
        runs.stop()
        records.stop()
    assert not records.error and not rec.error.startswith("수신 중단")
