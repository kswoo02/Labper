"""서버가 로봇 PC 의 신호에서 지금 도는 작업과 받는 병 무게를 아는지 (ROS 없이)."""
import os
import sys

sys.path.insert(0, os.path.join(os.path.dirname(__file__), "..", "app"))
from signals import RUN_TIMEOUT_S, Signals  # noqa: E402


def run(event, phase="", rid="r1", name="full_process", **x):
    return {"run": rid, "event": event, "name": name, "phase": phase, **x}


def test_external_follows_the_run_and_ends():
    s = Signals()
    assert s.external() is None
    s.on_run(run("start"), now=100.0)
    s.on_run(run("alive", "lid_1 열기"), now=130.0)
    d = s.external(now=132.0)
    assert (d["name"], d["label"], d["part"], d["step"], d["elapsed"]) == ("full_process", "전체 과정", "뚜껑 닫기", 1, 32.0)
    s.on_run(run("end", rid="other"), now=133.0)                 # 다른 실행의 끝은 상관없음
    assert s.external(now=133.0)
    s.on_run(run("end", result="완료"), now=134.0)
    assert s.external(now=134.0) is None


def test_lost_signal_and_ignored_programs():
    s = Signals()
    s.on_run(run("alive", "3 A 잡기"), now=100.0)                # start 를 놓쳐도 됨
    assert s.external(now=100.0 + RUN_TIMEOUT_S) and s.external(now=101.0 + RUN_TIMEOUT_S) is None
    s.on_run(run("alive", "9 붓기", rid="r2"), now=200.0)        # 새 실행이 오면 그것을 따름
    s.on_run(run("alive", rid="k", name="key_move"), now=201.0)  # 손으로 움직이는 것은 무시
    s.on_run({}, now=201.0)
    assert s.external(now=201.0)["step"] == 9


def test_cup_estimate_from_old_and_new_records():
    s = Signals()
    row = {"실행ID": "R", "단계": "1", "로봇 누적(g)": "20"}
    s.on_record({"kind": "row", "name": "full_runs", "row": {"로봇 누적(g)": "999"}})        # 다른 파일
    s.on_record({"kind": "step", "name": "cup_pour6", "row": row})
    assert s.cup_estimate() is None
    for i, kind in enumerate(("row", "csv")):                     # "csv" 와 .csv 는 옛 이름
        s.on_record({"kind": kind, "name": "cup_pour6" + ("" if kind == "row" else ".csv"), "row": dict(row, 실행ID=kind)}, now=float(i))
        assert s.cup_estimate()["weight_g"] == 100 and s.cup_estimate()["at"] == i
    s.on_record({"kind": "row", "name": "cup_bottle", "row": {"실행ID": "R", "단계": 2, "받는 병(g)": 226, "부은 양(g)": 146}})
    s.on_record({"kind": "row", "name": "cup_bottle", "row": {"실행ID": "R"}})                 # 칸이 없으면 값이 안 바뀜
    c = s.cup_estimate()
    assert (c["weight_g"], c["poured_g"], c["n"]) == (226, 146, 2)
