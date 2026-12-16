import sys, os
sys.path.insert(0, os.path.join(os.path.dirname(__file__), "..", "app"))
from weight import CupEstimator


def row(run, n, robot, scale=None):
    return {"실행ID": run, "단계": n, "로봇 누적(g)": robot, "저울 총(g)": scale}


def test_second_cup_adds_first_cup():
    e = CupEstimator()
    assert e.feed(row("r1", 1, 127.27))["weight_g"] == 207                   # A 컵 첫 붓기: 80 + 127
    r = e.feed(row("r1", 1, 59.37))                                            # B 컵 1단계 (단계 번호가 처음으로 돌아옴)
    assert r["weight_g"] == 267 and r["poured_g"] == 187                       # 80 + 127 + 59


def test_steps_in_one_cup_do_not_add():
    e = CupEstimator()
    e.feed(row("r1", 1, 40.0)); r = e.feed(row("r1", 2, 70.0))
    assert r["weight_g"] == 150                                                # 누적이라 더하지 않음


def test_new_run_resets_and_missing_robot_ignored():
    e = CupEstimator()
    e.feed(row("r1", 1, 100.0))
    assert e.feed(row("r1", 2, None)) is None
    assert e.feed(row("r2", 1, 30.0))["weight_g"] == 110


def test_scale_wins_when_present():
    e = CupEstimator()
    assert e.feed(row("r1", 1, 50.0, scale=150.0))["weight_g"] == 150
