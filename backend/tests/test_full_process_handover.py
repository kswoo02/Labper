"""full_process 건네기: 섞은 통을 든 채 사람에게 건네고 걸레질. 저절로 놓지 않아야 한다."""
import pytest

full_process = pytest.importorskip("labper.full_process")
from labper import handover  # noqa: E402


def test_order_hands_over_between_shake_and_wipe():
    assert full_process.ORDER == ["open", "pour", "lid", "shake", "hand", "wipe"]


@pytest.mark.parametrize("goals, load, grams", [({"A": 50.0, "C": 50.0}, None, 180), ({}, None, 300), ({"A": 50.0}, "350", 350)])
def test_release_needs_a_firm_lift(goals, load, grams):
    P = full_process.hand_options(goals, load)
    n = P["load_g"] / 1000 * handover.G
    assert P["load_g"] == grams and P["drop"] * n >= 3.0 - 1e-9 and P["hold"] >= 0.6


def test_bad_load_is_refused():
    with pytest.raises(ValueError):
        full_process.hand_options({}, "5")


def test_small_drift_and_taps_do_not_release_but_a_lift_does():
    P = full_process.hand_options({"A": 50.0, "C": 50.0})
    n = P["load_g"] / 1000 * handover.G
    def ends(force):
        j = handover.ReleaseJudge(0.0, n, P["drop"], P["hold"], 1e9)
        return next((i / 10 for i in range(100) if j.update(i / 10, force(i / 10)) == "release"), None)
    assert ends(lambda t: 2.5) is None                              # 기준이 2.5 N 밀려도 안 놓음
    assert ends(lambda t: 8.0 if t % 2 < 0.4 else 0.0) is None      # 툭툭 침
    assert ends(lambda t: 4.0 if t >= 1 else 0.0) == pytest.approx(1.6, abs=0.11)


def test_base_waits_until_the_force_settles():
    seq = iter([8.3, 10.0, 11.4, 12.0, 12.1])
    assert handover.steady_base(lambda: [next(seq)] * 10) == pytest.approx(12.05)
    up = iter(range(100))
    assert handover.steady_base(lambda: [float(next(up))] * 10) is None


def test_hands_out_to_the_side_toward_the_person():
    """옆(-Y, 3번 열 바깥)에 선 사람 쪽으로 뻗고, 그리퍼도 그쪽을 본다."""
    from labper.pour_move import rot_zyz
    from labper.shake_move import BODY_X
    P, _ = handover.options([])
    assert handover.DESK_Y < P["y"] < -200 and P["z"] >= 350          # 12-17: 사람 쪽이되 책상 밖으로는 안 나감 (-550 -> -255)
    toward = [row[2] for row in rot_zyz(BODY_X[3] + P["yaw"], *BODY_X[4:])]
    assert toward[1] < -0.7 and abs(toward[2]) < 0.1
    for bad in ("y=-900", "x=700", "z=100"):
        with pytest.raises(ValueError):
            handover.options([bad])


def test_full_run_leaves_the_empty_bottle_on_the_table():
    """12-17 사용자: 전체 실행(full_process·full_fast·웹)도 빈 통을 받아 책상에 두고 끝"""
    assert full_process.hand_options({"A": 50.0})["put"] == "table"
