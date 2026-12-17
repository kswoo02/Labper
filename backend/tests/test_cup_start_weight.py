"""컵 무게(컵 포함)로 쓰는 값: 든 직후 로봇이 잰 값, 말이 안 되면 None (안 부음). 로봇 없이."""
import os
import sys

import pytest

sys.path.insert(0, os.path.join(os.path.dirname(__file__), "..", "..", "labper", "src", "labper"))
cup_pour = pytest.importorskip("labper.cup_pour")


def test_measured_value_is_used_when_sane():
    w, src = cup_pour.start_weight(170.0, 50)             # 50 g 쏟으려면 컵 포함 78 g 이상
    assert w == 170.0 and "로봇" in src


def test_no_default_when_not_measured_or_insane():
    assert cup_pour.start_weight(None, 50)[0] is None
    assert cup_pour.start_weight(60.0, 50)[0] == 60.0          # 12-17: 모자란지는 손목 J4 로 (cup_low), 여기선 컵이 있는지만
    assert cup_pour.start_weight(30.0, 50)[0] is None          # 컵(18 g)뿐 거의 빈 컵
    assert cup_pour.start_weight(900.0, 50)[0] is None         # 너무 무겁게 잰 값
    assert "못 잼" in cup_pour.start_weight(None, 50)[1]


def run_cups(monkeypatch, weights, scale=None, grip=None):
    """run_full 을 로봇 없이: 든 무게(weights)만 흉내. -> (부은 컵 [(자리, 자갈 g)], 오류 글)"""
    from types import SimpleNamespace
    poured, log = [], SimpleNamespace(cur={}, robot_fixed={}, grip=grip or {}, id="x")

    def fake_run(node, auto, log, bottles, tilt_probe, **kw):
        for b in bottles:
            log.cur["bottle"] = b
            if weights.get(b) is not None:
                log.robot_fixed[b] = weights[b]
            tilt_probe()

    def fake_probe(node, log, goal, st, *a, **kw):
        def go(**kw):
            poured.append((st["site"], st["cup"]))
            st["est"] = goal
        return go
    monkeypatch.setattr(cup_pour.pour_move, "run", fake_run)
    monkeypatch.setattr(cup_pour, "make_probe", fake_probe)
    try:
        cup_pour.run_full(None, True, log, {"A": 50.0, "C": 50.0}, scale=scale)
        return poured, ""
    except RuntimeError as e:
        return poured, str(e)


def test_unknown_weight_stops_instead_of_guessing(monkeypatch):
    """저울 시험 (scale): 들자마자 잰 값으로 시작"""
    S = {"A": None, "C": None}
    assert run_cups(monkeypatch, {"A": 190.0, "C": 207.0}, S) == ([("A", 172.0), ("C", 189.0)], "")
    poured, err = run_cups(monkeypatch, {"A": 190.0, "C": 29.0}, S)
    assert poured == [("A", 172.0)] and "C: 컵 무게를 모름" in err
    poured, err = run_cups(monkeypatch, {"C": 207.0}, S)              # 앞 컵을 못 재면 뒤 컵도 안 부음
    assert poured == [] and "A: 컵 무게를 모름" in err and "C: 안 부음" in err


def test_normal_run_skips_the_lift_weight(monkeypatch):
    """평소 (12-17 사용자): 들자마자 잰 값 없이 시작하고 (무게는 손목 J4 가 정함), 빈손으로 잡았으면 안 부음"""
    monkeypatch.delenv("LABPER_VIRTUAL_DEMO", raising=False)
    assert run_cups(monkeypatch, {}, grip={"A": 54.0, "C": 52.0}) == ([("A", None), ("C", None)], "")
    poured, err = run_cups(monkeypatch, {}, grip={"A": 0.5, "C": 52.0})
    assert poured == [] and "A: 컵을 못 잡은 것 같음" in err


@pytest.mark.parametrize("scale, want", [(None, False), ({"A": None}, True)])
def test_lift_weigh_only_with_scale(monkeypatch, scale, want):
    from types import SimpleNamespace
    seen = {}
    monkeypatch.setattr(cup_pour.pour_move, "run", lambda *a, **k: seen.update(k))
    with pytest.raises(RuntimeError):
        cup_pour.run_full(None, True, SimpleNamespace(cur={}), {"A": 50.0}, scale=scale)
    assert seen["lift_weigh"] is want


def test_wrist_weigh_without_lift_value(monkeypatch, capsys):
    monkeypatch.setattr(cup_pour, "append_csv", lambda *a: None)
    monkeypatch.setattr(cup_pour, "wrist_fit", lambda rows=None: (0.4, -5.0, 7))
    log = type("L", (), {"id": "x"})()
    base = {"t_empty": [0, 0, 0, 500.0, 0, 0], "t0": [0] * 6, "q_empty": [0.0] * 6, "cup": None, "site": "A"}
    st = dict(base)
    cup_pour.wrist_weigh(st, (1.0, 0.5), [0.0] * 6, log)
    assert st["cup"] == 195.0 - cup_pour.CUP_G and "들자마자" not in capsys.readouterr().out
    st = dict(base)
    cup_pour.wrist_weigh(st, (1.0, 0.5), [0.5] * 6, log)                # 자세가 다르면 모르는 채로 둠 -> 안 부음
    assert st["cup"] is None


def test_c_cup_is_gripped_higher():
    """C 컵 바닥은 A·B 보다 7 mm 높다: 그만큼 올려 잡고, 자리 값은 쓰고 나면 되돌린다."""
    m = cup_pour.pour_move
    before = list(m.C_X)
    with cup_pour.full_coords():
        assert abs(m.C_X[2] - (m.A_X[2] - m.A_DOWN + 7.0)) < 1e-9
        assert abs(m.B_X[2] - (m.A_X[2] - m.A_DOWN)) < 0.01
        assert m.C_X[:2] == before[:2] and m.C_X[3:] == before[3:]
        assert m.PUT_X == {}                               # 놓는 자리 = 잡은 자리
    assert m.C_X == before and m.PUT_X == {}


def test_hold_stops_at_the_pour_position_without_pouring(monkeypatch):
    from types import SimpleNamespace
    asked, poured = [], []
    dr = SimpleNamespace(DR_BASE=0, get_current_posx=lambda b: ([1.0, 2.0, 3.0, 4.0, 5.0, 6.0], 2))

    def fake_run(node, auto, log, bottles, tilt_probe, **kw):
        for b in bottles:
            log.cur["bottle"] = b
            tilt_probe(dr=dr, pos=[1.0, 2.0, 3.0])
    monkeypatch.setattr(cup_pour.pour_move, "run", fake_run)
    monkeypatch.setattr(cup_pour, "make_probe", lambda *a, **k: poured.append)
    monkeypatch.setattr(cup_pour.collision, "wait_answer", lambda what, ask: asked.append(what))
    cup_pour.run_full(None, True, SimpleNamespace(cur={}), {"A": 50.0, "C": 50.0}, hold=True)
    assert len(asked) == 2 and not poured


def test_height_above_each_cup_is_accepted_for_the_next_move():
    """통 확인: 컵 위에서 통 위로 바로 갈 때 높이 차이를 shake_move 가 받아들여야 한다 (C 가 7 mm 높아 12-16 에 멈췄음)."""
    import re
    from pathlib import Path
    from labper import shake_move
    m = cup_pour.pour_move
    limit = float(re.search(r"abs\(here_x\[2\] - up\[2\]\) > ([\d.]+)", Path(shake_move.__file__).read_text(encoding="utf-8")).group(1))
    up = shake_move.BODY_X[2] + shake_move.LIFT
    with cup_pour.full_coords():
        tops = [m.A_X[2] - m.A_DOWN + m.LIFT, m.B_X[2] + m.LIFT, m.C_X[2] + m.LIFT]
    assert all(abs(z - up) < limit - 2 for z in tops), (tops, up)


def test_cup_low_uses_goal_plus_margin():
    assert cup_pour.cup_low(cup_pour.CUP_G + 70.0, 50) is None
    assert "모자람" in cup_pour.cup_low(cup_pour.CUP_G + 55.0, 50)
