"""첫 붓기는 넘치지 않게 넉넉히 모자라게 잡는다 (12-16 17:03: 50 g 목표에 약 111 g 이 한 번에 나옴)."""
import pytest

cup_pour = pytest.importorskip("labper.cup_pour")


@pytest.mark.parametrize("goal, most", [(30, 10), (50, 30), (100, 65)])   # 12-16 20:30 SHORT_MIN 20
def test_first_pour_aims_well_below_the_goal(goal, most):
    model = {"first": (21.6, 11.6, 1.0), "next": (20.0, 1.0, 11.6)}
    deg = cup_pour.recommend(1, 90.0, 0.0, goal, 165.0, model)
    a, b, c = model["first"]
    assert a + b * (deg - 90.0) + c * (165.0 - cup_pour.CUP_STD) <= most + 0.01


def test_first_lower_depends_on_cup_weight():
    from labper import cup_pour as c
    g = c.CUP_G
    assert c.first_lower(130 - g) == c.FIRST_LOWER
    assert c.first_lower(230 - g) == 0.0
    assert 0.0 < c.first_lower(180 - g) < c.FIRST_LOWER


def test_table_next_always_goes_above_the_deepest_angle():
    t = {"first": [], "over": [(0.5, 10.0), (1.0, 16.0), (2.0, 18.0), (3.0, 26.0)]}
    for want in (0.0, 5.0, 20.0, 80.0):
        d = cup_pour.table_next(90.0, want, t)
        assert 90.0 + cup_pour.STEP_MIN - 1e-9 <= d <= 90.0 + cup_pour.STEP_TOP + 1e-9


def test_table_first_stays_below_a_past_spill():
    t = {"first": [(110, 89.0, 6), (110, 90.6, 16), (112, 91.9, 26), (110, 93.4, 63), (111, 94.1, 26)], "over": []}
    d = cup_pour.table_first(110, 40.0, 50.0, t)
    assert d is not None and d <= 93.4 - 0.5 + 1e-9


def test_table_first_needs_enough_records():
    assert cup_pour.table_first(110, 30.0, 50.0, {"first": [(110, 90.0, 10)], "over": []}) is None


def test_wrist_weigh_uses_j4_for_the_cup(monkeypatch):
    rows = []
    monkeypatch.setattr(cup_pour, "append_csv", lambda name, row: rows.append((name, row)))
    monkeypatch.setattr(cup_pour, "wrist_fit", lambda rows=None: (0.4, -5.0, 7))
    st = {"t_empty": [0, 0, 0, 100.0, 50.0, 0], "t0": [0, 0, 0, 0.0, 0.0, 0], "q_empty": [1, 2, 3, 4, 5, 6],
          "cup": 112.0, "site": "A", "scale_cup": 130.0}
    log = type("L", (), {"id": "x"})()
    cup_pour.wrist_weigh(st, (1.0, 0.5), [1, 2, 3, 4, 5, 6.1], log)
    assert st["cup"] == 35.0 - cup_pour.CUP_G
    name, row = rows[0]
    assert name == "cup_weigh3.csv" and row["손목(g)"] == 125.0 and row["손목 J4(g)"] == 35.0 and row["썼음"] == "J4"


def test_wrist_weigh_keeps_the_lift_value_when_the_pose_differs(monkeypatch):
    monkeypatch.setattr(cup_pour, "append_csv", lambda name, row: None)
    monkeypatch.setattr(cup_pour, "wrist_fit", lambda rows=None: (0.4, -5.0, 7))
    st = {"t_empty": [0, 0, 0, 100.0, 50.0, 0], "t0": [0] * 6, "q_empty": [1, 2, 3, 4, 5, 6], "cup": 112.0}
    cup_pour.wrist_weigh(st, (1.0, 0.5), [1, 2, 3, 4, 5, 7], type("L", (), {"id": "x"})())
    assert st["cup"] == 112.0


def test_wrist_fit_refits_from_enough_scale_rows():
    rows = [{"J4 차이(mNm)": str(x), "저울(g)": str(0.5 * x + 2)} for x in (300, 350, 400, 450, 500)]
    a, b, n = cup_pour.wrist_fit(rows)
    assert n == 5 and abs(a - 0.5) < 1e-6 and abs(b - 2) < 1e-6
    assert cup_pour.wrist_fit(rows[:3])[:2] == (cup_pour.WRIST_A, cup_pour.WRIST_B)


def test_run_full_always_asks_for_the_empty_reference(monkeypatch):
    seen = []
    monkeypatch.setattr(cup_pour.pour_move, "run", lambda *a, **k: seen.append(k.get("empty_probe")))
    log = type("L", (), {"id": "x", "cups": {}})()
    for scale in (None, {"A": 130.0}):
        try:
            cup_pour.run_full(None, True, log, {"A": 50.0}, scale=scale)
        except Exception:
            pass
    assert callable(seen[0]) and callable(seen[1])


def test_wrist_weigh_logs_only_and_flags_pose_change(monkeypatch, capsys):
    rows = []
    monkeypatch.setattr(cup_pour, "append_csv", lambda name, row: rows.append((name, row)))
    log = type("L", (), {"id": "t"})()
    st = {"t_empty": [0, 0, 0, 100.0, 50.0, 0], "t0": [0, 0, 0, 0.0, 0.0, 0], "q_empty": [0.0] * 6, "cup": 112.0, "site": "A", "scale_cup": 130.0}
    cup_pour.wrist_weigh(st, (0.31, 0.16, 5.0), [0.0, 0.0, 0.0, 0.0, 0.5, 0.0], log)
    assert rows and rows[0][0] == "cup_weigh3.csv" and abs(rows[0][1]["손목(g)"] - 39.0) < 0.01
    assert "안 씀" in capsys.readouterr().out and st["cup"] == 112.0


def test_table_next_tilts_a_bit_more_after_an_almost_empty_pour():
    t = {"first": [], "over": []}
    assert cup_pour.table_next(91.0, 5, t, rem=8, last=(91.0, 6.0)) == 91.0
    assert abs(cup_pour.table_next(91.0, 5, t, rem=8, last=(91.0, 1.0)) - (91.0 + cup_pour.STEP_MIN)) < 1e-9


def test_lift_weight_uses_j2_for_a_only(monkeypatch):
    monkeypatch.setattr(cup_pour, "lift_fit", lambda rows=None: (-0.15, 25.0, 20))
    log = type("L", (), {"robot_fixed": {"A": 150.0, "B": 170.0}, "robot_dtq": {"A": [0, -1000.0, -1100.0, 0, 0, 0], "B": [0, -900.0, 0, 0, 0, 0]}})()
    assert cup_pour.lift_weight("A", log) == 175.0
    assert cup_pour.lift_weight("B", log) == 170.0


def test_lift_fit_needs_a_rows_over_a_wide_range():
    rows = [{"자리": "A", "J2 변화(mNm)": str(x), "저울(g)": str(-0.1 * x + 30)} for x in (-700, -800, -1000, -1200, -1400)]
    a, b, n = cup_pour.lift_fit(rows)
    assert n == 5 and abs(a + 0.1) < 1e-6 and abs(b - 30) < 1e-6
    assert cup_pour.lift_fit([dict(r, 자리="B") for r in rows])[:2] == (cup_pour.LIFT_A, cup_pour.LIFT_B)


def test_table_next_uses_records_of_similar_cups():
    light = [(1.0, 25.0, 100.0)] * 10
    heavy = [(1.0, 5.0, 200.0)] * 10
    t = {"first": [], "over": [(0.5, 10.0, 100.0)] * 10 + [(0.5, 2.0, 200.0)] * 10 + light + heavy}
    info = {}
    a = cup_pour.table_next(90.0, 15.0, t, rem=30, left=200.0, info=info)
    b = cup_pour.table_next(90.0, 15.0, t, rem=30, left=100.0)
    assert info["near"] == 20 and a > b


def test_fits_ignore_a_wild_row():
    good = [{"J4 차이(mNm)": str(x), "저울(g)": str(0.4 * x)} for x in (300, 350, 400, 450, 500, 550)]
    a, b, n = cup_pour.wrist_fit(good + [{"J4 차이(mNm)": "20", "저울(g)": "200"}])
    assert n == 6 and abs(a - 0.4) < 1e-6


def test_table_next_backs_off_after_big_pour():
    from labper import cup_pour as c
    t = {"over": []}
    assert c.table_next(95.5, 8, t, rem=8, last=(95.5, 42.0)) == 95.5 - c.BIG_BACK
    assert c.table_next(95.5, 8, t, rem=8, last=(95.5, 12.0)) == 95.5
    assert c.table_next(95.5, 8, t, rem=8, last=(95.5, 2.0)) == 95.5 + c.STEP_MIN


def test_first_pour_falls_back_to_all_cups_before_old_formula():
    t = {"first": [(300.0, 90.0 + i, 10.0 + 10 * i) for i in range(5)], "over": []}
    assert cup_pour.table_first(100.0, 30.0, 100.0, t) is None              # 비슷한 컵 없음
    assert abs(cup_pour.table_first(100.0, 30.0, 100.0, t, near=1e9) - 92.0) < 1e-6


def test_site_that_pours_more_first_aims_lower():
    """12-17: C 는 첫 붓기에서 예상보다 많이 나옴 -> 그만큼 적게 겨냥. 적게 나오는 자리와 기록이 적은 자리는 그대로"""
    def rows(site, gaps):
        return [{"site": site, "n": 1.0, "ok": True, "guess": 60.0, "got": 60.0 + g} for g in gaps]
    r = rows("C", [44, 24, -5, 20, 13, 9]) + rows("B", [-10, -30, -15, 4, -17]) + rows("A", [40, 40])
    assert abs(cup_pour.site_extra(r, "C") - 105 / 10) < 1e-6
    assert cup_pour.site_extra(r, "B") == 0.0 and cup_pour.site_extra(r, "A") == 0.0
    assert cup_pour.site_extra(rows("C", [90] * 8), "C") == cup_pour.SITE_TOP
    assert cup_pour.site_extra([{"site": "C", "n": 1.0, "ok": True, "guess": None, "got": None}] * 9, "C") == 0.0


def test_step_after_a_big_pour_is_smaller():
    """12-17 19:11 A: 앞에서 50 g 나온 뒤 남은 22 g 에 +1.5° 를 더해 35 g 나옴"""
    big = [(0.0, 13.0, 120.0, 50.0), (0.7, 20.0, 110.0, 60.0), (1.5, 26.0, 100.0, 70.0), (3.0, 40.0, 140.0, 50.0)] * 2
    t = {"first": [], "over": big + [(1.5, 10.0, 150.0, 10.0)] * 20}
    assert cup_pour.after_big(17.6, t) < 0.8 < 1.3 < cup_pour.after_big(27.0, t)
    assert cup_pour.after_big(5.0, t) == 0.0
    assert cup_pour.after_big(17.6, {"over": big[:3]}) is None
    assert cup_pour.after_big(17.6, {"over": [(1.0, 10.0)] * 20}) is None


def test_last_pours_do_not_tilt_more_when_little_is_left():
    """12-17 21:00: 남은 13~15 g 에 +0.3~0.4° 해서 19~21 g 나와 넘침 -> 남은 20 g 이하면 같은 각도, 앞이 20 g 넘었으면 1° 덜"""
    t = {"first": [], "over": [(1.0, 20.0)] * 20}
    assert cup_pour.table_next(95.0, 12.0, t, rem=15.0, last=(95.0, 10.0)) == 95.0
    assert cup_pour.table_next(95.0, 8.0, t, rem=10.0, last=(95.0, 36.0)) == 94.0
    assert cup_pour.table_next(95.0, 8.0, t, rem=10.0, last=(95.0, 2.0)) == 95.0 + cup_pour.STEP_MIN
    assert cup_pour.table_next(95.0, 20.0, t, rem=25.0, last=(95.0, 10.0)) > 95.0       # 남은 양이 많으면 예전대로 더 기울임
