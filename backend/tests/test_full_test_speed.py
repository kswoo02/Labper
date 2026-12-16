"""full_test speed= : 빈손 이동만 빨라지고, 든 이동·내려놓기·무게 재기·붓기 속도는 그대로여야 한다."""
import re
from pathlib import Path

import pytest

full_test = pytest.importorskip("labper.full_test")
from labper import lid_close, lid_open, pour_move, shake_move  # noqa: E402

MODS = (lid_open, lid_close, pour_move, shake_move)
KEEP = ("VEL_J", "ACC_J", "FAST", "SLOW", "CARRY", "WEIGH_J", "WEIGH_LINE", "POUR_SLOW", "POUR_DOWN", "TWIST_VEL", "DOWN_VEL")


@pytest.fixture(autouse=True)
def restore():
    old = [(m, m.FREE_J, m.FREE_LINE) for m in MODS]
    yield
    for m, j, l in old:
        m.FREE_J, m.FREE_LINE = j, l


def test_default_is_the_same_as_before():
    assert all(m.FREE_J == m.VEL_J and m.FREE_LINE == m.FAST for m in MODS)


def test_only_free_moves_change():
    before = {(m.__name__, k): getattr(m, k) for m in MODS for k in KEEP if hasattr(m, k)}
    full_test.set_speed("50")
    assert all((m.FREE_J, m.FREE_LINE) == (75.0, 500.0) for m in MODS)
    assert before == {(m.__name__, k): getattr(m, k) for m in MODS for k in KEEP if hasattr(m, k)}


def test_never_slower_than_before():
    full_test.set_speed("1")
    assert all((m.FREE_J, m.FREE_LINE) == (m.VEL_J, m.FAST) for m in MODS)


@pytest.mark.parametrize("bad", ["0", "101", "abc", "nan", ""])
def test_bad_values_stop(bad):
    with pytest.raises(SystemExit):
        full_test.set_speed(bad)


def test_fast_values_are_not_used_while_holding():
    for m in MODS:
        for line in Path(m.__file__).read_text(encoding="utf-8").splitlines():
            if re.search(r"carry\(|settle\(\)|weigh|든 채|들고", line):
                assert not re.search(r"FREE_(J|LINE)\)|free=True", line), line


def test_fast_descent_ends_above_the_cup_and_the_bottle():
    from labper import cup_pour
    with cup_pour.full_coords():
        assert cup_pour.GRIP_TO_LIP + 30 <= pour_move.NEAR_UP < pour_move.LIFT
    assert pour_move.NEAR_UP == 160.0
    assert pour_move.MOUTH_Z - shake_move.BODY_X[2] + 30 <= shake_move.NEAR_UP < shake_move.LIFT


def test_put_down_is_not_fast():
    for m in (pour_move, shake_move):
        for line in Path(m.__file__).read_text(encoding="utf-8").splitlines():
            if "내려놓기" in line and "lambda" in line:
                assert "SLOW" in line and "drop(" not in line, line
