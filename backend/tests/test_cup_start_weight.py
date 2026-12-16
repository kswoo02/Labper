"""컵 무게(컵 포함)를 안 줬을 때 쓰는 값: 든 직후 로봇이 잰 값, 말이 안 되면 기본값. 로봇 없이."""
import os
import sys

import pytest

sys.path.insert(0, os.path.join(os.path.dirname(__file__), "..", "..", "labper", "src", "labper"))
cup_pour = pytest.importorskip("labper.cup_pour")


def test_given_value_wins():
    assert cup_pour.start_weight(150.0, 50, given=200.0) == (200.0, "입력값")


def test_measured_value_is_used_when_sane():
    w, src = cup_pour.start_weight(170.0, 50)             # 50 g 쏟으려면 컵 포함 78 g 이상
    assert w == 170.0 and "로봇" in src


def test_default_when_not_measured_or_insane():
    default = cup_pour.CUP_STD + cup_pour.CUP_G
    assert cup_pour.start_weight(None, 50)[0] == default
    assert cup_pour.start_weight(60.0, 50)[0] == default          # 쏟을 양보다 모자라게 잰 값
    assert cup_pour.start_weight(900.0, 50)[0] == default         # 너무 무겁게 잰 값
    assert "기본값" in cup_pour.start_weight(None, 50)[1]
