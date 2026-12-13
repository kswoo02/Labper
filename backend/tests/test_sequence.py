import os
import sys

import pytest

sys.path.insert(0, os.path.join(os.path.dirname(__file__), "..", "app"))
from sequence import MODES, build_steps  # noqa: E402


def test_steps_are_the_full_process_parts():
    steps = build_steps("shake")
    assert [s["action"] for s in steps] == ["open", "pour", "lid", "shake"]
    assert [s["id"] for s in steps] == [1, 2, 3, 4]


def test_pour_only_leaves_out_shaking():
    assert [s["action"] for s in build_steps("pour")] == ["open", "pour", "lid"]


def test_invalid_mode_rejected():
    with pytest.raises(ValueError):
        build_steps("stir")
    assert set(MODES) == {"pour", "shake"}
