import os
import sys

import pytest

sys.path.insert(0, os.path.join(os.path.dirname(__file__), "..", "app"))
from sequence import PARTS, build_steps, check_goals  # noqa: E402


def test_steps_are_check_then_all_full_process_parts():
    steps = build_steps()
    assert [s["action"] for s in steps] == ["check", "open", "pour", "lid", "shake"]
    assert [s["id"] for s in steps] == [1, 2, 3, 4, 5]
    assert PARTS == ("open", "pour", "lid", "shake")       # 실행 노드에는 통 확인을 빼고 보냄


def test_goals_must_be_in_range():
    assert check_goals({"a": "120", "b": 80}) == {"a": 120.0, "b": 80.0}
    for bad in ({"a": 5, "b": 120}, {"a": 120, "b": 321}, {"a": "x", "b": 120}, {"a": float("nan"), "b": 120}):
        with pytest.raises(ValueError):
            check_goals(bad)
