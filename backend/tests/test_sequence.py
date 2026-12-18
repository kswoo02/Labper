import os
import sys

import pytest

sys.path.insert(0, os.path.join(os.path.dirname(__file__), "..", "app"))
from sequence import PARTS, build_steps, check_goals  # noqa: E402


def test_steps_are_check_then_all_full_process_parts():
    steps = build_steps()
    assert [s["action"] for s in steps] == ["check", "open", "pour", "lid", "shake", "hand"]   # 12-17: 닦기는 따로 버튼
    assert [s["id"] for s in steps] == [1, 2, 3, 4, 5, 6]
    assert PARTS == ("open", "pour", "lid", "shake", "hand", "wipe")       # 실행 노드에는 통 확인을 빼고 보냄
    assert [s["action"] for s in build_steps(["wipe"])] == ["wipe"]


def test_goals_must_be_in_range():
    assert check_goals({"a": "120", "b": 80, "c": 50}) == {"a": 120.0, "b": 80.0, "c": 50.0}
    for bad in ({"a": 5, "b": 120, "c": 50}, {"a": 49, "b": 120, "c": 50}, {"a": 120, "b": 151, "c": 50}, {"a": "x", "b": 120, "c": 50}, {"a": float("nan"), "b": 120, "c": 50}):
        with pytest.raises(ValueError):
            check_goals(bad)


def test_handover_phases_belong_to_the_hand_step():
    from sequence import part_of, restart_parts
    assert part_of("handover 힘 재는 중: 아직 잡지 마세요") == "hand"
    assert restart_parts({"state": "idle", "result": "중단", "phase": "handover 그리퍼 놓기"}) == ["hand"]
