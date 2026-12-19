# -*- coding: utf-8 -*-
"""12-17 사용자: 시작 전 컵 확인은 빼고 받는 통만 봄. check 를 줄 때만 컵도 봄"""
import os
import sys

import pytest

sys.path.insert(0, os.path.join(os.path.dirname(__file__), "..", "..", "labper", "src", "labper"))
full_process = pytest.importorskip("labper.full_process")


@pytest.mark.parametrize("cups, chosen, want", [
    (False, ["open", "pour"], ["통"]), (False, ["pour"], []), (True, ["open", "pour"], ["A", "통"]), (True, ["pour"], ["A"])])
def test_which_places_are_checked(monkeypatch, cups, chosen, want):
    seen = []

    def cup(node, auto, log, bottles, check, **kw):
        seen.extend(bottles)
        check.update({b: True for b in bottles})

    def bottle(node, auto, log, check, **kw):
        seen.append("통")
        check["통"] = True
    monkeypatch.setattr(full_process.pour_move, "run", cup)
    monkeypatch.setattr(full_process.shake_move, "run", bottle)
    monkeypatch.setattr(full_process, "RunLog", lambda *a, **k: None)
    assert full_process.wait_bottles(None, True, chosen, {"A": 100.0}, cups) == ("통" in want)
    assert seen == want
