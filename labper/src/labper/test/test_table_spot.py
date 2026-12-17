# -*- coding: utf-8 -*-
"""table_spot 의 고르는 계산 (ROS 없이)"""
import os
import sys

import pytest

sys.path.insert(0, os.path.join(os.path.dirname(__file__), ".."))
from labper import table_spot as ts  # noqa: E402


def test_safe_z_interpolates():
    s = [(140.0, 50.0), (115.0, 25.0), (102.0, 12.0), (96.0, 6.0)]
    assert ts.safe_z(s, 10.0) == pytest.approx(100.0)
    assert ts.safe_z(s, 60.0) is None                     # 가장 높은 곳도 모자람
    assert ts.safe_z(s[:2], 10.0) == 115.0                # 잰 것 중 가장 낮은 곳도 넉넉함 (더 아래는 안 잼)
    assert ts.safe_z([], 10.0) is None


def test_candidates_skip_occupied():
    names = [n for n, _, _ in ts.candidates()]
    for busy in ("(0,0)", "(0,1)", "(0,2)", "(1,3)", "(2,0)"):
        assert busy not in names
    assert "(0,3)" in names and "(1,2)" in names


def test_holder_gap():
    assert ts.holder_gap(*ts.SEAT_XY) < 0                  # 받침 위
    assert ts.holder_gap(ts.SEAT_XY[0] + 150.0, ts.SEAT_XY[1]) == pytest.approx(150.0 - 37.5 - 31.65)


def test_rank_floor_first_then_distance():
    rows = [{"name": "far_low", "safe_z": 96.0, "j3": 120.0, "gap": 80.0, "dist": 300.0},
            {"name": "near_high", "safe_z": 112.0, "j3": 120.0, "gap": 30.0, "dist": 100.0},
            {"name": "near_low", "safe_z": 97.0, "j3": 120.0, "gap": 30.0, "dist": 120.0},
            {"name": "j3_bad", "safe_z": 90.0, "j3": 134.0, "gap": 80.0, "dist": 50.0},
            {"name": "touch", "safe_z": None, "j3": 110.0, "gap": 80.0, "dist": 40.0}]
    out = [r["name"] for r in ts.rank(rows)]
    assert out[:3] == ["near_low", "far_low", "near_high"]   # 낮은 safe_z 묶음 안에서는 가까운 것
    assert set(out[3:]) == {"j3_bad", "touch"}
