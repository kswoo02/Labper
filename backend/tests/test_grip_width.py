"""그리퍼 폭: 빈손으로 꽉 닫힌 음수 값을 큰 폭(6553 mm)으로 읽어 컵을 잡은 것으로 보지 않게 (12-17 17:27 실제)"""
import importlib

import pytest

pytest.importorskip("rclpy")


@pytest.mark.parametrize("name", ["pour_move", "key_move", "slot_move"])
@pytest.mark.parametrize("raw, mm", [(535, 53.5), (0, 0.0), (1100, 110.0), (65530, -0.6)])
def test_width_reads_below_zero(name, raw, mm):
    rg = importlib.import_module(f"labper.{name}").Gripper
    fake = type("G", (rg,), {"__init__": lambda self: None, "read": lambda self, address: raw})()
    assert fake.width() == pytest.approx(mm)
