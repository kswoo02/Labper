"""뚜껑 윗부분 누르기: 다 앉으면 남은 곳은 누르지 않음 (실제 로봇 기록의 윗면 높이)"""
import math

import pytest

pytest.importorskip("rclpy")
from labper import lid_close


def presses(tops):
    for n in range(1, len(tops) + 1):
        if lid_close.seated(tops[:n], lid_close.LID_X[2]):
            return n
    return len(tops)


@pytest.mark.parametrize("tops, want", [
    ([238.9, 238.1, 238.1, 238.0, 238.0, 238.0, 238.1, 238.1, 238.1, 238.1], 4),      # 12-17 15:09
    ([238.2, 238.3, 238.2, 238.1, 238.2, 238.2, 238.2, 238.2, 238.2, 238.2], 3),      # 12-16 18:10
    ([244.9, 243.9, 245.1, 238.1, 238.2, 238.1, 238.2, 238.3, 238.3, 238.4], 6),      # 4번째에 내려앉음
    ([243.4, 244.1, 244.5, 240.5, 239.7, 240.0, 240.3, 240.7, 239.3, 238.3], 10),     # 끝까지 흔들림: 다 누름
    ([241.1, 241.4, 240.6, 240.1, 240.1, 240.5, 240.9, 241.4, 241.9, 241.9], 10),     # 12-17 15:15
    ([241.5, 241.5, 241.3, 241.2, 241.2, 241.3, 241.3, 241.3, 241.4, 241.4], 3),      # 12-17 15:25 반듯이 얹힘, 잘 닫힘
    ([243.4, 243.4, 243.4, 243.4], 4),                                                # 높이가 같아도 높으면 앉은 것이 아님
])
def test_stops_pressing_once_the_lid_is_seated(tops, want):
    assert presses(tops) == want


def test_upright_keeps_position_and_wrist_direction():
    from labper.pour_move import rot_zyz
    for x in (lid_close.PLACE_X, lid_close.CLOSE_UP_X, lid_close.CLOSE_X, [424.12, -218.24, 22.49, 4.68, 179.12, -152.96]):
        up = lid_close.upright(x)
        assert up[:3] == list(x[:3])
        old, new = rot_zyz(*x[3:]), rot_zyz(*up[3:])
        assert new[2][2] == pytest.approx(-1.0)                                  # 똑바로 아래
        moved = sum(old[i][k] * new[i][k] for i in range(3) for k in range(3))   # 두 자세 차이 = 원래 기울기뿐 (손목이 안 돌아감)
        assert math.degrees(math.acos((moved - 1) / 2)) == pytest.approx(180 - abs(x[4]), abs=0.01)
