"""첫 붓기는 넘치지 않게 넉넉히 모자라게 잡는다 (12-16 17:03: 50 g 목표에 약 111 g 이 한 번에 나옴)."""
import pytest

cup_pour = pytest.importorskip("labper.cup_pour")


@pytest.mark.parametrize("goal, most", [(30, 0), (50, 15), (100, 65)])
def test_first_pour_aims_well_below_the_goal(goal, most):
    model = {"first": (21.6, 11.6, 1.0), "next": (20.0, 1.0, 11.6)}
    deg = cup_pour.recommend(1, 90.0, 0.0, goal, 165.0, model)
    a, b, c = model["first"]
    assert a + b * (deg - 90.0) + c * (165.0 - cup_pour.CUP_STD) <= most + 0.01
