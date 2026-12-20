"""설정 모음(labper/settings.py): 각 단계가 여기 값을 그대로 쓰는지, 전체 과정의 빠른 실행이 여기 값을 안 바꾸는지"""
import ast
import os

import pytest

pytest.importorskip("rclpy")

from labper import cup_shape, lid_close, lid_open, pour_move, settings, shake_move, slot_move, wipe_move      # noqa: E402

PAIRS = ((pour_move, settings.POUR), (lid_open, settings.LID), (lid_close, settings.LID), (shake_move, settings.SHAKE),
         (wipe_move, settings.WIPE), (slot_move, settings.SLOT), (cup_shape, settings.CUP))


@pytest.mark.parametrize("mod, group", PAIRS, ids=lambda x: x.__name__)
def test_step_file_has_no_own_value(mod, group):
    """같은 이름의 값을 단계 파일에 숫자로 다시 적으면 settings 를 고쳐도 안 바뀜 -> 적지 못하게"""
    names = {n for n in vars(group) if n.isupper()}
    tree = ast.parse(open(os.path.join(os.path.dirname(mod.__file__), mod.__name__.split(".")[-1] + ".py"), encoding="utf-8").read())
    seen = 0
    for node in tree.body:
        if not isinstance(node, ast.Assign):
            continue
        target = node.targets[0]
        left = target.elts if isinstance(target, ast.Tuple) else [target]
        right = node.value.elts if isinstance(target, ast.Tuple) and isinstance(node.value, ast.Tuple) else [node.value] * len(left)
        for a, b in zip(left, right):
            if isinstance(a, ast.Name) and a.id in names:
                seen += 1
                assert "settings." in ast.unparse(b), f"{mod.__name__}.{a.id}"
    assert seen


def test_lid_open_and_close_use_same_place():
    assert lid_open.LIDS[1] == (lid_close.LID_X, lid_close.LID_J)
    assert lid_open.PLACE_X is lid_close.PLACE_X and lid_open.PLACE_J is lid_close.PLACE_J
