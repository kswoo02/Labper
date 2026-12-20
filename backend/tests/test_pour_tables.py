"""붓기 표 (12-17 사용자: 저울 없이도 붓기마다 표, 끝 요약 표)"""
from labper import cup_pour as C


def test_robot_row_columns_line_up():
    head = C.ROBOT_HEAD.split("\n")[0]
    row = C.robot_row(1, 89.5, 31, 21, 148)
    assert row.count("│") == head.count("│") == 6
    assert "89.5°" in row and "148 g" in row


def test_end_table_lists_each_cup_and_bottle():
    cups = {"A": {"est": 47, "n": 3, "ok": True, "why": ""}, "B": {"est": 40, "n": 4, "ok": False, "why": "", "sc": 176}}
    t = C.end_table(cups, {"A": 50, "B": 50}, 176)
    assert "목표 도달" in t and "목표에 못 미침" in t and "로봇 176 g" in t and "저울 176 g" in t


def test_dented_b_cup_is_left_out_of_angle_tables_only():
    assert C.bad_cup("B", "20261217_2127") and not C.bad_cup("B", "20261218_0900")
    assert not C.bad_cup("A", "20261217_2127") and not C.bad_cup("B", "20261217_1800")


def test_too_much_is_not_called_reached():
    """12-20 13:46 실제: B 50 g 목표에 78 g 인데 '목표 도달' 로 나옴"""
    assert C.result_text(78, 50) == "28 g 넘음" and C.result_text(79, 80) == "목표 도달"
    assert C.result_text(55, 50) == "목표 도달" and C.result_text(44, 50) == "목표에 못 미침"
    assert C.result_text(78, 50, "잡은 폭이 바뀜") == "잡은 폭이 바뀜"
    t = C.end_table({"B": {"est": 78, "n": 1, "ok": True, "why": ""}}, {"B": 50}, 237)
    assert "28 g 넘음" in t and "목표 도달" not in t
