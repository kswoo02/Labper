import json
import unittest
from record_text import PourLog


def msg(name, row, kind="row"):
    return json.dumps({"pc": "x", "kind": kind, "name": name, "row": row}, ensure_ascii=False)


def row(run, n, robot, goal=50, scale=None):
    return {"실행ID": run, "단계": n, "목표(g)": goal, "로봇 누적(g)": robot, "저울 총(g)": scale}


class PourLogTest(unittest.TestCase):
    def test_real_record_name_has_csv_suffix(self):          # 실제로는 'cup_pour6.csv' 로 온다 (예전에 이것 때문에 한 줄도 안 만들어졌음)
        out = PourLog().line(msg("cup_pour6.csv", row("r1", 1, 59.37)))
        self.assertEqual(out, ("INFO", "무게: 붓기 1단계 · 목표 50 g · 이번 컵 59 g · 받는 병 약 139 g (로봇 추정)"))

    def test_second_cup_adds_first_cup(self):
        p = PourLog()
        p.line(msg("cup_pour6.csv", row("r1", 1, 127.27)))
        out = p.line(msg("cup_pour6.csv", row("r1", 1, 59.37)))      # 단계 번호가 처음으로 돌아옴 = 다음 컵
        self.assertIn("이번 컵 59 g · 받는 병 약 267 g", out[1])

    def test_steps_of_one_cup_do_not_add(self):
        p = PourLog()
        p.line(msg("cup_pour6.csv", row("r1", 1, 40.0)))
        self.assertIn("받는 병 약 150 g", p.line(msg("cup_pour6.csv", row("r1", 2, 70.0)))[1])

    def test_scale_wins(self):
        self.assertIn("받는 병 약 150 g (저울)", PourLog().line(msg("cup_pour.csv", row("r1", 1, 50.0, scale=150.0)))[1])

    def test_other_records_ignored(self):
        p = PourLog()
        self.assertIsNone(p.line(msg("cup_force.csv", row("r1", 1, 1.0))))
        self.assertIsNone(p.line(msg("", row("r1", 1, 1.0), kind="step")))
        self.assertIsNone(p.line("not json"))
        self.assertIsNone(p.line(msg("cup_pour6.csv", row("r1", 1, None))))


if __name__ == "__main__":
    unittest.main()
