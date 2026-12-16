"""cup_store: CSV 칸 이름이 시기마다 달라도 한 모양으로 읽고, 실행별로 묶는지"""
import os
import tempfile
import unittest

import cup_store

NEW = "﻿실행ID,단계,목표(g),컵 처음(g),붓기 전 컵(g),추천(deg),예상 양(g),고른 각도(deg),실제 각도(deg),안전장치,미끄러짐,저울 총(g),이번에 나온 양(g),판단,잡는 힘(N)\n"
OLD = "﻿실행ID,단계,목표(g),들 때 컵(g),추천(deg),고른 각도(deg),실제 각도(deg),안전장치,미끄러짐,로봇 누적(g),저울 총(g),저울 나온 양(g),잡는 힘(N)\n"


class CupStoreTest(unittest.TestCase):
    def setUp(self):
        self.d = tempfile.mkdtemp()
        cup_store.LOG_DIR = self.d
        os.environ["RD2_PG_URL"] = ""
        open(os.path.join(self.d, "cup_pour6.csv"), "w", encoding="utf-8").write(
            NEW + "R2,1,100,180,180,94.6,75,94.6,94.6,아니오,아니오,152,72,저울,30\nR2,2,100,180,108,94.4,17,94.4,94.4,아니오,예,163,11,저울,30\n")
        open(os.path.join(self.d, "cup_pour2.csv"), "w", encoding="utf-8").write(OLD + "R1,1,80,170,90,90,90,아니오,아니오,50,140,60,30\n")
        open(os.path.join(self.d, "cup_steps.csv"), "w", encoding="utf-8").write("실행ID,단계\nX,1\n")      # 컵 붓기 기록이 아님

    def test_load_and_group(self):
        steps = cup_store._from_csv()
        self.assertEqual(len(steps), 3)                                  # cup_steps 는 안 읽음
        runs = cup_store.group_runs(steps)
        self.assertEqual([r["run_id"] for r in runs], ["R2", "R1"])      # 최근(큰 ID)부터
        r2 = runs[0]
        self.assertEqual((r2["goal"], r2["n"], r2["poured_total"], r2["scale_last"]), (100.0, 2, 83.0, 163.0))
        self.assertTrue(r2["slip"])
        r1 = runs[1]
        self.assertEqual(r1["steps"][0]["poured"], 60.0)                 # 옛 칸 '저울 나온 양(g)'
        self.assertEqual(r1["steps"][0]["cup0"], 170.0)                  # 옛 칸 '들 때 컵(g)'

    def test_pg_off_falls_back_to_csv(self):
        steps, src = cup_store.load_steps()
        self.assertEqual(src, "이 PC 의 CSV")

    def test_pg_missing_recent_run_is_filled_from_csv(self):
        pg = [{"run_id": "R1", "pc": "x", "n": 1}]
        orig = cup_store._from_pg
        cup_store._from_pg = lambda: pg
        try:
            steps, src = cup_store.load_steps()
        finally:
            cup_store._from_pg = orig
        self.assertEqual(sorted({s["run_id"] for s in steps}), ["R1", "R2"])      # R1 은 PG, R2 는 CSV 에서
        self.assertEqual(len([s for s in steps if s["run_id"] == "R1"]), 1)      # CSV 의 R1 은 겹쳐 넣지 않음
        self.assertIn("CSV", src)


if __name__ == "__main__":
    unittest.main()


def test_weight_rows_use_first_step_before_weight():
    """받는 병 무게의 기준은 1단계의 (저울 총 - 나온 양) = 붓기 전 무게. 1단계가 없는 실행은 기준을 몰라 뺀다"""
    mk = lambda rid, n, rg, sc, po: {"run_id": rid, "pc": "p", "n": n, "robot_g": rg, "scale_g": sc, "poured": po}
    steps = [mk("r1", 1, 60.0, 170.0, 60.0), mk("r1", 2, 70.0, 185.0, 15.0),      # 붓기 전 110 g
             mk("r2", 2, 50.0, 140.0, 10.0)]                                    # 1단계 없음 -> 뺌
    rows, _ = cup_store.weight_rows(steps)
    got = {(r["run_id"], r["n"]): r["robot_total"] for r in rows}
    assert got[("r1", 1)] == 170.0 and got[("r1", 2)] == 180.0
    assert ("r2", 2) not in got
