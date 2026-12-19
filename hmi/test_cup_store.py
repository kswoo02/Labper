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
        orig = cup_store._from_server
        cup_store._from_server = lambda: None
        try:
            steps, src = cup_store.load_steps()
        finally:
            cup_store._from_server = orig
        self.assertEqual(src, "이 PC 의 CSV")

    def test_pg_missing_recent_run_is_filled_from_csv(self):
        pg = [{"run_id": "R1", "pc": "x", "n": 1}]
        orig = cup_store._from_server
        cup_store._from_server = lambda: pg
        try:
            steps, src = cup_store.load_steps()
        finally:
            cup_store._from_server = orig
        self.assertEqual(sorted({s["run_id"] for s in steps}), ["R1", "R2"])      # R1 은 서버, R2 는 CSV 에서
        self.assertEqual(len([s for s in steps if s["run_id"] == "R1"]), 1)      # CSV 의 R1 은 겹쳐 넣지 않음
        self.assertIn("CSV", src)

    def test_same_rows_uploaded_from_two_pcs_count_once(self):
        a = {"run_id": "R1", "pc": "ms-06", "file": "cup_pour6.csv", "n": 1, "deg": 90.0, "est": 5.0, "poured": 7.0, "scale_g": 100.0}
        b = dict(a, pc="rokey-pc")                                     # 같은 기록이 다른 PC 이름으로도 올라감
        c = dict(a, n=2)                                              # 다른 단계는 따로
        orig = cup_store._from_server
        cup_store._from_server = lambda: [a, b, c]
        try:
            steps, _ = cup_store.load_steps()
        finally:
            cup_store._from_server = orig
        self.assertEqual([(s["run_id"], s["n"]) for s in steps if s["run_id"] == "R1"], [("R1", 1), ("R1", 2)])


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


def test_angle_rows_orders_by_pour_number_then_cup_amount_and_skips_unsafe():
    base = {"pc": "x", "slip": "아니오", "safety": "아니오"}
    steps = [dict(base, run_id="B", n=2, cup_before=100.0, deg=94.0, poured=20.0),
             dict(base, run_id="A", n=1, cup_before=150.0, deg=92.0, poured=60.0),
             dict(base, run_id="C", n=1, cup_before=200.0, deg=91.0, poured=70.0),
             dict(base, run_id="D", n=1, cup_before=180.0, deg=93.0, poured=80.0, safety="예"),
             dict(base, run_id="E", n=1, cup_before=None, deg=93.0, poured=80.0)]
    rows, stat = cup_store.angle_rows(steps)
    assert stat is None
    assert [(r["n"], r["run_id"]) for r in rows] == [(1, "C"), (1, "A"), (2, "B")]


def test_stage_stats_splits_rows_by_improvement_time():
    rows = [{"run_id": "20261216_1000", "err": 10.0}, {"run_id": "20261216_1000", "err": -10.0},
            {"run_id": "20261216_2100", "err": 4.0}, {"run_id": "20261217_1200", "err": -2.0}, {"run_id": "20261217_1300", "err": 2.0},
            {"run_id": "20261217_2100", "err": 6.0}, {"run_id": "20261218_0900", "err": 8.0}]
    st = cup_store.stage_stats(rows)
    assert [g["n"] for g in st] == [2, 3, 2]
    assert st[0]["rms"] == 10.0 and abs(st[1]["bias"] - 4.0 / 3) < 1e-9 and st[2]["bias"] == 7.0      # 21:00 부터가 지금 방법
    assert cup_store.stage_stats([])[0]["n"] == 0 and cup_store.stage_stats([])[0]["rms"] is None


def test_pour_rows_use_only_rows_with_scale_value():
    """저울 값이 없는 줄은 '나온 양' 이 로봇 추정이라 붓는 양 추정 비교에서 뺀다"""
    mk = lambda n, sc: {"run_id": "r", "pc": "p", "n": n, "deg": 90.0, "est": 10.0, "poured": 12.0, "scale_g": sc}
    rows, st = cup_store.pour_rows([mk(1, 150.0), mk(2, None)])
    assert [r["n"] for r in rows] == [1]
    assert st["n"] == 1
