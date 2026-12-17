# -*- coding: utf-8 -*-
"""cup_pours 의 방법(method) 칸: 새로 저장할 때 적히고, 옛 표에도 칸이 생기고, PostgreSQL 로도 감"""
import os
import sqlite3
import sys

import pytest

sys.path.insert(0, os.path.join(os.path.dirname(__file__), "..", "..", "labper", "src", "labper"))
from labper import pg_sink, pour_db  # noqa: E402

ROW = {"실행ID": "20990101_000000", "단계": 1, "목표(g)": 50.0, "저울 총(g)": 130.0, "안전장치": "아니오", "미끄러짐": "아니오"}


def read(path):
    db = sqlite3.connect(path)
    db.row_factory = sqlite3.Row
    out = [dict(r) for r in db.execute("SELECT * FROM cup_pours")]
    db.close()
    return out


def test_old_table_gets_method_and_keeps_rows(tmp_path, monkeypatch):
    path = str(tmp_path / "pour.db")
    monkeypatch.setenv("RD2_POUR_DB", path)
    old = pour_db.CUP_COLUMNS.replace("    method      TEXT,", "    ")
    db = sqlite3.connect(path)
    db.execute(f"CREATE TABLE cup_pours ({old})")
    db.execute("INSERT INTO cup_pours (run_id, site, step) VALUES ('old', 'A', 1)")
    db.commit()
    db.close()
    assert pour_db.save_cup(ROW, "A", method="dip")[1] is None
    assert {r["run_id"]: r["method"] for r in read(path)} == {"old": None, "20990101_000000": "dip"}


def test_names_and_save(tmp_path, monkeypatch):
    cup_pour = pytest.importorskip("labper.cup_pour")
    monkeypatch.setenv("RD2_POUR_DB", str(tmp_path / "pour.db"))
    assert cup_pour.method_name() == "dip+기준1번+끝1번"
    cup_pour.save_db(ROW, {"site": "C"}, real=1)
    assert read(str(tmp_path / "pour.db"))[0]["method"] == "dip+기준1번+끝1번"
    monkeypatch.setattr(cup_pour, "TWICE", True)
    assert cup_pour.method_name() == "dip+기준1번"
    monkeypatch.setattr(cup_pour, "DIP", 0.0)
    assert cup_pour.method_name() == "dip 없음+기준1번"


def test_postgres_has_cup_pours():
    assert any("cup_pours" in s and '"method" text' in s and "pc, run_id, site, step" in s for s in pg_sink.schema_sql())
    sql, args = pg_sink.table_row_args("cup_pours", {"run_id": "r", "site": "A", "step": 1, "method": "dip"}, "pc")
    assert "INSERT INTO cup_pours" in sql and args == ["pc", "r", "A", 1, "dip"]


def test_import_survives_wrong_header(tmp_path):
    """12-17 handover_runs.csv: 칸이 늘었는데 머리줄이 옛것이라 pg_import 전체가 멈췄음"""
    from labper import pg_import
    f = tmp_path / "x.csv"
    f.write_text("a,b\n1\n1,2\n1,2,3\n", encoding="utf-8-sig")
    rows = pg_import._csv_rows(str(f))
    assert rows == [{"a": "1"}, {"a": "1", "b": "2"}, {"a": "1", "b": "2"}]
    assert all(pg_sink.row_hash(r) for r in rows)


def test_ref_option_names(monkeypatch):
    from labper import cup_pour
    """12-17 20:30: 기준 재기 방법을 번갈아 비교 (ref=1 | wait | 2). 기록 이름이 방법마다 다름"""
    monkeypatch.setattr(cup_pour, "TWICE", True)
    for ref, name in (("1", "dip+기준1번"), ("wait", "dip+기준1번+기다림"), ("2", "dip+기준2번")):
        monkeypatch.setattr(cup_pour, "REF", ref)
        assert cup_pour.method_name() == name
