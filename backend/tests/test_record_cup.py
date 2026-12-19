"""컵 붓기 한 줄이 pour.db 와 PostgreSQL(cup_pours) 로 같이 가는지"""
import os
import sys

sys.path.insert(0, os.path.join(os.path.dirname(__file__), "..", "..", "labper", "src", "labper"))
from labper import pg_sink, pour_db, record_pub  # noqa: E402


def test_save_cup_also_announces_the_row_for_postgres(tmp_path, monkeypatch):
    sent, sql = [], []
    monkeypatch.setenv("RD2_POUR_DB", str(tmp_path / "pour.db"))
    monkeypatch.setattr(record_pub, "publish", lambda kind, row, name="": sent.append((kind, row)))
    monkeypatch.setattr(pg_sink, "_submit", lambda s, a: sql.append((s, a)) or True)
    path, err = pour_db.save_cup({"실행ID": "R1", "단계": 2, "안전장치": "예", "저울 총(g)": ""}, "a", at="2026-12-19 13:00:00", method="dip")
    assert err is None and len(sent) == 1
    kind, row = sent[0]
    assert kind == "cup" and (row["run_id"], row["site"], row["step"], row["guard"], row["scale_g"]) == ("R1", "a", 2, 1, None)
    assert pg_sink.send_record({"pc": "ms-06", "kind": kind, "row": row})
    assert "INSERT INTO cup_pours" in sql[0][0] and 'ON CONFLICT ("pc", "run_id", "site", "step")' in sql[0][0] and sql[0][1][0] == "ms-06"
