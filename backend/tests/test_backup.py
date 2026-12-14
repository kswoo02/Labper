import os
import sqlite3
import sys

sys.path.insert(0, os.path.join(os.path.dirname(__file__), "..", "app"))
from backup import Backup          # noqa: E402
from uploader import Uploader      # noqa: E402


def make(tmp_path, ok=True):
    sent = []

    def runner(cmd, env):
        src, dst = cmd[-2], cmd[-1]
        data = None
        if src.endswith(".db"):                                  # 올리는 순간의 사본이 열리는 DB 인지
            data = sqlite3.connect(src).execute("select count(*) from t").fetchone()[0]
        sent.append((dst, data))
        return 0 if ok else 1
    up = Uploader(str(tmp_path), {"endpoint": "http://x:9100", "bucket": "b", "access": "a", "secret": "s"}, runner=runner)
    db = sqlite3.connect(tmp_path / "pour.db")
    db.execute("create table t (v)")
    db.execute("insert into t values (1)")
    db.commit(); db.close()
    (tmp_path / "weight_history.jsonl").write_text('{"at": 1}\n', encoding="utf-8")
    return Backup(up, str(tmp_path), host="pc1"), sent


def test_uploads_db_and_history_only_when_changed(tmp_path):
    b, sent = make(tmp_path)
    b.run_once(day="20261214")
    assert sorted(sent) == [("rd2/b/db/pc1/pour.db", 1), ("rd2/b/db/pc1/pour_20261214.db", 1),
                            ("rd2/b/weights/pc1/weight_history.log", None)]
    sent.clear(); b.run_once(day="20261214")
    assert sent == []                                            # 그대로면 다시 올리지 않는다
    os.utime(tmp_path / "pour.db", (1, 1)); b.run_once(day="20261215")
    assert [d for d, _ in sent] == ["rd2/b/db/pc1/pour.db", "rd2/b/db/pc1/pour_20261215.db"]


def test_failed_upload_is_retried_and_missing_files_are_fine(tmp_path):
    b, sent = make(tmp_path, ok=False)
    b.run_once(day="20261214"); n = len(sent)
    b.run_once(day="20261214")
    assert len(sent) == 2 * n and n > 0
    Backup(b.up, str(tmp_path / "없음"), host="pc1").run_once(day="20261214")   # 파일이 없어도 예외 없음
