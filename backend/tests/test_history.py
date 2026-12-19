"""지난 기록 API: 가짜 mcli 로. 저장소 비밀값이 새지 않는지, 이상한 이름을 막는지."""
import json
import os
import subprocess
import sys

import pytest

pytest.importorskip("httpx")
sys.path.insert(0, os.path.join(os.path.dirname(__file__), "..", "app"))
from fastapi.testclient import TestClient  # noqa: E402

import history  # noqa: E402
import server  # noqa: E402

CFG = {"endpoint": "http://127.0.0.1:9100", "bucket": "b", "access": "AK", "secret": "TOPSECRET"}
NAME = "20261215_123335_811988_full_process_통 없음.jsonl"


@pytest.fixture
def made(monkeypatch):
    monkeypatch.setattr(history.os.path, "exists", lambda p: True)
    monkeypatch.setattr(server.Labper, "connect_async", lambda self: None)
    calls, state = [], {"code": 0, "out": b""}

    def runner(cmd, env, **kw):
        calls.append((cmd, open(cmd[3], "rb").read() if cmd[1] == "cp" else None))
        assert not any("TOPSECRET" in c for c in cmd) and "TOPSECRET" in env["MC_HOST_rd2"]
        return subprocess.CompletedProcess(cmd, state["code"], state["out"], b"TOPSECRET leaked")
    with TestClient(server.make_app(server.Labper(lambda: None), history.History(CFG, runner))) as web:
        yield web, calls, state


def test_list_keeps_only_run_files(made):
    web, calls, state = made
    state["out"] = "\n".join([json.dumps({"type": "file", "key": f"20261215/{NAME}", "size": 5, "lastModified": "m"}),
                              json.dumps({"type": "folder", "key": "20261215/"}), "not json"]).encode()
    assert web.get("/api/runs").json() == {"runs": [{"key": f"runs/20261215/{NAME}", "size": 5, "modified": "m"}]}


def test_one_run_is_read_from_its_day_folder(made):
    web, calls, state = made
    state["out"] = b'{"t": 1}\n'
    assert web.get(f"/api/runs/{NAME}").content == b'{"t": 1}\n'
    assert calls[0][0][1:] == ["cat", f"rd2/b/runs/20261215/{NAME}"]


@pytest.mark.parametrize("name", ["x.txt", "..%2F..%2Fsecret.jsonl", ".jsonl", "a%0Ab.jsonl"])
def test_odd_names_never_reach_the_store(made, name):
    web, calls, _ = made
    assert web.get(f"/api/runs/{name}").status_code == 404 and not calls


def test_store_error_is_short_and_has_no_secret(made):
    web, _, state = made
    state["code"] = 1
    r = web.get("/api/runs")
    assert r.status_code == 503 and r.json() == {"message": "기록을 읽지 못했습니다"}


def test_hmi_log_is_saved(made):
    web, calls, _ = made
    assert web.put("/api/hmi-logs/hmi_20261214_090000.log", content=b"a\tb\n").status_code == 200
    cmd, body = calls[0]
    assert cmd[-1] == "rd2/b/hmi_logs/hmi_20261214_090000.log" and body == b"a\tb\n"
    assert web.put("/api/hmi-logs/evil.sh", content=b"x").status_code == 422 and len(calls) == 1


def test_without_settings_it_says_not_connected(monkeypatch):
    monkeypatch.setattr(server.Labper, "connect_async", lambda self: None)
    monkeypatch.setenv("RD2_PG_URL", "")
    with TestClient(server.make_app(server.Labper(lambda: None), history.History({}))) as web:
        for path in ("runs", "cup-pours"):
            assert web.get(f"/api/{path}").status_code == 503
