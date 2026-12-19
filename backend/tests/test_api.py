"""REST 명령과 /ws 상태: 받으면 202, 거부하면 번호와 짧은 이유. 로봇·ROS 없이 가짜 드라이버로."""
import time

import pytest

pytest.importorskip("httpx")                          # TestClient 가 씀
from fastapi.testclient import TestClient  # noqa: E402

import server  # noqa: E402
from test_server import Fake  # noqa: E402


@pytest.fixture
def lab(monkeypatch):
    monkeypatch.setattr(server.Labper, "connect_async", lambda self: None)
    l = server.Labper(lambda: None)
    l.driver, l.state, l.picked = Fake(), "ready", ["a", "b"]
    return l


@pytest.fixture
def web(lab):
    with TestClient(server.make_app(lab)) as c:
        yield c


def test_start_is_accepted_and_sent_once(web, lab):
    g = {k: lab.goals[k] for k in ("a", "b")}
    assert web.post("/api/runs", json={"confirmed": g}).status_code == 202
    r = web.post("/api/runs", json={"confirmed": g})
    assert r.status_code == 409 and r.json()["message"] and len(lab.driver.sent) == 1


def test_start_is_refused_when_the_confirmed_amounts_differ(web, lab):
    r = web.post("/api/runs", json={"confirmed": {"a": lab.goals["a"] + 1, "b": lab.goals["b"]}})
    assert r.status_code == 409 and "바뀌었습니다" in r.json()["message"] and not lab.driver.sent


def test_start_refusals_tell_why(web, lab):
    lab.picked = ["a"]
    assert "골라" in web.post("/api/runs", json={}).json()["message"]
    lab.driver.runner = None
    assert "실행 노드" in web.post("/api/runs", json={}).json()["message"]


def test_settings_change_and_bad_values(web, lab):
    assert web.put("/api/settings", json={"goals": {"a": 70}, "picked": ["c", "a"]}).status_code == 200
    assert lab.goals["a"] == 70 and lab.picked == ["a", "c"]
    for bad in ({"goals": {"a": 9999}}, {"goals": {"a": "x"}}, {"picked": ["z"]}, {"speed": 1}):
        r = web.put("/api/settings", json=bad)
        assert r.status_code == 422 and r.json()["message"], bad
    assert lab.goals["a"] == 70 and lab.picked == ["a", "c"]


@pytest.mark.parametrize("path", ["runs/resume", "runs/restart"])
def test_nothing_to_continue(web, path):
    assert web.post(f"/api/{path}", json={}).status_code == 409


def test_wipe_reset_and_state(web, lab):
    assert web.post("/api/wipe").status_code == 202 and lab.driver.sent[0][1] == ["wipe"]
    assert web.post("/api/reset").status_code == 409                    # 동작 중
    assert web.get("/api/state").json()["state"] == "running"


def test_estop_reaches_the_robot_by_both_ways(web, lab):
    lab._verify_estop = lambda *a, **k: None
    assert web.post("/api/estop").status_code == 202 and lab.driver.stopped == 1
    assert web.post("/api/estop").status_code == 202 and lab.driver.stopped == 1      # 확인 중에는 한 번만
    lab.estop_pending = False
    with web.websocket_connect("/ws") as ws:
        ws.send_json({"type": "estop"})
        time.sleep(0.3)
    assert lab.driver.stopped == 2


def test_command_from_another_site_is_refused(web, lab):
    assert web.post("/api/wipe", headers={"origin": "http://evil.example"}).status_code == 403 and not lab.driver.sent
    assert web.post("/api/wipe", headers={"origin": "http://testserver"}).status_code == 202


def test_ws_splits_motion_from_state(web, lab):
    joints = [[0.1] * 6]
    lab.driver.joints = lambda: joints[0]
    with web.websocket_connect("/ws") as ws:
        first, second = ws.receive_json(), ws.receive_json()
        assert first["type"] == "motion" and second["type"] == "state" and "joints" not in second
        seen, t0, n = [], time.time(), 0
        while time.time() - t0 < 2.2:
            n += 1
            joints[0] = [n / 100] * 6
            seen.append(ws.receive_json()["type"])
    assert seen.count("motion") >= 10 and 1 <= seen.count("state") <= 5            # 상태는 1초마다만


def test_elapsed_alone_does_not_count_as_a_state_change(lab):
    snap = lab.snapshot()
    a = server.split_snapshot({**snap, "external": {"name": "x", "elapsed": 1.0}})[0]
    assert a == server.split_snapshot({**snap, "external": {"name": "x", "elapsed": 1.1}})[0]


# ---- 로그인 ----
@pytest.fixture
def locked(lab):
    with TestClient(server.make_app(lab, access=server.Access("비밀1"))) as c:
        yield c


def closed_code(web, **kw):
    from starlette.websockets import WebSocketDisconnect
    with web.websocket_connect("/ws", **kw) as ws:
        with pytest.raises(WebSocketDisconnect) as e:
            ws.receive_json()
    return e.value.code


def test_login_is_needed_for_everything_but_estop(locked, lab):
    lab._verify_estop = lambda *a, **k: None
    for method, path in (("POST", "wipe"), ("POST", "runs"), ("PUT", "settings"), ("GET", "state"), ("GET", "runs"), ("GET", "cup-pours")):
        assert locked.request(method, f"/api/{path}", json={}).status_code == 401, path
    assert closed_code(locked) == 4401 and not lab.driver.sent
    assert locked.post("/api/estop").status_code == 202 and lab.driver.stopped == 1


def test_login_cookie_opens_commands_and_ws(locked, monkeypatch):
    real = server.asyncio.sleep
    monkeypatch.setattr(server.asyncio, "sleep", lambda s: real(0))
    assert locked.post("/api/login", json={"password": "아님"}).status_code == 401
    assert locked.get("/api/state").status_code == 401
    r = locked.post("/api/login", json={"password": "비밀1"})
    assert r.status_code == 200 and "httponly" in r.headers["set-cookie"].lower() and "비밀1" not in r.headers["set-cookie"]
    assert locked.get("/api/state").status_code == 200
    with locked.websocket_connect("/ws") as ws:
        assert ws.receive_json()["type"] == "motion"


def test_hmi_password_header(lab):
    with TestClient(server.make_app(lab, access=server.Access("pw"))) as web:
        assert web.get("/api/state", headers={"authorization": "Bearer pw"}).status_code == 200
        assert web.get("/api/state", headers={"authorization": "Bearer no"}).status_code == 401


def test_ws_from_another_site_is_closed(web):
    assert closed_code(web, headers={"origin": "http://evil.example"}) == 4401
