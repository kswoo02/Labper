"""충돌 복구의 '계속하라는 답' 기다리기 (labper/collision.py, 12-14 rokey 를 labper 로 합침)."""
import builtins
import importlib.util
import os
import sys
import threading
import time

import pytest

ROOT = os.path.join(os.path.dirname(__file__), "..", "..")
sys.path.insert(0, os.path.join(ROOT, "labper", "src", "labper"))
PATHS = {"labper": "labper/src/labper/labper/collision.py"}


def load(name):
    spec = importlib.util.spec_from_file_location("collision_" + name, os.path.join(ROOT, PATHS[name]))
    mod = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mod)
    return mod


@pytest.mark.parametrize("name", PATHS)
def test_terminal_asks_for_enter(name, monkeypatch):
    asked = []
    monkeypatch.delenv("LABPER_CONTROL", raising=False)
    monkeypatch.setattr(builtins, "input", lambda p="": asked.append(p))
    mod = load(name)
    mod.wait_answer("관절 이동")
    assert asked == [mod.ASK]


def test_screen_asks_the_runner_and_never_goes_on_without_an_answer(monkeypatch):
    mod = load("labper")
    server = mod.control.ControlServer()
    monkeypatch.setenv("LABPER_CONTROL", server.path)
    monkeypatch.setattr(builtins, "input", lambda p="": pytest.fail("터미널에 물음"))
    result = []

    def ask():
        try:
            mod.wait_answer("관절 이동")
            result.append("이어서")
        except RuntimeError:
            result.append("오류")
    for act, want in ((server.resume, "이어서"), (server.close, "오류")):        # 통로가 끊기면 움직이지 않고 오류로 끝남
        t = threading.Thread(target=ask); t.start()
        end = time.time() + 3
        while server.waiting is None and time.time() < end:
            time.sleep(0.01)
        assert server.waiting == "관절 이동" and t.is_alive()
        act()
        t.join(3)
        assert result.pop() == want
        time.sleep(0.05)


def test_stop_place_is_shown_and_never_blocks_recovery():
    """멈춘 자리를 남김 (12-17). 못 읽어도 복구는 그대로 할 수 있게 빈 글"""
    from types import SimpleNamespace
    mod = load("labper")
    dr = SimpleNamespace(get_current_posx=lambda: ([611.0, 221.4, 98.25, 0, 0, 0], 2), get_current_posj=lambda: [1, 2, 3, 4, 5, 6])
    assert "Z 98.2" in mod.where(dr) and "관절 1.0 2.0" in mod.where(dr)
    for bad in (lambda: 0, lambda: None, lambda: (_ for _ in ()).throw(RuntimeError("답 없음"))):
        assert mod.where(SimpleNamespace(get_current_posx=bad, get_current_posj=bad)) == ""
