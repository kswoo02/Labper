"""충돌 복구의 '계속하라는 답' 기다리기 (labper/collision.py, 12-14 rokey 를 labper 로 합침)."""
import builtins
import importlib.util
import os
import threading

import pytest

ROOT = os.path.join(os.path.dirname(__file__), "..", "..")
PATHS = {"labper": "labper/src/labper/labper/collision.py"}


def load(name):
    spec = importlib.util.spec_from_file_location("collision_" + name, os.path.join(ROOT, PATHS[name]))
    mod = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mod)
    return mod


@pytest.mark.parametrize("name", PATHS)
def test_terminal_asks_for_enter(name, monkeypatch):
    asked = []
    monkeypatch.delenv("LABPER_RESUME_FILE", raising=False)
    monkeypatch.setattr(builtins, "input", lambda p="": asked.append(p))
    mod = load(name)
    mod.wait_answer("관절 이동")
    assert asked == [mod.ASK]


@pytest.mark.parametrize("name", PATHS)
def test_screen_waits_for_the_file(name, tmp_path, monkeypatch, capsys):
    path = tmp_path / "resume"
    path.write_text("")                                  # 기다리기 전에 남아 있던 답은 치지 않음
    monkeypatch.setenv("LABPER_RESUME_FILE", str(path))
    t = threading.Timer(0.5, path.write_text, args=("",))
    t.start()
    mod = load(name)
    mod.wait_answer("관절 이동")
    assert not t.is_alive() or t.finished.is_set()
    assert not path.exists()
    assert "[RESUME_WAIT] 관절 이동" in capsys.readouterr().out


def test_stop_place_is_shown_and_never_blocks_recovery():
    """멈춘 자리를 남김 (12-17). 못 읽어도 복구는 그대로 할 수 있게 빈 글"""
    from types import SimpleNamespace
    mod = load("labper")
    dr = SimpleNamespace(get_current_posx=lambda: ([611.0, 221.4, 98.25, 0, 0, 0], 2), get_current_posj=lambda: [1, 2, 3, 4, 5, 6])
    assert "Z 98.2" in mod.where(dr) and "관절 1.0 2.0" in mod.where(dr)
    for bad in (lambda: 0, lambda: None, lambda: (_ for _ in ()).throw(RuntimeError("답 없음"))):
        assert mod.where(SimpleNamespace(get_current_posx=bad, get_current_posj=bad)) == ""
