"""상주 실행기: 작업이 끝나면 새로 띄운 것과 같은 상태로 돌아가야 한다 (실제 full_fast 코드에 로봇 동작만 가짜)"""
import builtins
import copy
import importlib

import pytest

pytest.importorskip("rclpy")
from labper import cup_pour, full_fast, full_process, job_worker, lid_open, link, pour_move, robot_common, run_log, run_signal, shake_move, speeds, wipe_move  # noqa: E402

MODULES = [importlib.import_module("labper." + n) for n in job_worker.PARTS]


@pytest.fixture
def worker(monkeypatch, tmp_path):
    monkeypatch.setenv("LABPER_RECORD", "0")
    monkeypatch.setattr(run_log, "LOG_DIR", str(tmp_path))
    monkeypatch.setattr(pour_move, "LOG_DIR", str(tmp_path))
    monkeypatch.setattr(robot_common, "LOG_DIR", str(tmp_path))      # append_csv 가 보는 곳
    monkeypatch.setattr(full_process, "LID_FILE", str(tmp_path / "lid.txt"))
    monkeypatch.setattr(full_process, "append_csv", lambda *a: None)
    monkeypatch.setattr(full_process, "HAND_WAIT", 0)
    monkeypatch.setattr(full_process, "resident_node", object())       # 지우려 하면 AttributeError
    stopped = []
    monkeypatch.setattr(full_process, "stop_robot", lambda node: stopped.append(node))
    monkeypatch.setattr(cup_pour, "check_start", lambda node: None)
    seen = []

    def part(name, boom=None):
        def run(node, auto, log, *a, **kw):
            seen.append((name, speeds.POUR.VEL_J, speeds.SHAKE.FREE_J, kw.get("check_jump"), list(full_process.lid_at), dict(lid_open.BODIES)))
            cup_pour.DIP, link._checked = 99.0, True                 # 작업이 바꾸는 값 흉내
            shake_move.BOTTLES.append([1.0, 2.0])
            wipe_move.BOTTLES[(9, 9)] = (0.0, 0.0)
            with cup_pour.full_coords():
                if boom:
                    raise boom
        return run
    parts = dict(full_process.PARTS)
    monkeypatch.setitem(full_process.PARTS, "lid", (*parts["lid"][:2], part("lid"), lambda *a: None))
    monkeypatch.setitem(full_process.PARTS, "open", (*parts["open"][:2], lambda n, a, lg, **k: lid_open_like(part, n, a, lg), lambda *a: None))
    monkeypatch.setitem(full_process.PARTS, "pour", (*parts["pour"][:3], lambda *a: None))
    state = {"boom": None}
    monkeypatch.setattr(cup_pour, "run_full", lambda node, auto, log, goals, **kw: part("pour", state["boom"])(node, auto, log, **kw))
    stopper = job_worker.Stopper.__new__(job_worker.Stopper)
    stopper.active = False

    def go(*args, boom=None):
        state["boom"] = boom
        return job_worker.run_job(full_fast.logged, ["nonstop", "nocheck", *args], stopper, lambda: False)
    return go, seen, stopped, tmp_path


def lid_open_like(part, *a):
    lid_open.BODIES = {}
    part("open")(*a)


def plain_globals():
    return {f"{m.__name__}.{n}": copy.deepcopy(v) for m in MODULES for n, v in vars(m).items()
            if not n.startswith("__") and job_worker.plain(v)}


@pytest.mark.parametrize("boom", [None, KeyboardInterrupt(), RuntimeError("고장"), SystemExit("그만")])
def test_every_setting_is_back_after_a_job(worker, boom):
    go, seen, stopped, folder = worker
    state = job_worker.State(MODULES)
    before, ask, shared = plain_globals(), builtins.input, shake_move.BOTTLES
    code, tail = go("part=open,pour,lid", "a=50", "c=50", boom=boom)
    assert (code == 0) == (boom is None), tail
    assert state.changed()                                            # 실제로 바뀌었어야 시험이 됨
    state.restore()
    assert plain_globals() == before and not state.changed()
    assert builtins.input is ask and shake_move.BOTTLES is shared
    first = list(seen)
    seen.clear()
    code, _ = go("part=open,pour,lid", "a=50", "c=50")                # 앞 작업이 어떻게 끝났든 다음 작업은 처음과 같은 값으로
    state.restore()
    assert code == 0 and seen[:len(first)] == first and len(seen) == 3
    assert len(stopped) == (1 if isinstance(boom, (KeyboardInterrupt, RuntimeError)) else 0)
    assert run_signal._current is None
    runs = (folder / "all_runs.log").read_text(encoding="utf-8").splitlines()
    assert len(runs) == 2 and all("full_fast nonstop nocheck part=open,pour,lid a=50 c=50 |" in x for x in runs)


def test_c_cup_setting_does_not_reach_the_next_job(worker):
    go, seen, *_ = worker
    state = job_worker.State(MODULES)
    go("part=pour", "c=50")
    state.restore()
    go("part=pour", "a=50")
    state.restore()
    assert [x[3] for x in seen] == [False, True]


def test_bad_option_is_told_and_keeps_the_worker(worker):
    go, *_ = worker
    state = job_worker.State(MODULES)
    code, tail = go("part=pour", "a=999")
    state.restore()
    assert code == 1 and any("10~150" in x for x in tail)


def test_only_one_interrupt_reaches_a_job():
    stopper = job_worker.Stopper.__new__(job_worker.Stopper)
    stopper.active = False
    stopper._on()                                                     # 쉬는 중: 무시
    stopper.active = True
    with pytest.raises(KeyboardInterrupt):
        stopper._on()
    stopper._on()                                                     # 로봇을 멈추는 중: 무시


def test_things_made_on_the_node_are_removed_after_a_job():
    class Node:
        clients, publishers, subscriptions, timers = ["a"], [], [], []

        def destroy_client(self, x):
            self.clients = [c for c in self.clients if c is not x]
    n = Node()
    keep = job_worker.NodeKeep(n)
    n.clients = ["a", "b"]
    keep.restore()
    assert n.clients == ["a"]
