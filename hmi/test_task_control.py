"""작업 제어(시작·중단·이어서)와 HMI 로그 파일. ROS·Qt 없이 돈다."""
import os
from datetime import datetime

from log_store import LogFile
from task_control import TaskState

IDLE = {"state": "idle", "id": "", "result": "", "message": "", "phase": "", "waiting": False, "wait_what": ""}
RUN = dict(IDLE, state="running", id="a")
WAIT = dict(RUN, waiting=True, wait_what="관절 이동")


def state(status, now=100.0):
    t = TaskState()
    t.on_status(status, now)
    return t


def test_nothing_enabled_without_runner():
    t = TaskState()
    assert t.buttons(100.0, True, "STANDBY", ["pour"]) == {"start": False, "wipe": False, "stop": False, "resume": False, "restart": False}
    assert "실행 노드" in t.line(100.0)
    assert not any(state(RUN).buttons(200.0, True, "STANDBY", ["pour"]).values())   # 상태가 끊기면 다시 끔


def test_start_needs_unlock_standby_idle_and_parts():
    t = state(IDLE)
    assert t.buttons(100.0, True, "STANDBY", ["pour"])["start"]
    assert not t.buttons(100.0, False, "STANDBY", ["pour"])["start"]
    assert not t.buttons(100.0, True, "SAFE_STOP", ["pour"])["start"]
    assert not t.buttons(100.0, True, "STANDBY", [])["start"]
    assert not state(RUN).buttons(100.0, True, "STANDBY", ["pour"])["start"]


def test_stop_does_not_need_unlock():
    assert state(RUN).buttons(100.0, False, "MOVING", ["pour"])["stop"]


def test_resume_only_while_waiting_and_unlocked():
    assert not state(RUN).buttons(100.0, True, "SAFE_STOP", [])["resume"]
    assert state(WAIT).buttons(100.0, True, "SAFE_STOP", [])["resume"]
    assert not state(WAIT).buttons(100.0, False, "SAFE_STOP", [])["resume"]
    assert "관절 이동" in state(WAIT).line(100.0)


def test_events_on_change_only():
    t = state(IDLE)
    assert t.on_status(RUN, 101.0) == []
    ev = t.on_status(WAIT, 102.0)
    assert ev[0][0] == "ERROR" and "관절 이동" in ev[0][1]
    assert t.on_status(WAIT, 103.0) == []
    t.on_status(RUN, 104.0)
    done = t.on_status(dict(IDLE, id="a", result="완료"), 105.0)
    assert done == [("INFO", "작업 완료")]
    refused = t.on_status(dict(IDLE, id="b", result="거부", message="다른 작업이 도는 중"), 106.0)
    assert refused[0][0] == "WARN" and "다른 작업" in refused[0][1]


def test_first_status_reports_waiting_but_not_old_result():
    assert TaskState().on_status(dict(IDLE, id="x", result="오류"), 1.0) == []
    assert TaskState().on_status(WAIT, 1.0)[0][0] == "ERROR"


class Store:
    def __init__(self, fail=False):
        self.calls, self.fail = [], fail

    def put_log(self, path, timeout=30):
        if self.fail:
            raise RuntimeError("접속 실패")
        self.calls.append(path)


def test_log_file_appends_and_uploads_only_when_changed(tmp_path):
    f = LogFile(str(tmp_path), now=datetime(2026, 12, 14, 9, 0, 0))
    s = Store()
    assert f.upload(s) is False and not os.listdir(tmp_path)      # 쓴 것이 없으면 파일도 업로드도 없음
    f.write("WARN", "command", "서보 켜기", when=datetime(2026, 12, 14, 9, 1, 2))
    assert open(f.path, encoding="utf-8").read() == "2026-12-14 09:01:02\tWARN\tcommand\t서보 켜기\n"
    assert f.upload(s) is True
    assert s.calls == [f.path] and os.path.basename(f.path) == "hmi_20261214_090000.log"
    assert f.upload(s) is False and len(s.calls) == 1


def test_log_upload_failure_is_retried(tmp_path):
    f = LogFile(str(tmp_path))
    f.write("INFO", "event", "a")
    assert f.upload(Store(fail=True)) is False and f.error
    assert f.upload(Store()) is True and not f.error


def test_start_command_is_accepted_by_web_runner():
    import os, sys
    sys.path.append(os.path.join(os.path.dirname(__file__), "..", "labper", "src", "labper"))
    from labper.web_runner import Runner
    from task_control import PARTS, start_command
    every = [k for k, _ in PARTS]
    for parts, bottles in ((every, "AB"), (every[1:], "B"), (["lid", "shake"], "")):
        r = Runner(command=["sleep", "5"])
        r.on_command(start_command("t", parts, {"a": 100, "b": 150, "c": 20}, bottles))
        try:
            assert r.status()["result"] != "거부", r.status()["message"]
        finally:
            r.proc.kill()
    cmd = start_command("t", every[1:], {"a": 100, "b": 150}, "B")
    assert "a" not in cmd and cmd["b"] == 150 and cmd["resume"] is True


def test_restart_parts_start_from_the_part_that_ended():
    ended = lambda phase, result="중단": state(dict(IDLE, result=result, phase=phase)).restart_parts()
    assert ended("open 뚜껑 열고 내려놓기") == ["open", "pour", "lid", "shake", "hand"]      # 닦기는 따로 (웹과 같게, 12-18 사용자)
    assert ended("7 그 자리에서 240 mm 들기, 무게 재기", "오류") == []      # 이어 하면 두 번 붓게 됨 (12-19)
    assert ended("lid_10 통 위로 이동") == ["lid", "shake", "hand"]
    assert ended("shake_3 올라가기") == ["shake", "hand"]
    assert ended("handover 건네는 자리로 내밀기") == ["hand"]
    assert ended("wipe_11 [2] 문지르기 (점 11 개)") == ["wipe"]
    assert ended("check_3 확인") == [] and ended("") == []
    assert ended("lid_1 위로", "완료") == []
    assert state(RUN).restart_parts() == []


def test_restart_button_needs_the_same_conditions_as_start():
    t = state(dict(IDLE, result="중단", phase="lid_2 x"))
    assert t.buttons(100.0, True, "STANDBY", ["pour"])["restart"]
    assert not t.buttons(100.0, False, "STANDBY", ["pour"])["restart"]
    assert not state(IDLE).buttons(100.0, True, "STANDBY", ["pour"])["restart"]


def test_start_command_sends_only_the_picked_cups_including_c():
    from task_control import start_command
    g = {"a": 10, "b": 20, "c": 30}
    cmd = start_command("t", ["pour"], g, "AC")
    assert cmd["a"] == 10 and cmd["c"] == 30 and "b" not in cmd


def test_failed_run_log_says_which_step_it_stopped_at():
    from task_control import TaskState
    t = TaskState()
    t.on_status({"state": "idle", "result": "", "id": "a"}, 0.0)
    t.on_status({"state": "running", "id": "w1", "phase": "6 붓기: 그 자리에서 기울이기"}, 1.0)
    out = t.on_status({"state": "idle", "id": "w1", "result": "오류", "message": "충돌 감지로 멈춤", "phase": "6 붓기: 그 자리에서 기울이기"}, 2.0)
    assert out == [("ERROR", "작업 오류: 충돌 감지로 멈춤 (멈춘 단계: 6 붓기: 그 자리에서 기울이기)")]


def test_run_tracker_logs_start_each_step_and_end_with_reason():
    import json
    from run_tracker import RunTracker
    r = RunTracker()
    send = lambda ev, phase="", **x: r.on_message(json.dumps({"run": "r1", "event": ev, "name": "full_process", "phase": phase, **x}), now=1.0)
    send("start"); send("alive", "3 A 잡기"); send("alive", "3 A 잡기"); send("alive", "6 붓기: 기울이기")
    send("end", result="오류")
    ev = r.take_events()
    assert ev[0] == ("INFO", "작업 시작: 전체 과정")
    assert sum(1 for l, t in ev if t.startswith("진행:")) == 2                     # 같은 단계의 되풀이 신호는 한 번만
    assert ev[-1][0] == "ERROR" and "작업 끝: 전체 과정 · 오류" in ev[-1][1] and "기울이기" in ev[-1][1]
    assert r.take_events() == []
    r.on_message(json.dumps({"run": "r2", "event": "start", "name": "key_move"}), now=1.0)     # 키 이동은 계속 신호를 내므로 로그에 안 남김
    assert r.take_events() == []
    r.on_message(json.dumps({"run": "r3", "event": "alive", "name": "full_process", "phase": "2 뚜껑"}), now=1.0)
    r.take_events(); r.snapshot(now=100.0)
    assert r.take_events()[0][0] == "WARN"                                         # 신호가 끊기면 경고


def test_stopped_while_pouring_tells_to_start_over():
    assert "통을 비우고 새로 시작" in state(dict(IDLE, result="오류", phase="9 붓기")).line(100.0)
    assert "지난 결과: 중단" in state(dict(IDLE, result="중단", phase="lid_2 x")).line(100.0)


def test_wipe_button_needs_no_cups_but_the_same_other_conditions():
    """바닥 닦기는 혼합 시작과 따로: 컵(부분 목록)이 없어도 되고, 잠금·대기 상태·작업 없음은 같다"""
    t = state(IDLE)
    assert t.buttons(100.0, True, "STANDBY", [])["wipe"]
    assert not t.buttons(100.0, False, "STANDBY", [])["wipe"]
    assert not t.buttons(100.0, True, "SAFE_STOP", [])["wipe"]
    assert not state(RUN).buttons(100.0, True, "STANDBY", [])["wipe"]


def test_mix_and_wipe_parts_are_separate():
    from task_control import MIX_PARTS, WIPE_PARTS
    assert [k for k, _ in MIX_PARTS] == ["open", "pour", "lid", "shake", "hand"]
    assert [k for k, _ in WIPE_PARTS] == ["wipe"]


def test_version_warning_once(monkeypatch):
    import task_control
    monkeypatch.setattr(task_control, "VERSION", "aaaa")
    t = TaskState()
    assert t.on_status(dict(IDLE, version="bbbb"), 1.0)[0][0] == "WARN"
    assert t.on_status(dict(IDLE, version="bbbb"), 2.0) == []
    assert TaskState().on_status(dict(IDLE, version="aaaa"), 1.0) == [] and TaskState().on_status(dict(IDLE), 1.0) == []
