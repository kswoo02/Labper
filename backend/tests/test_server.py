"""서버 상태 흐름: 시작 -> 실행 노드에 명령 -> 진행 -> 끝. 로봇·ROS 없이 가짜 드라이버로."""
import os
import sys

import pytest

sys.path.insert(0, os.path.join(os.path.dirname(__file__), "..", "app"))
import server  # noqa: E402


class Fake:
    name = "가짜"

    def __init__(self):
        self.sent, self.runner, self.stopped, self.resumed = [], {"state": "idle"}, 0, 0

    def joints(self):
        return None

    def start_process(self, rid, parts, goals):
        self.sent.append((rid, parts, dict(goals)))

    def runner_status(self):
        return self.runner

    def stop(self):
        self.stopped += 1

    def estop(self):                       # 비상정지: 정지에 더해 서보도 끈다 (DsrDriver.estop)
        self.stop()

    states = []                            # robot_state() 가 차례로 돌려줄 로봇 상태 번호

    def robot_state(self):
        return self.states.pop(0) if self.states else 1

    released = ()

    def release(self, state):
        self.released = (*self.released, state)

    def resume(self):
        self.resumed += 1


@pytest.fixture
def app(monkeypatch):
    l = server.Labper(lambda: None)
    l.driver, l.state = Fake(), "ready"
    l.picked = ["a", "b"]                  # 사람이 A·B 를 고른 상태 (처음 상태는 test_no_cup_is_picked_at_first)
    return l


def test_alarm_in_snapshot(app):
    """컨트롤러 알람이 있으면 화면용 snapshot 에 코드·설명이 실리고, 없으면 None"""
    assert app.snapshot()["alarm"] is None
    app.driver.alarm = lambda: {"id": 1.0, "level": "오류", "group": 2, "code": 1908, "text": "속도 이상"}
    a = app.snapshot()["alarm"]
    assert (a["level"], a["code"], a["text"]) == ("오류", 1908, "속도 이상")


def report(app, state, result="", phase="", message="", rid=None, wait=None):
    app.driver.runner = {"state": state, "id": rid or app.run_id, "result": result, "phase": phase, "message": message,
                         "waiting": wait is not None, "wait_what": wait or ""}
    app.follow_run()


def test_start_sends_parts_and_follows_progress(app):
    app.handle({"type": "start"})
    assert app.state == "running"
    assert app.driver.sent == [(app.run_id, ["open", "pour", "lid", "shake", "hand"], {"a": 50, "b": 50})]   # 닦기는 따로 (12-17)
    report(app, "running", phase="check_2 A 위로")
    assert (app.current, app.done) == (0, 0)
    report(app, "running", phase="open 뚜껑 열고 내려놓기")
    assert (app.current, app.done) == (1, 1)
    report(app, "running", phase="9 붓기 위치로")
    assert (app.current, app.done) == (2, 2)
    report(app, "running", phase="lid_3 이동")
    assert (app.current, app.done) == (3, 3)
    report(app, "running", phase="shake_2 흔들기")
    assert (app.current, app.done) == (4, 4)
    report(app, "running", phase="handover 이제 통을 잡고 위로 들어 올리세요")
    assert (app.current, app.done) == (5, 5)
    report(app, "idle", result="완료")
    assert (app.state, app.current, app.done, app.message) == ("ready", -1, 6, "혼합 완료")


def test_follows_a_run_started_from_hmi(app):
    """HMI(터미널)에서 시작한 실행도 웹이 따라간다: 동작 중 표시, 단계, 복구 대기, 끝 결과 (12-18 사용자: HMI 에서 켰는데 동기화 안 됨)"""
    assert app.state == "ready"
    report(app, "running", phase="", rid="hmi-1")                 # 단계 이름이 오기 전에는 아직 따라가지 않는다
    assert app.state == "ready"
    report(app, "running", phase="9 붓기 위치로", rid="hmi-1")
    assert (app.state, app.run_id, app.current, app.done) == ("running", "hmi-1", 2, 2)
    assert app.driver.sent == []                                  # 웹이 시작을 보낸 것은 아님
    report(app, "running", phase="lid_3 이동", rid="hmi-1", wait="충돌")
    assert app.snapshot()["waiting"] is True
    report(app, "running", phase="lid_3 이동", rid="hmi-1")
    report(app, "idle", result="완료", rid="hmi-1")
    assert (app.state, app.message) == ("ready", "혼합 완료")


def test_hmi_run_that_errors_shows_error_and_restart(app):
    report(app, "running", phase="handover 통을 잡고", rid="hmi-2")
    assert (app.state, app.current) == ("running", 5)
    report(app, "idle", result="오류", phase="handover 통을 잡고", rid="hmi-2")
    assert app.state == "error"
    assert app.snapshot()["restart"] == ["hand"]


def test_hmi_wipe_run_is_followed_as_wipe(app):
    report(app, "running", phase="wipe_5 [1] 문지르기", rid="hmi-3")
    assert app.state == "running" and [s["action"] for s in app.steps] == ["wipe"] and app.current == 0


def test_old_finished_run_is_not_followed(app):
    """끝난 실행(idle)이나 오류 화면 중에는 새로 따라가지 않는다"""
    report(app, "idle", result="완료", phase="wipe_5 끝", rid="hmi-4")
    assert app.state == "ready"
    app.state = "error"
    report(app, "running", phase="9 붓기 위치로", rid="hmi-5")
    assert app.state == "error"


def test_wipe_button_runs_only_wipe(app):
    """12-17 사용자: 바닥 닦기는 '혼합 시작' 에서 빼고 따로 버튼으로. 컵을 안 골라도 됨, 끝나면 화면은 다시 혼합 단계"""
    app.picked = []
    app.handle({"type": "wipe"})
    assert app.state == "running" and app.driver.sent == [(app.run_id, ["wipe"], {})]
    assert [s["action"] for s in app.snapshot()["steps"]] == ["wipe"]
    report(app, "running", phase="wipe_5 [1] 문지르기 (점 7 개)")
    assert (app.current, app.done) == (0, 0)
    report(app, "idle", result="완료")
    assert (app.state, app.done, app.message) == ("ready", 1, "바닥 닦기 완료")
    app.handle({"type": "reset"})
    assert [s["action"] for s in app.steps] == ["check", "open", "pour", "lid", "shake", "hand"] and app.done == 0


def test_wipe_button_is_ignored_while_running(app):
    app.handle({"type": "start"})
    app.handle({"type": "wipe"})
    assert len(app.driver.sent) == 1


def test_restart_after_wipe_stopped_is_wipe_only(app):
    app.driver.runner = {"state": "idle", "id": "x", "result": "중단", "phase": "wipe_5 [1] 문지르기", "message": ""}
    assert app.snapshot()["restart"] == ["wipe"]


def test_goals_are_set_from_screen_and_bad_values_ignored(app):
    app.handle({"type": "set", "goals": {"a": 90}})
    assert app.goals == {"a": 90.0, "b": 50, "c": 50}
    app.handle({"type": "set", "goals": {"b": 999}})
    app.handle({"type": "set", "goals": {"b": "abc"}})
    assert app.goals == {"a": 90.0, "b": 50, "c": 50}
    app.handle({"type": "start"})
    assert app.driver.sent[-1][2] == {"a": 90.0, "b": 50}
    app.handle({"type": "set", "goals": {"a": 50}})         # 동작 중에는 바꾸지 않음
    assert app.goals["a"] == 90.0


def test_no_cup_is_picked_at_first(app):
    """처음에는 아무 컵도 안 골라져 있고, 두 개를 눌러야 시작된다. 다 끝난 뒤 초기화하면 다시 비워진다"""
    assert server.Labper(lambda: None).snapshot()["picked"] == []
    for picked in ([], ["b"]):
        app.handle({"type": "set", "picked": picked})
        assert app.picked == picked
        app.handle({"type": "start"})
        assert app.driver.sent == [] and app.state == "ready"
    app.handle({"type": "set", "picked": ["b", "a"]})
    app.handle({"type": "start"})
    assert app.driver.sent[0][2] == {"a": 50, "b": 50}
    report(app, "idle", "완료")
    assert app.picked == ["a", "b"]
    app.handle({"type": "reset"})
    assert app.picked == []


def test_two_of_three_cups_are_picked_and_only_those_are_sent(app):
    assert app.snapshot()["picked"] == ["a", "b"]
    app.handle({"type": "set", "picked": ["c", "a"], "goals": {"c": 60}})
    assert app.snapshot()["picked"] == ["a", "c"]                       # 붓는 순서대로
    for bad in (["a", "a"], ["a", "b", "c"], ["a", "d"], "ab", [["a"], "b"], None):
        app.handle({"type": "set", "picked": bad})
        assert app.picked == ["a", "c"]
    app.handle({"type": "start"})
    assert app.driver.sent[-1][2:] == ({"a": 50, "c": 60},)


def test_cup_weight_is_not_asked_or_sent(app):
    """컵 무게는 웹에서 받지도 로봇에 보내지도 않는다 (로봇이 든 직후 잰 값을 씀)"""
    snap = app.snapshot()
    assert "cups" not in snap and "cup_g" not in snap
    app.handle({"type": "set", "cups": {"a": 150}})            # 옛 화면이 보내도 무시
    app.handle({"type": "start"})
    assert app.driver.sent[-1][2:] == ({"a": 50, "b": 50},)


def test_start_needs_the_runner(app):
    app.driver.runner = None
    app.handle({"type": "start"})
    assert app.state == "ready" and app.driver.sent == []
    assert app.snapshot()["runner"] is False


def test_failure_and_refusal_show_a_short_text(app):
    for result, shown in (("오류", "오류"), ("거부", "이유"), ("중단", "중단")):
        app.state = "ready"
        app.handle({"type": "start"})
        report(app, "idle", result=result, message="이유")
        assert app.state == "error" and shown in app.message          # 거부는 짧은 이유 그대로, 오류·중단은 짧은 고정 문구
        assert "이유" not in app.message or result == "거부"             # 실행 노드의 마지막 출력은 화면에 안 나온다


LONG = ("오류로 멈춤: 그리퍼가 무언가를 잡고 있음: 이대로 시작하면 벌리면서 떨어뜨림. 손으로 통을 받치고 key_move 로 그리퍼를 연 뒤, 통을 (1,3) 에 놓고 다시 실행 / "
        "!! 정지를 확인하지 못함: 비상정지 버튼을 누르세요 !! / 기록: full_runs.csv (전체 4.58 s) / 다시 할 때: ros2 run labper full_process part=hand / "
        "기록: /home/ms-06/ws_cobot_pjt/R_D2/labper/run_logs/x.log / [ros2run]: Process exited with failure 1")


def test_long_runner_output_is_not_shown_on_the_screen(app, capsys):
    app.state = "ready"
    app.handle({"type": "start"})
    report(app, "idle", result="오류", message=LONG)
    assert app.state == "error"
    for bad in ("key_move", "full_runs.csv", "ros2", "/home/", "Process exited", "(1,3)"):
        assert bad not in app.message                               # 내부 말·경로·명령은 화면에 없음
    assert len(app.message) <= 40
    assert "그리퍼가 물건을 잡고 있습니다" in app.message and "비상정지" in app.message      # 안전과 관계된 것은 짧게라도 남음
    assert "key_move" in capsys.readouterr().out                    # 자세한 것은 서버 로그에


def test_plain_stop_and_error_have_short_fixed_texts(app):
    for result, text in (("중단", "작업을 중단했습니다"), ("오류", "작업이 오류로 멈췄습니다")):
        app.state = "ready"
        app.handle({"type": "start"})
        report(app, "idle", result=result, message="[ros2run]: Process exited with failure 1")
        assert app.message == text


def test_refusal_for_unknown_part_tells_to_update_without_internal_names(app):
    app.state = "ready"
    app.handle({"type": "start"})
    report(app, "idle", result="거부", message="알 수 없는 부분: ['open', 'hand']")
    assert app.state == "error" and "업데이트" in app.message and "open" not in app.message


def press_estop(app, states=(3,)):
    """비상정지를 누르고, 로봇 상태 확인(service)이 states 를 차례로 돌려주게 해서 바로 돌린다 (확인 스레드는 막아 둠)."""
    app.driver.states = list(states)
    app._verify_estop, real = (lambda *a, **k: None), app._verify_estop
    app.handle({"type": "estop"})
    del app._verify_estop
    server.Labper._verify_estop(app, tries=len(states), gap=0)


def test_estop_stops_and_stays_locked(app):
    app.handle({"type": "start"})
    press_estop(app)
    assert app.driver.stopped == 1
    report(app, "idle", result="중단")
    assert app.state == "estop"


def test_reset_waits_until_the_run_has_ended(app):
    app.handle({"type": "start"})
    press_estop(app)
    report(app, "running")
    app.handle({"type": "reset"})
    assert app.state == "estop"                       # 아직 도는 중이면 풀지 않는다
    report(app, "idle", result="중단")
    assert app.handle({"type": "reset"}).text == server.RELEASE_FIRST      # 서보가 꺼진 채 '준비 완료' 로 보이지 않게 (12-19)
    assert app.state == "estop"
    release(app)
    assert app.state == "ready"


def release(app, states=(1,)):
    """'비상정지 해제' 를 누르고 로봇 상태가 states 차례로 바뀐 것처럼 바로 돌린다"""
    app.driver.states = list(states)
    app._do_release = lambda was: None
    refused = app.handle({"type": "release"})
    del app._do_release
    if not refused:
        app._do_release(app.robot_state, tries=len(states), gap=0)
    return refused


def test_release_turns_the_servo_on_then_restart_is_a_separate_press(app):
    app.handle({"type": "start"})
    press_estop(app)
    report(app, "idle", result="중단", phase="lid_3 이동")
    assert app.snapshot()["can_release"] and app.snapshot()["robot"]["stopped"]
    assert app.handle({"type": "restart"}) and len(app.driver.sent) == 1        # 풀기 전에는 이어서 안 됨
    assert release(app, (3, 1)) is None
    s = app.snapshot()
    assert app.driver.released == (3,) and s["state"] == "ready" and s["restart"] == ["lid", "shake", "hand"] and not s["can_release"]
    assert len(app.driver.sent) == 1                                            # 푸는 것만으로는 안 움직임
    app.handle({"type": "restart"})
    assert len(app.driver.sent) == 2


def test_release_is_refused_while_the_job_runs_or_the_pendant_button_is_down(app):
    app.handle({"type": "start"})
    press_estop(app)
    report(app, "running")
    assert release(app).text == "실행이 아직 끝나지 않았습니다"
    report(app, "idle", result="중단")
    app._saw_robot_state(6)
    assert "펜던트" in release(app).text and app.driver.released == ()


def test_failed_release_stays_stopped(app):
    press_estop(app)
    release(app, (3, 3))
    assert app.state == "estop" and "풀지 못했습니다" in app.message and app.snapshot()["can_release"]
    app.driver.release = lambda state: 1 / 0
    release(app, (3,))
    assert app.state == "estop" and not app.releasing


def test_estop_pressed_again_while_releasing_wins(app):
    press_estop(app)
    app._do_release = lambda was: None
    app.handle({"type": "release"})
    del app._do_release
    app.estop_pending = True                                  # 풀기를 보내기 직전에 다시 누름
    app._do_release(3, tries=1, gap=0)
    assert app.driver.released == () and app.state == "estop" and not app.releasing


def test_screen_follows_the_robot_when_stopped_or_released_elsewhere(app):
    app._saw_robot_state(3)                                   # HMI·펜던트에서 서보가 꺼짐
    assert app.state == "estop" and not app.snapshot()["robot_ready"]
    assert app.handle({"type": "start"}) and app.driver.sent == []
    app._saw_robot_state(1)                                   # HMI 에서 풂
    assert app.state == "ready" and app.snapshot()["robot_ready"]
    app._saw_robot_state(2)                                   # 다른 쪽에서 움직이는 중
    assert "대기 상태" in app.handle({"type": "wipe"}).text and app.driver.sent == []
    app._saw_robot_state(None)
    assert app.state == "disconnected"


def test_error_message_stays_and_release_is_offered_when_the_servo_is_off(app):
    app._set("error", "작업이 오류로 멈췄습니다")
    app._saw_robot_state(3)
    s = app.snapshot()
    assert s["state"] == "error" and s["message"] == "작업이 오류로 멈췄습니다" and s["can_release"] and not s["robot_ready"]
    release(app)
    assert app.state == "ready"


def test_silent_runner_is_reported_and_stop_sent(app, monkeypatch):
    app.handle({"type": "start"})
    app.started_at -= server.ACK_TIMEOUT_S + 1        # 시작 명령에 답이 없음
    app.follow_run()
    assert app.state == "error" and app.driver.stopped == 1
    app.state = "ready"
    app.handle({"type": "start"})
    report(app, "running")
    app.driver.runner = None                          # 도중에 신호가 끊김
    app.follow_run()
    assert app.state == "error" and "멈췄는지" in app.message


def test_run_returns_to_running_when_signal_comes_back(app):
    app.handle({"type": "start"})
    report(app, "running", phase="lid_3 내려감")
    saved = app.driver.runner
    app.driver.runner = None
    app.follow_run()
    assert app.state == "error"
    app.follow_run()
    assert app.state == "error"                       # 아직 신호 없음
    app.driver.runner = saved                         # 같은 실행의 신호가 다시 옴
    app.follow_run()
    assert app.state == "running" and not app.signal_lost
    report(app, "idle", result="완료")
    app.follow_run()
    assert app.state == "ready"


def test_resume_is_sent_only_while_the_run_waits_for_recovery(app):
    app.handle({"type": "start"})
    report(app, "running", phase="3 이동")
    app.handle({"type": "resume"})
    assert app.driver.resumed == 0 and not app.snapshot()["waiting"]          # 멈춘 것이 아니면 눌러 둔 것이 다음 멈춤을 풀지 않게
    report(app, "running", phase="3 이동", wait="관절 이동")
    snap = app.snapshot()
    assert snap["waiting"] and snap["wait_what"] == "관절 이동" and app.state == "running"
    app.handle({"type": "resume"})
    assert app.driver.resumed == 1
    app.state = "ready"
    app.handle({"type": "resume"})
    assert app.driver.resumed == 1                                              # 실행 중이 아니면 보내지 않음


def test_web_start_lets_the_runner_wait_for_recovery_instead_of_ending(monkeypatch):
    import json
    sent = []
    d = server.DsrDriver.__new__(server.DsrDriver)
    d._send = sent.append
    d.start_process("r1", ["open"], {"a": 100})
    d._runner = {"state": "running", "id": "r1"}
    d.resume()
    assert sent == [{"type": "start", "id": "r1", "parts": ["open"], "a": 100, "resume": True}, {"type": "resume", "id": "r1"}]


def test_restart_continues_from_the_part_where_the_last_run_stopped(app):
    app.driver.runner = {"state": "idle", "id": "x", "result": "중단", "phase": "lid_3 이동", "message": ""}
    assert app.snapshot()["restart"] == ["lid", "shake", "hand"]
    app.handle({"type": "restart"})
    assert app.state == "running" and app.driver.sent[-1][1] == ["lid", "shake", "hand"]
    assert app.done == 3                                                   # 열기·붓기까지는 한 것으로 봄 (통 확인·열기·붓기)


def test_restart_is_not_offered_when_there_is_nothing_to_continue(app):
    for st in ({"state": "idle", "result": "완료", "phase": "shake_2 흔들기"},          # 끝까지 했음
               {"state": "idle", "result": "오류", "phase": "check_2 A 위로"},           # 시작 전에 멈춤: 처음부터 해야 함
               {"state": "running", "result": "", "phase": "lid_3 이동"},                # 아직 도는 중
               None):
        app.driver.runner = st
        assert app.snapshot()["restart"] == []
        app.handle({"type": "restart"})
    assert app.driver.sent == [] and app.state == "ready"


def test_restart_is_not_offered_after_pour_because_it_would_pour_twice(app):
    app.handle({"type": "start"})
    app.driver.runner = {"state": "idle", "id": app.run_id, "result": "중단", "phase": "9 붓기 위치로", "message": ""}
    app.follow_run()
    assert app.snapshot()["restart"] == [] and "통을 비우고 새로 시작" in app.snapshot()["message"]
    app.handle({"type": "restart"})
    assert len(app.driver.sent) == 1


def test_restart_needs_the_runner_idle(app, monkeypatch):
    app.driver.runner = {"state": "idle", "result": "오류", "phase": "lid_3 이동"}
    assert app.snapshot()["restart"] == ["lid", "shake", "hand"]
    monkeypatch.setattr(app.signals, "external", lambda: {"program": "full_process"})        # 다른 작업이 로봇을 움직이는 중
    assert app.snapshot()["restart"] == []


def test_estop_also_servo_offs_the_robot():
    d = server.DsrDriver.__new__(server.DsrDriver)
    calls = []
    d._connected = True
    d._send = lambda cmd: calls.append(("cmd", cmd["type"]))
    Svc = lambda name: type("C", (), {"service_is_ready": lambda s: True, "call_async": lambda s, r: calls.append((name, r.stop_type if hasattr(r, "stop_type") else r.stop_mode))})()
    d._stop_cli, d._servo_off_cli = Svc("stop"), Svc("servo_off")
    d._MoveStop = type("M", (), {"Request": staticmethod(lambda: type("R", (), {})())})
    d._ServoOff = type("S", (), {"Request": staticmethod(lambda: type("R", (), {})())})
    d.estop()
    assert [c[0] for c in calls] == ["cmd", "stop", "servo_off"]            # 프로그램 중단 -> 정지 -> 서보 끄기 순서


def test_stop_and_servo_off_use_the_dsr_controller2_names():
    import robot
    assert robot.STOP_SRV == "dsr_controller2/motion/move_stop" and robot.SERVO_OFF_SRV == "dsr_controller2/system/servo_off"


def test_estop_changes_state_only_after_the_robot_stop_is_confirmed(app):
    app.handle({"type": "start"})
    app.driver.states = [1, 3]                       # 처음엔 아직 대기(1), 다음엔 서보 꺼짐(3)
    app._verify_estop = lambda *a, **k: None
    app.handle({"type": "estop"})
    snap = app.snapshot()
    assert snap["state"] == "running" and snap["estop_pending"] and "확인하는 중" in snap["message"]   # 확인되기 전에는 바꾸지 않음
    report(app, "idle", result="중단")
    app.follow_run()
    assert app.state == "running"                    # 확인 중에는 실행 노드 보고가 상태를 덮지 않음
    del app._verify_estop
    server.Labper._verify_estop(app, tries=4, gap=0)
    snap = app.snapshot()
    assert snap["state"] == "estop" and not snap["estop_pending"]
    assert snap["robot"] == {"state": 3, "name": "서보 꺼짐", "stopped": True} and "서보 꺼짐" in snap["message"]


def test_estop_unconfirmed_becomes_an_error_that_blocks_start(app):
    press_estop(app, states=(1, 1, 1))               # 계속 대기 상태: 멈추지 않음
    assert app.state == "error" and not app.estop_pending and "확인하지 못했습니다" in app.message and "대기" in app.message
    app.driver.stopped = 0
    app.handle({"type": "start"})
    assert app.driver.stopped == 0 and app.state == "error"          # 시작 안 됨


def test_estop_when_the_controller_does_not_answer(app):
    press_estop(app, states=(None, None))
    assert app.state == "error" and "답하지 않음" in app.message


def test_slow_connect_shows_short_message_and_logs_step(capsys):
    class Slow(Fake):
        connect_step = "로봇 상태 묻기 (get_robot_state)"
    app = server.Labper(lambda: Slow()) if hasattr(server, "Labper") else None
    if app is None:
        pytest.skip("Labper 이름이 다름")
    app.driver = Slow()
    app._set("connecting", "로봇에 연결하는 중")
    app._connect_slow()
    assert app.state == "connecting" and app.message == "로봇이 응답하지 않습니다"      # 화면에는 짧은 말만
    assert "로봇 상태 묻기" in capsys.readouterr().out                                # 자세한 단계는 서버 로그에


# ---- 12-17: 명령 처리를 안전하게 (잘못된 글, 오류, 동시에 오는 명령) ----
@pytest.mark.parametrize("text", ["not json", "[1, 2]", "42", '"start"', "{}", '{"type": 3}', None])
def test_bad_screen_messages_are_dropped_without_error(text, capsys):
    assert server.Labper.parse_command(text) is None
    assert "버림" in capsys.readouterr().out


def test_good_screen_message_is_parsed():
    assert server.Labper.parse_command('{"type": "start"}') == {"type": "start"}


def test_command_error_is_logged_and_does_not_escape(app, capsys):
    app.driver.start_process = lambda *a, **k: (_ for _ in ()).throw(RuntimeError("보내지 못함"))
    app.run_command({"type": "start"})                     # 예외가 밖으로 나가면 화면 연결이 끊김
    assert "명령 처리 중 오류" in capsys.readouterr().out


def test_two_starts_at_once_send_only_one(app):
    import threading
    app.driver.runner = {"state": "idle"}
    ts = [threading.Thread(target=app.run_command, args=({"type": "start"},)) for _ in range(8)]
    [t.start() for t in ts]
    [t.join() for t in ts]
    assert len(app.driver.sent) == 1 and app.state == "running"


def test_follow_run_cannot_undo_estop_while_it_is_being_confirmed(app):
    """비상정지를 누른 뒤 확인 중에 follow_run 이 돌아도 상태를 running/error 로 바꾸지 않는다."""
    app._start()
    app.driver.runner = {"state": "running", "id": app.run_id, "phase": "open ..."}
    app.follow_run()
    app._estop()
    assert app.estop_pending
    app.driver.runner = {"state": "idle"}                  # 실행 노드 신호가 사라진 상황
    app.follow_run()
    assert app.state == "running" and app.estop_pending     # 건드리지 않음 (확인이 끝나면 estop 으로 바뀜)


def test_snapshot_and_state_changes_from_threads_do_not_crash(app):
    import threading, time
    stop = threading.Event()
    errs = []

    def reader():
        while not stop.is_set():
            try:
                app.snapshot()
            except Exception as e:                           # noqa: BLE001
                errs.append(e)
            time.sleep(0.001)

    t = threading.Thread(target=reader); t.start()
    for i in range(100):
        app.handle({"type": "set", "goals": {"a": 20 + i % 50}})
        app.follow_run()
    stop.set(); t.join()
    assert not errs
