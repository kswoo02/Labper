import alarm_text as at


def test_repeated_warning_is_written_once_then_summarised():
    c = at.Collapser(window=30, every=300)
    assert c.add("응답 없음", 0) == ["응답 없음"]
    assert [c.add("응답 없음", t) for t in (4, 8, 12)] == [[], [], []]
    assert c.flush(20) == []                                   # 아직 반복 중
    out = c.flush(50)
    assert len(out) == 1 and "3번 더" in out[0] and "12초" in out[0] and "응답 없음" in out[0]
    assert c.add("응답 없음", 60) == ["응답 없음"]              # 끝난 뒤 다시 나면 새로 적는다


def test_long_repetition_is_reported_periodically_and_on_close():
    c = at.Collapser(window=30, every=300)
    c.add("x", 0)
    got = [m for t in range(4, 400, 4) for m in c.add("x", t) + c.flush(t)]
    assert len(got) == 1 and "번 더" in got[0]
    assert len(c.flush_all()) == 1 and c.flush_all() == []


def test_context_names_job_robot_state_and_mode():
    assert at.context(("전체 과정 · 붓기", "7단계  들기"), "서보 꺼짐", "AUTO") == " [작업: 전체 과정 · 붓기 7단계  들기 | 로봇: 서보 꺼짐 | 자동]"
    assert at.context(None, "대기", "MANUAL") == " [작업: 없음 | 로봇: 대기 | 수동]"


def test_receive_loss_reason():
    assert "joint_states" in at.rx_reason(now=100, topic=95, posj=99, posx=99)
    r = at.rx_reason(now=100, topic=99.9, posj=90, posx=99)
    assert "get_current_posj" in r and "10초" in r and "get_current_posx" not in r
    assert at.rx_reason(now=100, topic=99.9, posj=99, posx=99) == ""


def test_worker_logs_when_a_command_is_taken_or_not_answered():
    import ros_worker
    w = ros_worker.RosWorker.__new__(ros_worker.RosWorker)
    logs = []
    w._log = lambda level, text, kind="event": logs.append((level, text))
    w._busy_changed = lambda: None
    w._state, w._pending = "STANDBY", [[0.0, "정지", False], [9.5, "일시정지", False]]
    w._check_pending(10.0)
    w._check_pending(11.0)                                      # 같은 명령은 한 번만 알림
    assert len(logs) == 1 and logs[0][0] == "ERROR" and "정지" in logs[0][1] and "답하지 않습니다" in logs[0][1]


def test_software_estop_stops_then_servo_offs_so_the_robot_really_stops():
    import ros_worker
    w = ros_worker.RosWorker.__new__(ros_worker.RosWorker)
    calls = []
    w._log = lambda level, text, kind="event": None
    w._send_jog_stop = lambda: None
    w._goal, w._state = "x", "STANDBY"
    w._call = lambda key, req, on_done=None, what=None: calls.append((key, what)) or True
    w.estop()
    assert [c[0] for c in calls] == ["stop", "servo_off"]                  # 정지 명령 다음에 서보 끄기 (순서대로 컨트롤러가 처리)
    assert w._goal is None


def test_estop_does_nothing_when_the_robot_is_already_stopped():
    import ros_worker
    w = ros_worker.RosWorker.__new__(ros_worker.RosWorker)
    calls, logs = [], []
    w._log = lambda level, text, kind="event": logs.append(text)
    w._send_jog_stop = lambda: None
    w._call = lambda key, req, on_done=None, what=None: calls.append(key) or True
    w._goal, w._state = None, "SAFE_OFF"
    w.estop()
    assert calls == [] and "이미 정지 상태" in logs[0]                   # 서보 꺼짐 뒤 또 눌러도 '컨트롤러가 거부' 가 나지 않게


def test_commands_hold_the_buttons_until_the_controller_answers():
    import ros_worker
    w = ros_worker.RosWorker.__new__(ros_worker.RosWorker)
    seen, logs = [], []
    w._log = lambda level, text, kind="event": logs.append(text)
    w._pending, w._state, w._mode = [], "STANDBY", "AUTO"
    w._busy_changed = lambda: seen.append(any(not x[2] for x in w._pending))

    class Fut:
        def __init__(self): self.cb = None
        def add_done_callback(self, cb): self.cb = cb
        def result(self): return type("R", (), {"success": True})()

    fut = Fut()
    w._clients = {"control": type("C", (), {"service_is_ready": lambda s: True, "call_async": lambda s, r: fut})()}
    assert w._call("control", object(), what="서보 켜기")
    assert seen == [True]                                   # 답을 기다리는 동안은 막힘
    fut.cb(fut)
    assert seen == [True, False] and any("받았습니다" in t for t in logs)
    w._call("control", object(), what="서보 켜기")
    w._check_pending(w._pending[0][0] + 4.0)                # 답이 영원히 없어도 3초 뒤에는 풀어 줌
    assert seen[-1] is False


def test_controller_info_is_not_called_an_error():
    import ros_worker
    w = ros_worker.RosWorker.__new__(ros_worker.RosWorker)
    logs = []
    w._log = lambda level, text, kind="event": logs.append((level, text))
    w._note = lambda key: None
    msg = lambda level, code: type("M", (), {"level": level, "group": 2, "code": code, "msg1": "x", "msg2": "", "msg3": ""})()
    w._on_error(msg(1, 3205))
    w._on_error(msg(3, 7060))
    assert logs[0][0] == "INFO" and "안내" in logs[0][1] and "특이점" in logs[0][1] and "오류" not in logs[0][1]
    assert logs[1] == ("ERROR", "컨트롤러 오류 (그룹 2, 코드 7060): x")
