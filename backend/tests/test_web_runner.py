"""로봇 노트북의 실행 노드(labper.web_runner) 로직. 진짜 프로세스를 띄우되 로봇 대신 가짜 스크립트를 쓴다."""
import os
import sys
import time

import pytest

sys.path.insert(0, os.path.join(os.path.dirname(__file__), "..", "..", "labper", "src", "labper"))
from labper.web_runner import Runner  # noqa: E402

HEAD = """
import os, sys, time
sys.path.insert(0, %r)
from labper import control, job_worker
""" % os.path.abspath(sys.path[0])

FAKE = HEAD + """
def job():
    print("args", *sys.argv[1:], "pid", os.getpid(), flush=True)
    try:
        if "part=lid" in sys.argv:
            input("확인 - Enter")                       # 답할 터미널이 없으면 EOFError
        if "part=shake" in sys.argv:                    # 중단을 듣지 않고 굳은 프로그램
            while True:
                try: time.sleep(60)
                except KeyboardInterrupt: pass
        if "part=wipe" in sys.argv:
            os._exit(3)
        for _ in range(int(os.environ.get("FAKE_TICKS", "3"))):
            time.sleep(0.1)
    except KeyboardInterrupt:
        time.sleep(0.3); print("정지 처리함", flush=True); sys.exit(1)
    except EOFError:
        print("확인이 필요해 멈춤", flush=True); sys.exit(1)
job_worker.serve(job)
"""


@pytest.fixture(autouse=True)
def close_runners(monkeypatch):
    made = []
    real = Runner.__init__
    monkeypatch.setattr(Runner, "__init__", lambda self, *a: (real(self, *a), made.append(self))[0])
    yield
    for r in made:
        r.close()
        assert r.proc is None


def make(tmp_path, ticks=3, monkeypatch=None):
    script = tmp_path / "fake.py"
    script.write_text(FAKE, encoding="utf-8")
    if monkeypatch:
        monkeypatch.setenv("FAKE_TICKS", str(ticks))
    return Runner([sys.executable, "-u", str(script)])


def wait_idle(r, seconds=5.0):
    end = time.time() + seconds
    while time.time() < end:
        r.poll()
        if r.status()["state"] == "idle":
            return r.status()
        time.sleep(0.05)
    raise AssertionError("끝나지 않음")


def start(r, parts=("open", "pour"), rid="a", **goals):
    r.on_command({"type": "start", "id": rid, "parts": list(parts), **({"a": 120, "b": 80} if goals == {} else goals)})


def test_start_passes_parts_and_reports_done(tmp_path):
    r = make(tmp_path)
    start(r)
    assert r.status()["state"] == "running" and r.status()["id"] == "a"
    s = wait_idle(r)
    assert s["result"] == "완료" and "args nonstop part=open,pour a=120 b=80" in s["message"]


def test_pour_needs_goals_in_range(tmp_path):
    r = make(tmp_path)
    for goals in ({"a": None}, {"a": 5}, {"a": 49}, {"a": 400}, {"a": "120"}, {"a": True}):
        start(r, rid="g", **goals)
        assert r.status()["state"] == "idle" and r.status()["result"] == "거부"
    start(r, parts=("open", "shake"), rid="n", a=None)         # 붓기가 없으면 붓는 양이 필요 없음
    s = wait_idle(r)
    assert s["result"] == "완료" and "args nonstop part=open,shake pid" in s["message"]


def test_stop_interrupts_so_program_can_stop_robot(tmp_path, monkeypatch):
    r = make(tmp_path, 100, monkeypatch)
    start(r)
    time.sleep(0.5)
    r.on_command({"type": "stop"})
    r.on_command({"type": "stop"})                  # 두 번 눌러도 정지 처리를 끊지 않는다
    s = wait_idle(r)
    assert s["result"] == "중단" and "정지 처리함" in s["message"]


def test_second_start_is_refused_while_running(tmp_path, monkeypatch):
    r = make(tmp_path, 20, monkeypatch)
    start(r)
    start(r, rid="b")
    assert r.status()["id"] == "a"
    r.on_command({"type": "stop"})
    wait_idle(r)


def test_start_is_refused_while_another_program_moves_the_robot(tmp_path):
    r = make(tmp_path)
    r.on_run({"run": "z", "event": "alive", "name": "pour_unit"})
    start(r)
    s = r.status()
    assert (s["state"], s["id"], s["result"]) == ("idle", "a", "거부") and "pour_unit" in s["message"]


def test_question_without_terminal_stops_the_run(tmp_path):
    r = make(tmp_path)
    start(r, parts=("lid",))
    s = wait_idle(r)
    assert s["result"] == "오류" and "확인이 필요해 멈춤" in s["message"]


def test_bad_parts_are_refused_and_phase_is_forwarded(tmp_path):
    r = make(tmp_path)
    for parts in ([], ["pour", "rm -rf"], "open"):
        r.on_command({"type": "start", "id": "x", "parts": parts})
        assert r.status()["state"] == "idle" and r.status()["result"] == "거부"
    start(r)
    r.on_run({"run": "q", "event": "alive", "name": "full_process2", "phase": "lid_3 이동"})
    assert r.status()["phase"] == "lid_3 이동"
    wait_idle(r)


FAKE_WAIT = HEAD + """
def job():
    if not os.environ.get(control.ENV):
        print("복구 답을 받을 길 없음", flush=True); sys.exit(1)
    for what in ("관절 이동", "붓기")[:int(os.environ.get("FAKE_WAITS", "1"))]:
        control.wait_resume(what)
        print("복구됨", flush=True)
job_worker.serve(job)
"""


def waiting_runner(tmp_path, resume=True):
    script = tmp_path / "wait.py"
    script.write_text(FAKE_WAIT, encoding="utf-8")
    r = Runner([sys.executable, "-u", str(script)])
    r.on_command({"type": "start", "id": "w", "parts": ["pour"], "a": 100, "resume": resume})
    return r


def wait_waiting(r, seconds=5.0):
    end = time.time() + seconds
    while time.time() < end:
        r.poll()
        if r.status()["waiting"]:
            return r.status()
        time.sleep(0.05)
    raise AssertionError("대기 신호 없음")


def test_resume_answers_a_waiting_program(tmp_path):
    r = waiting_runner(tmp_path)
    assert wait_waiting(r)["wait_what"] == "관절 이동"
    r.on_command({"type": "resume"})
    assert not r.status()["waiting"]
    assert wait_idle(r)["result"] == "완료"


def test_each_wait_needs_its_own_answer(tmp_path, monkeypatch):
    monkeypatch.setenv("FAKE_WAITS", "2")
    r = waiting_runner(tmp_path)
    folder = os.path.dirname(r.control.path)
    wait_waiting(r)
    assert r.resume() and not r.resume()                   # 두 번 눌러도 다음 멈춤을 풀지 않음
    assert wait_waiting(r)["wait_what"] == "붓기"
    assert r.resume() and wait_idle(r)["result"] == "완료"
    assert not os.path.exists(folder)                      # 임시 폴더를 남기지 않음


def test_stop_that_arrives_before_the_start_wins(tmp_path):
    """시작은 액션, 중단은 토픽이라 순서가 바뀌어 올 수 있다."""
    r = make(tmp_path)
    r.on_command({"type": "stop", "id": "late"})
    start(r, rid="late")
    assert r.status()["state"] == "idle" and r.status()["result"] == "거부"
    start(r, rid="next")
    assert wait_idle(r)["result"] == "완료"


def test_commands_from_the_old_web_server_still_work(tmp_path):
    """관제 PC 가 아직 main 코드일 때 보내는 그대로 (backend/app/robot.py, hmi/task_control.py)"""
    script = tmp_path / "wait.py"
    script.write_text(FAKE_WAIT, encoding="utf-8")
    r = Runner([sys.executable, "-u", str(script)])
    r.on_command({"type": "start", "id": "web-1.0", "parts": ["open", "pour", "lid", "shake", "hand"], "a": 50, "b": 80, "resume": True})
    assert set(wait_waiting(r)) == {"state", "id", "result", "message", "phase", "waiting", "wait_what", "version"}
    r.on_command({"type": "resume"})
    assert wait_idle(r)["result"] == "완료"
    r.on_command({"type": "start", "id": "web-2.0", "parts": ["pour"], "a": 50, "resume": True})
    wait_waiting(r)
    r.on_command({"type": "stop"})
    assert wait_idle(r)["result"] == "중단"


def test_stop_while_waiting(tmp_path):
    r = waiting_runner(tmp_path)
    wait_waiting(r)
    r.on_command({"type": "stop"})
    s = wait_idle(r)
    assert s["result"] == "중단" and not s["waiting"]


def test_start_without_resume_keeps_old_behaviour(tmp_path, monkeypatch):
    monkeypatch.delenv("LABPER_CONTROL", raising=False)
    r = waiting_runner(tmp_path, resume=False)
    assert wait_idle(r)["result"] == "오류"


def test_resume_ignored_when_not_waiting(tmp_path, monkeypatch):
    r = make(tmp_path, ticks=5, monkeypatch=monkeypatch)
    start(r)
    r.on_command({"type": "resume"})
    assert wait_idle(r)["result"] == "완료"


def test_cup_weight_is_never_passed(tmp_path):
    """컵 무게는 로봇이 잰다. 옛 화면이 보내도 넘기지 않는다."""
    r = make(tmp_path)
    start(r, parts=("pour", "wipe"), a=50, b=50, cup_a=198, cup_b=198)
    m = wait_idle(r)["message"]
    assert "part=pour,wipe a=50 b=50" in m and "cup_" not in m


def test_c_site_and_at_most_two_cups(tmp_path):
    r = make(tmp_path)
    start(r, parts=("pour",), a=None, b=60, c=50)
    assert "part=pour b=60 c=50" in wait_idle(r)["message"]
    start(r, rid="c3", a=50, b=50, c=50)
    assert r.status()["result"] == "거부" and "두 개" in r.status()["message"]


def test_web_runs_the_fast_program_with_the_handover():
    from labper import web_runner as wr
    from labper import job_worker
    import inspect
    assert wr.COMMAND[-1] == "labper.job_worker" and "serve(full_fast.logged" in inspect.getsource(job_worker.main) and wr.PARTS[-2:] == ("hand", "wipe")


def pid(status):
    return status["message"].split(" pid ")[1].split()[0]


def test_one_program_stays_up_for_every_job(tmp_path, monkeypatch):
    r = make(tmp_path)
    start(r)
    first = pid(wait_idle(r))
    start(r, rid="b")
    time.sleep(0.15)
    r.stop()                                                # 중단한 뒤에도 같은 프로그램이 다음 작업을 함
    assert wait_idle(r)["result"] == "중단"
    start(r, rid="c")
    s = wait_idle(r)
    assert s["result"] == "완료" and pid(s) == first == str(r.proc.pid)


def test_stop_sent_right_after_start_is_not_lost(tmp_path, monkeypatch):
    """실행기가 켜지는 중이거나 작업을 막 받는 순간의 중단"""
    r = make(tmp_path, 100, monkeypatch)
    for n in range(8):
        start(r, rid=f"r{n}")
        time.sleep(0.002 * n)
        r.stop()
        assert wait_idle(r)["result"] == "중단"
        if n == 0:
            time.sleep(0.3)


def test_late_stop_does_not_hit_the_idle_program_or_next_job(tmp_path):
    import signal
    r = make(tmp_path)
    start(r)
    first = pid(wait_idle(r))
    r._send(type="stop", seq=r.seq)
    os.kill(r.proc.pid, signal.SIGINT)
    start(r, rid="b")
    s = wait_idle(r)
    assert s["result"] == "완료" and pid(s) == first


def test_hung_program_is_killed_and_the_next_job_works(tmp_path, monkeypatch):
    from labper import web_runner as wr
    monkeypatch.setattr(wr, "STOP_S", 0.5)
    r = make(tmp_path)
    start(r, parts=("shake",))
    time.sleep(0.6)
    r.stop()
    s = wait_idle(r)
    assert s["result"] == "중단" and "강제로 끔" in s["message"]
    start(r, rid="b")
    assert wait_idle(r)["result"] == "완료"


def test_program_that_dies_is_an_error_and_is_started_again(tmp_path):
    r = make(tmp_path)
    start(r, parts=("wipe",))
    s = wait_idle(r)
    assert s["result"] == "오류" and "꺼짐" in s["message"]
    start(r, rid="b")
    assert wait_idle(r)["result"] == "완료"


def test_program_exits_when_the_runner_is_gone(tmp_path):
    r = make(tmp_path)
    start(r)
    wait_idle(r)
    proc = r.proc
    r.link.sock.close()
    assert proc.wait(timeout=3) == 0


def remembered(tmp_path, r):
    return Runner(r.command, str(tmp_path / "last.json"))


def test_last_job_is_remembered_after_the_runner_is_restarted(tmp_path, monkeypatch):
    r = make(tmp_path, 100, monkeypatch)
    r.memory = str(tmp_path / "last.json")
    start(r)
    r.on_run({"run": "q", "event": "alive", "phase": "lid_3 이동"})
    crashed = remembered(tmp_path, r).status()                          # 작업 중에 web_runner 가 죽었다 켜짐
    assert (crashed["state"], crashed["id"], crashed["result"], crashed["phase"]) == ("idle", "a", "오류", "lid_3 이동")
    r.stop()
    wait_idle(r)
    assert remembered(tmp_path, r).status()["result"] == "중단"
    import json
    old = json.loads((tmp_path / "last.json").read_text())
    (tmp_path / "last.json").write_text(json.dumps({**old, "at": time.time() - 7200}))
    assert remembered(tmp_path, r).status()["result"] == ""              # 오래된 것은 잊음
    for bad in ("", "[]", "{}"):
        (tmp_path / "last.json").write_text(bad)
        assert remembered(tmp_path, r).status()["phase"] == ""           # 깨진 파일에도 켜짐


def test_job_stops_the_robot_when_the_runner_dies(tmp_path, monkeypatch):
    """web_runner 가 강제로 꺼진 것처럼 소켓만 끊음"""
    log = tmp_path / "out.txt"
    monkeypatch.setenv("FAKE_TICKS", "100")
    r = make(tmp_path)
    script = tmp_path / "fake.py"
    script.write_text(script.read_text(encoding="utf-8").replace('print("정지 처리함", flush=True)', 'open(%r, "w").write("stop")' % str(log)), encoding="utf-8")
    start(r)
    time.sleep(0.6)
    proc = r.proc
    t = time.time()
    r.link.sock.shutdown(2)
    proc.wait(timeout=4)
    assert log.read_text() == "stop" and time.time() - t < 2


def test_hung_job_ends_itself_when_the_runner_dies(tmp_path, monkeypatch):
    r = make(tmp_path)
    script = tmp_path / "fake.py"
    script.write_text(script.read_text(encoding="utf-8").replace("job_worker.serve(job)", "job_worker.LOST_S = 0.4; job_worker.serve(job)"), encoding="utf-8")
    start(r, parts=("shake",))
    time.sleep(0.6)
    r.link.sock.shutdown(2)
    assert r.proc.wait(timeout=4) == 1
