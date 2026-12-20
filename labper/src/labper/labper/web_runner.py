# -*- coding: utf-8 -*-
# ============================================================
# web_runner: 웹 화면의 '혼합 시작/비상정지' 를 받아 full_process(컵 붓기, 닦기까지)를 실행/중단하는 노드. 로봇 노트북(유선)에서 켜 둔다.
#   /labper/cmd    (받음, String JSON)  {"type":"start","id":..,"parts":["open","pour","lid","shake","wipe"],"a":50,"b":50,"resume":true} / {"type":"stop"} / {"type":"resume"}
#                  붓기(pour)가 있으면 a·b(컵마다 쏟을 자갈 g, 10~150) 중 하나 이상 있어야 함 -> full_process a= b= 로 넘김
#                  c (C 자리) 도 됨. 셋 중 두 개까지
#                  컵 무게는 받지 않음: full_process 가 든 직후 로봇이 잰 값을 씀
#                  "resume":true 로 시작하면(HMI) 충돌 때 끝내지 않고 {"type":"resume"} 을 기다림. 없으면(웹) 예전처럼 중단
#                  stop 에 "id" 가 있으면 그 번호는 나중에 닿아도 시작하지 않음
#   /labper/run_process (액션 labper_msgs/RunProcess)   시작·진행·취소·결과. 시작은 "resume":true 와 같음
#   /labper/resume_run  (서비스 labper_msgs/ResumeRun)  이어서. 지금 도는 작업의 id 여야 함
#     위 /labper/cmd 는 중단과, 아직 옛 코드인 관제 PC 를 위해 그대로 받음. labper_msgs 가 없으면 토픽만 씀
#   /labper/runner (보냄, String JSON)  {"state":"idle"|"running","id","result","message","phase"}  1초마다와 바뀔 때
# 실행은 상주 실행기(job_worker.py)에 시킴: 이 노드를 켤 때 하나 띄워 두고, 작업마다 full_fast nonstop part=.. a=.. b=.. 를 부르게 함
#   (12-19 사용자. 전에는 작업마다 ros2 run 으로 새로 띄웠음). 동작, 경로 검사, 기록은 원래 코드.
# 중단은 SIGINT: 작업이 로봇을 멈추고 끝나며 실행기는 남음. 답이 없으면 강제로 끄고 실행기를 새로 켬.
# 실행기에는 터미널이 없어서, 실행 중 확인 질문(뚜껑이 걸렸을 때 등)이 나오면 답하지 못해 그 자리에서 멈춘다.
# !! 이 노드가 켜져 있으면 웹에서 로봇을 움직일 수 있다. 비상정지 버튼에 사람이 있을 때만 켤 것 !!
#
# [실행] (full_process 와 같은 준비. labper 도 source 할 것)
#   ros2 run labper web_runner
# ============================================================
import collections
import json
import os
import signal
import socket
import subprocess
import sys
import threading
import time

from labper import control, job_worker
from labper.code_version import code_version
from labper.runner_status import GOAL_MAX, GOAL_MIN, PART_KEYS as PARTS, RUN_TOPIC, RUNNER_TOPIC as STATE_TOPIC      # 웹·HMI 와 같은 값

COMMAND = [sys.executable, "-u", "-m", "labper.job_worker"]     # 상주 실행기. 작업은 full_fast (12-16 사용자: 웹에서도 컵 통합 실행, 작업 말고 이동은 속도 100, 걸레 350)
VERSION = code_version()     # 켤 때의 코드 버전. 웹·HMI 가 자기 것과 견줌
CMD_TOPIC = "/labper/cmd"
ACTION, RESUME_SRV = "/labper/run_process", "/labper/resume_run"    # labper/runner_client.py 와 같은 이름
STOP_S = 15.0            # 중단 신호 뒤 이만큼 지나도 안 끝나면 강제로 끔 (통신이 막혀 남은 프로그램이 다음 시작을 막지 않게, 12-15. 12-17 10 -> 15: 답이 막혔을 때 정리·정지에 10 초 가까이 걸림)
MEMORY_S = 3600.0        # 껐다 켰을 때 이만큼 지난 작업까지만 이어 하게 함
RESPAWN_S = 3.0          # 실행기가 자꾸 죽어도 이보다 자주 새로 켜지 않음
KILLED = "!! 중단에 답이 없어 프로그램을 강제로 끔: 로봇이 멈췄는지 직접 볼 것"
OTHER_RUN_S = 3.0        # 다른 프로그램의 진행 신호를 이 시간 안에 받았으면 시작하지 않음


class Runner:
    """ROS 를 모르는 실행 관리. on_command / on_run / poll 을 부르고 status() 를 읽는다."""

    def __init__(self, command=COMMAND, memory=None):
        """memory: 마지막 작업을 적어 두는 파일. 이 노드를 껐다 켜도 남은 부분을 이어 할 수 있게 함"""
        self.command, self.memory = list(command), memory
        self.proc, self.link, self.reader = None, None, None   # 상주 실행기 (job_worker)
        self.running, self.seq, self.next_spawn = False, 0, 0.0
        self.id = self.result = self.message = self.phase = ""
        self.stopping, self.stop_at, self.killed = False, 0.0, False
        self.other = ("", 0.0)
        self.control = None                              # 작업이 이어서 하기를 기다리는 통로 (resume 으로 시작했을 때만)
        self.stopped_ids = collections.deque(maxlen=20)  # 중단된 작업 번호: 시작이 중단보다 늦게 닿아도 시작하지 않음
        self._recall()

    def _remember(self):
        if not self.memory:
            return
        try:
            with open(self.memory + ".tmp", "w", encoding="utf-8") as f:
                json.dump({"at": time.time(), "running": self.running, "id": self.id, "result": self.result, "message": self.message,
                           "phase": self.phase}, f, ensure_ascii=False)
            os.replace(self.memory + ".tmp", self.memory)
        except OSError as e:
            print(f"마지막 작업을 적지 못함: {e}", flush=True)

    def _recall(self):
        """지난번에 켜져 있을 때의 마지막 작업. 오래됐으면 그 사이 책상이 바뀌었을 수 있어 잊음"""
        try:
            with open(self.memory or "", encoding="utf-8") as f:
                m = json.load(f)
            if not 0 <= time.time() - m["at"] <= MEMORY_S:
                return
            self.id, self.result, self.message, self.phase = (str(m[k]) for k in ("id", "result", "message", "phase"))
            if m["running"]:                              # 작업 중에 이 노드가 꺼졌음
                self.result, self.message = "오류", "작업 중에 실행 노드가 꺼짐"
        except FileNotFoundError:
            pass
        except (OSError, ValueError, KeyError, TypeError) as e:
            print(f"마지막 작업을 읽지 못함: {e}", flush=True)

    def on_command(self, cmd):
        t = cmd.get("type")
        if t == "start":
            self._start(cmd)
        elif t == "stop":
            if cmd.get("id"):
                self.stopped_ids.append(str(cmd["id"]))
            self.stop()
        elif t == "resume":
            self.resume()

    def on_run(self, msg):
        """/labper/run: 내가 시킨 작업이면 단계 이름을 전하고, 아니면 다른 프로그램이 도는 중으로 기억함."""
        if self.running:
            phase = msg.get("phase") or self.phase
            if phase != self.phase:
                self.phase = phase
                self._remember()
        elif msg.get("event") == "end":
            self.other = ("", 0.0)
        else:
            self.other = (msg.get("name") or "다른 작업", time.monotonic())

    def _refuse(self, rid, why):
        self.id, self.result, self.message = rid, "거부", why

    def _start(self, cmd):
        rid, parts = str(cmd.get("id") or ""), cmd.get("parts")
        if self.running:
            return                                        # 실행 중에는 새 시작을 받지 않음
        if rid and rid in self.stopped_ids:
            return self._refuse(rid, "이미 중단한 작업입니다")
        if not isinstance(parts, list) or not parts or any(p not in PARTS for p in parts):
            return self._refuse(rid, f"알 수 없는 부분: {parts}")
        goals = []
        if "pour" in parts:
            if sum(cmd.get(k) is not None for k in "abc") > 2:
                return self._refuse(rid, "컵은 A·B·C 중 두 개까지만 부을 수 있습니다")
            for k in "abc":
                g = cmd.get(k)
                if g is None:
                    continue
                if isinstance(g, bool) or not isinstance(g, (int, float)) or not GOAL_MIN <= g <= GOAL_MAX:
                    return self._refuse(rid, f"{k.upper()} 컵 쏟는 양이 잘못됨: {g} ({GOAL_MIN}~{GOAL_MAX} g)")
                goals.append(f"{k}={g:g}")
            if not goals:
                return self._refuse(rid, "붓기에 필요한 붓는 양(a, b, c)이 없습니다")
        name, at = self.other
        if name and time.monotonic() - at < OTHER_RUN_S:
            return self._refuse(rid, f"다른 작업({name})이 도는 중입니다")
        try:
            self._worker()
            if cmd.get("resume") is True:
                self.control = control.ControlServer()
            self.seq += 1
            self._send(type="run", seq=self.seq, args=["nonstop", "part=" + ",".join(parts)] + goals,
                       control=self.control.path if self.control else None)
        except OSError as e:
            self._close_control()
            return self._refuse(rid, f"실행하지 못함: {e}")
        self.id, self.result, self.message, self.phase, self.stopping, self.killed = rid, "", "", "", False, False
        self.running = True
        self._remember()

    def _worker(self):
        """상주 실행기가 없으면 켬 (처음, 죽었을 때, 강제로 끈 뒤)"""
        if self.proc and self.proc.poll() is None:
            return
        self._drop()
        ours, theirs = socket.socketpair()
        try:
            self.proc = subprocess.Popen(
                self.command, stdin=subprocess.DEVNULL, stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True, errors="replace",
                env={**os.environ, "PYTHONUNBUFFERED": "1", job_worker.ENV_FD: str(theirs.fileno())}, pass_fds=(theirs.fileno(),),
                start_new_session=True,                   # 터미널의 Ctrl+C 가 실행기에 바로 가지 않게 (web_runner 가 중단을 보냄)
                preexec_fn=lambda: signal.signal(signal.SIGINT, signal.SIG_DFL))
        except OSError:
            ours.close()
            raise
        finally:
            theirs.close()
        ours.settimeout(2.0)
        self.link = job_worker.Link(ours)
        self.next_spawn = time.monotonic() + RESPAWN_S
        self.reader = threading.Thread(target=self._read, args=(self.proc,), daemon=True)
        self.reader.start()

    def _drop(self):
        if self.link:
            self.link.sock.close()
        if self.proc:
            self.reader.join(timeout=2.0)
        self.proc, self.link = None, None

    def _send(self, **msg):
        self.link.sock.sendall((json.dumps(msg, ensure_ascii=False) + "\n").encode("utf-8"))

    def _read(self, proc):
        for line in proc.stdout:
            print(line, end="", flush=True)

    def resume(self):
        """답을 기다리는 중일 때만 답함. 보냈으면 True"""
        return bool(self.running and not self.stopping and self.control and self.control.resume())

    def _close_control(self):
        if self.control:
            self.control.close()
            self.control = None

    def stop(self):
        if not self.running or self.stopping or self.proc.poll() is not None:
            return
        self.stopping, self.stop_at = True, time.monotonic()
        try:
            self._send(type="stop", seq=self.seq)         # 아직 시작 전이면 이것으로, 도는 중이면 SIGINT 로 멈춤
        except OSError as e:
            print(f"중단을 소켓으로 못 보냄: {e}", flush=True)
        self._signal(signal.SIGINT)

    def _signal(self, sig):
        try:
            os.killpg(self.proc.pid, sig)
        except ProcessLookupError:
            pass

    def _end(self, code, tail):
        self.result = "중단" if self.stopping else "완료" if code == 0 else "오류"
        self.message = " / ".join(tail)
        self.running = False
        self._close_control()
        self._remember()
        return True

    def poll(self):
        """실행기를 살펴봄. 작업이 끝난 순간 True."""
        if self.proc is None:
            if time.monotonic() >= self.next_spawn:
                self.next_spawn = time.monotonic() + RESPAWN_S
                try:
                    self._worker()
                except OSError as e:
                    print(f"실행기를 켜지 못함: {e}", flush=True)
            return False
        dead = self.proc.poll() is not None               # 먼저 봄: 끝났으면 남긴 말을 마저 읽은 뒤 판단
        try:
            while (m := self.link.read(False)) is not None:
                if m.get("event") == "end" and self.running and m.get("seq") == self.seq:
                    return self._end(m.get("code"), m.get("tail") or [])
        except (EOFError, OSError, ValueError):
            pass                                          # 실행기가 꺼짐: 아래에서 봄
        if dead:
            code, running = self.proc.returncode, self.running
            self._drop()
            if not running:
                return False
            text = KILLED if self.killed else f"!! 실행기가 작업 중에 꺼짐 ({code}): 로봇이 멈췄는지 직접 볼 것"
            print(text, flush=True)
            return self._end(1, [text])
        if self.running and self.stopping and not self.killed and time.monotonic() - self.stop_at > STOP_S:
            self.killed = True                            # 정지 명령을 못 보냈을 수 있으니 사람이 로봇을 봐야 함
            self._signal(signal.SIGKILL)
        return False

    def close(self):
        """web_runner 를 끌 때: 도는 작업을 멈추고 실행기도 끔"""
        self.stop()
        end = time.monotonic() + STOP_S + 3.0             # STOP_S 안에 안 끝나면 poll 이 강제로 끔
        while self.running and not self.poll() and time.monotonic() < end:
            time.sleep(0.1)
        if self.running:
            print("실행이 아직 안 끝남. 로봇 상태를 확인할 것", flush=True)
        if self.proc:
            self.link.sock.close()                        # 소켓이 끊기면 쉬던 실행기는 스스로 끝남
            try:
                self.proc.wait(timeout=5.0)
            except subprocess.TimeoutExpired:
                self._signal(signal.SIGKILL)
                self.proc.wait(timeout=2.0)
            self._drop()

    def status(self):
        what = self.control.waiting if self.running and self.control else None
        return {"state": "running" if self.running else "idle", "id": self.id, "result": self.result,
                "message": self.message, "phase": self.phase,
                "waiting": what is not None, "wait_what": what or "", "version": VERSION}


class ActionFront:
    """액션 /labper/run_process 와 서비스 /labper/resume_run 을 Runner 에 이어 줌. 모두 main 의 한 스레드에서 불림"""

    def __init__(self, node, runner, publish):
        from labper_msgs.action import RunProcess
        from labper_msgs.srv import ResumeRun
        from rclpy.action import ActionServer, CancelResponse, GoalResponse
        self.runner, self.publish, self.goal, self.sent = runner, publish, None, None
        self._Action, self._Cancel, self._Goal = RunProcess, CancelResponse, GoalResponse
        self.server = ActionServer(node, RunProcess, ACTION, execute_callback=lambda g: RunProcess.Result(), goal_callback=self._ask,
                                   handle_accepted_callback=self._accepted, cancel_callback=self._cancel)
        node.create_service(ResumeRun, RESUME_SRV, self._resume)

    def _ask(self, g):
        """시작해 보고 됐을 때만 받아들임. 거부한 이유는 /labper/runner 에 나옴 (액션의 거부에는 이유 칸이 없음)"""
        ok = False
        try:
            if not self.runner.running and len(g.cups) == len(g.grams) and all(c in ("a", "b", "c") for c in g.cups):
                self.runner.on_command({"type": "start", "id": g.id, "parts": list(g.parts), "resume": True, **dict(zip(g.cups, g.grams))})
                ok = self.runner.running
        except Exception as e:                            # 잘못된 요청에 노드가 죽지 않게
            print(f"시작 요청 처리 실패: {e}", flush=True)
        self.publish()
        return self._Goal.ACCEPT if ok else self._Goal.REJECT

    def _accepted(self, handle):
        self.goal, self.sent = handle, None
        handle.executing()

    def _cancel(self, handle):
        if handle is not self.goal:
            return self._Cancel.REJECT
        self.runner.stop()
        return self._Cancel.ACCEPT

    def _resume(self, req, res):
        if req.id != self.runner.id or not self.runner.resume():
            res.success, res.message = False, "기다리는 작업이 없습니다"
        else:
            res.success = True
        self.publish()
        return res

    def tick(self, finished):
        """단계가 바뀌면 진행을, 끝났으면 결과를 보냄"""
        if self.goal is None:
            return
        st = self.runner.status()
        if finished:
            goal, self.goal = self.goal, None
            end = goal.canceled if goal.is_cancel_requested else goal.succeed if st["result"] == "완료" else goal.abort
            end(self._Action.Result(result=st["result"], message=st["message"]))
            return
        now = (st["phase"], st["waiting"], st["wait_what"])
        if now != self.sent:
            self.sent = now
            self.goal.publish_feedback(self._Action.Feedback(phase=now[0], waiting=now[1], wait_what=now[2]))


def open_log():
    """화면 내용(띄운 프로그램의 출력 포함)을 labper/run_logs 에 남김. labper 를 source 하지 않았으면 없이 돔."""
    try:
        from labper.run_log import Log
    except ImportError:
        print("labper 를 못 찾아 실행 기록(run_logs) 없이 시작함", flush=True)
        return None
    return Log("web_runner")


def main():
    import rclpy
    from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
    from rclpy.signals import SignalHandlerOptions
    from std_msgs.msg import String

    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    node = rclpy.create_node("labper_web_runner")
    log = open_log()
    result = "오류"
    from labper import run_log
    os.makedirs(run_log.LOG_DIR, exist_ok=True)
    runner = Runner(memory=os.path.join(run_log.LOG_DIR, "last_run.json"))
    pub = node.create_publisher(String, STATE_TOPIC, 10)

    def publish():
        pub.publish(String(data=json.dumps(runner.status(), ensure_ascii=False)))

    def handle(fn, msg):
        try:
            fn(json.loads(msg.data))
        except Exception as e:                            # 잘못된 메시지에 노드가 죽지 않게
            node.get_logger().error(f"메시지 처리 실패: {e}")
        publish()

    # 명령은 지난 것을 다시 받지 않는다(기본 volatile): 노드를 다시 켰을 때 옛 '시작' 으로 움직이면 안 됨
    node.create_subscription(String, CMD_TOPIC, lambda m: handle(runner.on_command, m), 10)
    node.create_subscription(String, RUN_TOPIC, lambda m: handle(runner.on_run, m), QoSProfile(
        depth=50, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.VOLATILE))
    try:
        front = ActionFront(node, runner, publish)
    except ImportError:
        front = None
        node.get_logger().warning("labper_msgs 가 없어 액션 없이 토픽으로만 받음 (labper 를 다시 빌드할 것)")
    node.get_logger().warning("웹에서 로봇을 움직일 수 있습니다. 비상정지 버튼에 손을 두세요. (Ctrl+C = 끄기, 실행 중이면 중단)")
    next_pub = 0.0
    try:
        while rclpy.ok():
            rclpy.spin_once(node, timeout_sec=0.1)
            finished = runner.poll()
            if front:
                front.tick(finished)
            if finished or time.monotonic() >= next_pub:
                next_pub = time.monotonic() + 1.0
                publish()
        result = "완료"
    except KeyboardInterrupt:
        result = "중단"
    except Exception as e:
        if log:
            log.error(e)
        raise
    finally:
        runner.close()                                    # 노드를 끄면 실행 중인 동작도 중단
        if log:
            log.close(result)
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
