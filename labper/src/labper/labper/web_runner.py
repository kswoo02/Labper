# -*- coding: utf-8 -*-
# ============================================================
# web_runner: 웹 화면의 '혼합 시작/비상정지' 를 받아 full_test(컵 붓기, 닦기까지)를 실행/중단하는 노드. 로봇 노트북(유선)에서 켜 둔다.
#   /labper/cmd    (받음, String JSON)  {"type":"start","id":..,"parts":["open","pour","lid","shake","wipe"],"a":50,"b":50,"cup_a":198,"cup_b":198,"resume":true} / {"type":"stop"} / {"type":"resume"}
#                  붓기(pour)가 있으면 a·b(컵마다 쏟을 자갈 g, 10~150) 중 하나 이상 있어야 함 -> full_test a= b= 로 넘김
#                  c (C 자리) 도 됨. 셋 중 두 개까지
#                  cup_a·cup_b·cup_c: 자갈 담은 컵 무게 (g, 컵 18 g 포함). 없으면 full_test 가 198 로 봄
#                  "resume":true 로 시작하면(HMI) 충돌 때 끝내지 않고 {"type":"resume"} 을 기다림. 없으면(웹) 예전처럼 중단
#   /labper/runner (보냄, String JSON)  {"state":"idle"|"running","id","result","message","phase"}  1초마다와 바뀔 때
# 실행은 `ros2 run labper full_test nonstop part=.. a=.. b=.. cup_a=.. cup_b=..` 를 그대로 부른다 (동작, 경로 검사, 기록은 원래 코드).
# 중단은 Ctrl+C(SIGINT): full_test 가 로봇을 멈추고 끝낸다.
# 터미널 입력을 닫아 두므로, 실행 중 확인 질문(뚜껑이 걸렸을 때 등)이 나오면 답하지 못해 그 자리에서 멈춘다.
# !! 이 노드가 켜져 있으면 웹에서 로봇을 움직일 수 있다. 비상정지 버튼에 사람이 있을 때만 켤 것 !!
#
# [실행] (full_test 와 같은 준비. labper 도 source 할 것)
#   ros2 run labper web_runner
# ============================================================
import collections
import json
import os
import signal
import subprocess
import tempfile
import threading
import time

COMMAND = ["ros2", "run", "labper", "full_test"]     # 12-16 사용자: 웹에서도 컵 통합 실행을
PARTS = ("open", "pour", "lid", "shake", "wipe")
GOAL_MIN, GOAL_MAX = 10, 150     # full_test 가 받는 컵마다 쏟는 양 (g)
CUP_G, CUP_MAX, CUP_STD = 18, 318, 198   # 빈 컵, 자갈 담은 컵 최대, 안 줬을 때 full_test 가 보는 무게 (g, 컵 포함)
CMD_TOPIC, STATE_TOPIC, RUN_TOPIC = "/labper/cmd", "/labper/runner", "/labper/run"
WAIT_MARK = "[RESUME_WAIT]"      # collision.wait_answer 가 내는 줄
STOP_S = 10.0            # 중단 신호 뒤 이만큼 지나도 안 끝나면 강제로 끔 (통신이 막혀 남은 프로그램이 다음 시작을 막지 않게, 12-15)
OTHER_RUN_S = 3.0        # 다른 프로그램의 진행 신호를 이 시간 안에 받았으면 시작하지 않음


class Runner:
    """ROS 를 모르는 실행 관리. on_command / on_run / poll 을 부르고 status() 를 읽는다."""

    def __init__(self, command=COMMAND):
        self.command = list(command)
        self.proc, self.reader = None, None
        self.id = self.result = self.message = self.phase = ""
        self.stopping, self.stop_at, self.killed = False, 0.0, False
        self.tail = collections.deque(maxlen=6)
        self.other = ("", 0.0)
        self.resume_path, self.wait_what = "", None      # wait_what 이 None 이 아니면 답을 기다리는 중

    def on_command(self, cmd):
        t = cmd.get("type")
        if t == "start":
            self._start(cmd)
        elif t == "stop":
            self.stop()
        elif t == "resume":
            self.resume()

    def on_run(self, msg):
        """/labper/run: 내가 띄운 실행이면 단계 이름을 전하고, 아니면 다른 프로그램이 도는 중으로 기억함."""
        if self.proc:
            self.phase = msg.get("phase") or self.phase
        elif msg.get("event") == "end":
            self.other = ("", 0.0)
        else:
            self.other = (msg.get("name") or "다른 작업", time.monotonic())

    def _refuse(self, rid, why):
        self.id, self.result, self.message = rid, "거부", why

    def _start(self, cmd):
        rid, parts = str(cmd.get("id") or ""), cmd.get("parts")
        if self.proc:
            return                                        # 실행 중에는 새 시작을 받지 않음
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
                cup = cmd.get(f"cup_{k}")
                low, seen = max(40, g + 10) + CUP_G, CUP_STD if cup is None else cup
                if isinstance(seen, bool) or not isinstance(seen, (int, float)) or not low <= seen <= CUP_MAX:
                    return self._refuse(rid, f"{k.upper()} 컵 무게가 안 맞음: {seen} g ({g:g} g 을 쏟으려면 컵 포함 {low:g}~{CUP_MAX} g)")
                goals.append(f"{k}={g:g}")
                if cup is not None:
                    goals.append(f"cup_{k}={cup:g}")
            if not goals:
                return self._refuse(rid, "붓기에 필요한 붓는 양(a, b, c)이 없습니다")
        name, at = self.other
        if name and time.monotonic() - at < OTHER_RUN_S:
            return self._refuse(rid, f"다른 작업({name})이 도는 중입니다")
        self.tail.clear()
        env = {**os.environ, "PYTHONUNBUFFERED": "1"}
        env.pop("LABPER_RESUME_FILE", None)
        self.resume_path, self.wait_what = "", None
        if cmd.get("resume") is True:
            self.resume_path = env["LABPER_RESUME_FILE"] = os.path.join(tempfile.mkdtemp(prefix="labper_"), "resume")
        try:
            self.proc = subprocess.Popen(
                self.command + ["nonstop", "part=" + ",".join(parts)] + goals, stdin=subprocess.DEVNULL, stdout=subprocess.PIPE,
                stderr=subprocess.STDOUT, text=True, errors="replace", env=env,
                start_new_session=True,                   # 중단 신호를 ros2 run 과 그 아래 프로그램에 함께 보내려고
                preexec_fn=lambda: signal.signal(signal.SIGINT, signal.SIG_DFL))
        except OSError as e:
            return self._refuse(rid, f"실행하지 못함: {e}")
        self.id, self.result, self.message, self.phase, self.stopping, self.killed = rid, "", "", "", False, False
        self.reader = threading.Thread(target=self._read, args=(self.proc,), daemon=True)
        self.reader.start()

    def _read(self, proc):
        for line in proc.stdout:
            print(line, end="", flush=True)
            if WAIT_MARK in line:
                self.wait_what = line.split(WAIT_MARK, 1)[1].strip()
            elif line.strip():
                self.tail.append(line.strip())

    def resume(self):
        """답을 기다리는 중일 때만 답함 (미리 눌러 둔 것이 다음 멈춤을 풀지 않게)"""
        if not self.proc or self.stopping or self.wait_what is None:
            return
        self.wait_what = None
        try:
            with open(self.resume_path, "w"):
                pass
        except OSError as e:
            print(f"이어서 하기 실패: {e}", flush=True)

    def stop(self):
        if not self.proc or self.stopping or not self._alive():
            return
        self.stopping, self.stop_at = True, time.monotonic()
        os.killpg(self.proc.pid, signal.SIGINT)

    def _kill(self):
        """중단에 답이 없는 프로그램을 강제로 끔. 정지 명령을 못 보냈을 수 있으니 사람이 로봇을 봐야 함"""
        self.killed = True
        try:
            os.killpg(self.proc.pid, signal.SIGKILL)
        except ProcessLookupError:
            pass
        text = "!! 중단에 답이 없어 프로그램을 강제로 끔: 로봇이 멈췄는지 직접 볼 것"
        self.tail.append(text)
        print(text, flush=True)

    def poll(self):
        """끝났으면 결과를 정함. 끝난 순간 True."""
        if not self.proc:
            return False
        if self._alive():
            if self.stopping and not self.killed and time.monotonic() - self.stop_at > STOP_S:
                self._kill()
            return False
        self.reader.join(timeout=2.0)
        self.result = "중단" if self.stopping else "완료" if self.proc.returncode == 0 else "오류"
        self.message = " / ".join(self.tail)
        self.proc, self.wait_what = None, None
        return True

    def _alive(self):
        """ros2 run 이 먼저 끝나고 그 아래 프로그램만 남는 일이 있어(12-15) 묶음 전체가 끝났는지 봄"""
        if self.proc.poll() is None:
            return True
        try:
            os.killpg(self.proc.pid, 0)
            return True
        except ProcessLookupError:
            return False

    def status(self):
        return {"state": "running" if self.proc else "idle", "id": self.id, "result": self.result,
                "message": self.message, "phase": self.phase,
                "waiting": self.wait_what is not None, "wait_what": self.wait_what or ""}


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
    runner = Runner()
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
    node.get_logger().warning("웹에서 로봇을 움직일 수 있습니다. 비상정지 버튼에 손을 두세요. (Ctrl+C = 끄기, 실행 중이면 중단)")
    next_pub = 0.0
    try:
        while rclpy.ok():
            rclpy.spin_once(node, timeout_sec=0.1)
            if runner.poll() or time.monotonic() >= next_pub:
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
        runner.stop()                                     # 노드를 끄면 실행 중인 동작도 중단
        end = time.monotonic() + STOP_S + 3.0              # STOP_S 안에 안 끝나면 poll 이 강제로 끔
        while runner.proc and not runner.poll() and time.monotonic() < end:
            time.sleep(0.1)
        if runner.proc:
            print("실행이 아직 안 끝남. 로봇 상태를 확인할 것", flush=True)
        if log:
            log.close(result)
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
