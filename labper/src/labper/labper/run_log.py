"""실행 기록: 화면에 나오는 글을 시각과 함께 labper/run_logs 에 저장함.
실행마다 파일 하나 (이름 끝이 완료 / 중단 / 오류), all_runs.log 에는 실행마다 한 줄.
같은 이름의 .joints.jsonl 에는 실행하는 동안의 관절값이 쌓임 (JointRecorder, 끄려면 환경변수 LABPER_RECORD=0).
파일을 못 써도 로봇 동작에는 영향이 없음"""
import json
import os
import re
import sys
import threading
import time
import traceback

from labper.names import DEFAULT_DOMAIN, JOINT_TOPIC, RUN_TOPIC

LOG_DIR = os.path.expanduser("~/ws_cobot_pjt/R_D2/labper/run_logs")


RECORD_HZ = 10      # 관절값을 이 주기로 저장함 [Hz]
ALIVE_S = 1.0               # 실행 중 이 주기로 진행 신호를 보냄


class JointRecorder:
    """실행하는 동안 /dsr01/joint_states 를 파일에 쌓음. 로봇에 묻지 않고 토픽만 구독함 (dsr_controller2 서비스 호출 없음).
    제어 노드와 따로 자기만의 ROS 컨텍스트와 스레드를 씀: rclpy.init 보다 먼저 만들어져도 되고 제어 spin 에 끼지 않음.
    어떤 오류가 나도 예외를 밖으로 내지 않음 (녹화 때문에 로봇 동작이 막히면 안 됨)"""

    def __init__(self, path, run_id="", name=""):
        self.path, self.rows, self.error = path, 0, ""
        self.run_id, self.name, self.result = run_id, name, "오류"
        self._phase = ""
        self._announce_now = threading.Event()    # 단계가 바뀌면 진행 신호를 바로 내라는 표시
        self._latest = None
        self._stop = threading.Event()
        self._thread = None
        self._file = None

    @property
    def phase(self):
        return self._phase

    @phase.setter
    def phase(self, name):
        self._phase = name
        self._announce_now.set()

    def start(self):
        try:
            self._file = open(self.path, "w", encoding="utf-8", buffering=1)
        except OSError as e:
            self.error = f"관절값 파일을 만들지 못함: {e}"
            return
        self._thread = threading.Thread(target=self._run, daemon=True)
        self._thread.start()

    def _run(self):
        ctx = node = ex = None
        try:
            import rclpy
            from rclpy.executors import SingleThreadedExecutor
            from rclpy.signals import SignalHandlerOptions
            from sensor_msgs.msg import JointState
            ctx = rclpy.Context()
            rclpy.init(context=ctx, domain_id=int(os.environ.get("ROS_DOMAIN_ID", DEFAULT_DOMAIN)),
                       signal_handler_options=SignalHandlerOptions.NO)   # Ctrl+C 는 건드리지 않음
            node = rclpy.create_node("labper_joint_recorder", context=ctx)
            node.create_subscription(JointState, JOINT_TOPIC, self._on_joint, 10)
            # 다른 PC(관제)가 실행을 알 수 있게 시작·진행·끝을 알림. 늦게 붙은 구독자도 받도록 transient_local
            from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
            from std_msgs.msg import String
            pub = node.create_publisher(String, RUN_TOPIC, QoSProfile(
                depth=50, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL))

            def announce(event, **extra):
                m = String()
                m.data = json.dumps({"run": self.run_id, "event": event, "name": self.name,
                                     "phase": self.phase, **extra}, ensure_ascii=False)
                pub.publish(m)
            announce("start")
            alive = time.time() + ALIVE_S
            ex = SingleThreadedExecutor(context=ctx)
            ex.add_node(node)
            period = 1.0 / RECORD_HZ
            nxt = time.time()
            while not self._stop.is_set():
                ex.spin_once(timeout_sec=0.02)
                if self._announce_now.is_set() or time.time() >= alive:
                    self._announce_now.clear()
                    alive = time.time() + ALIVE_S
                    announce("alive")
                if time.time() >= nxt:
                    nxt += period
                    if time.time() > nxt:          # 밀렸으면 따라잡지 않고 지금부터 다시 맞춤
                        nxt = time.time() + period
                    self._write()
            announce("end", result=self.result)
            end = time.time() + 0.5            # 끝 신호가 나갈 시간을 잠깐 줌
            while time.time() < end:
                ex.spin_once(timeout_sec=0.05)
        except Exception as e:
            self.error = f"관절값 기록 중단: {e}"
        finally:
            for fn in (lambda: node and node.destroy_node(), lambda: ctx and ctx.shutdown()):
                try:
                    fn()
                except Exception:
                    pass

    def _on_joint(self, msg):
        # 발행자가 둘이라 전부 0 인 메시지가 섞여 옴 (joint_state_publisher 기본값). 실제 값만 씀
        if not any(msg.position):
            return
        pos = dict(zip(msg.name, msg.position))
        try:
            self._latest = [float(pos[f"joint_{i}"]) for i in range(1, 7)]    # rad
        except KeyError:
            pass

    def _write(self):
        if self._latest is None or not self._file:
            return
        row = {"t": round(time.time(), 3), "joints": [round(v, 5) for v in self._latest]}
        if self.phase:
            row["phase"] = self.phase
        try:
            self._file.write(json.dumps(row, ensure_ascii=False) + "\n")
            self.rows += 1
        except Exception as e:
            self.error = f"관절값 쓰기 실패: {e}"
            self._stop.set()

    def stop(self, result="오류"):
        self.result = result
        self._stop.set()
        if self._thread:
            self._thread.join(timeout=3.0)
        if self._file:
            try:
                self._file.close()
            except OSError:
                pass
            self._file = None


_current = None     # 지금 실행 중인 Log (프로그램마다 하나)


def phase(name):
    """지금 하는 단계 이름을 알림. Log 가 없으면 아무 일도 안 함 (run() 안에서 log 를 넘기지 않고 부르려고)"""
    if _current:
        _current.phase(name)


# 화면에서 뺄 줄: 시험하며 값을 보려고 넣은 측정·계산 과정 (12-20 사용자: 필요한 것만 나오게). 기록 파일에는 다 남음
# 보일 것을 고르지 않고 뺄 것을 고름: 새로 생긴 글이나 처음 보는 오류가 숨지 않게
QUIET = re.compile(r"""^\s*(?:
    $ | │ | \|[-─]
    | (?:lid_open|lid_close|pour_move|shake_move|wipe_move|cup_pour)\s+[A-Z_]+\ [\d.]
    | 빠른\ 시험\ | 이동\ 속도\ \d | 병·받침\ 여유\ | 건네기:\ 통\ .*로\ 봄 | 뚜껑\ 놓는\ 자리:
    | 툴\ .*\ /\ TCP\ | 경로\ 검사\ | 경로\ 문제없음 | 짧은\ 길\ 검사: | 길\ 검사: | 닫기\ 끝\ 자리\ Z
    | 실제\ 로봇\ \| | 로봇:\ 실제 | auto:\ 바로\ 출발 | nonstop:\ | 완료$
    | [A-C]\ 관절값\ \[ | .*좌표와\ 관절값\ 차이\ | \d번은\ 통\ 잡는\ 좌표가\ 없어서 | 그리퍼\ 세움:
    | 지그재그\ 줄\ | 넓이\ X\ | 묶음\ \d+:\ 점\ 
    | (?:그리퍼\ |닫은\ |잡은\ )?폭\ -?[\d.]+\ mm | \d+\ N\ 으로\ 쥠: | 잡음:\ 폭 | 놓음:\ 폭
    | \[잡기\ 전\ 빈손\] | 뚜껑을\ 따라\ 옆으로 | (?:왼쪽|오른쪽)으로\ \d+도\ 돌림 | \d+도:\ 
    | 끝까지\ 내려감\ \( | 누르기\ \d+/ | \d+\ N\ 으로\ (?:누름|닿아서\ 멈춤): | 닫힌\ 높이까지\ 내려옴
    | 빈손\ 기준 | 기준\ 무게\ 재기 | 안정됨\ \( | 관절\ ->\ 저울\ 환산 | 각도\ 식: | 손목으로\ 잰\ 컵\ 무게
    | [\d.]+\ 초\ +Fz\ | 기준\ Fz\ | 순응제어\ 켬: | 목표와\ 옆으로\ 
    )""", re.X)
ALARM = re.compile(r"!!|>>|오류|실패|중단|못|잠김|충돌|늦|미끄러")     # 이 말이 있으면 QUIET 여도 보임


NO_RECORD = ("key_move", "web_runner")     # 손으로 움직이는 프로그램, 다른 프로그램을 띄우기만 하는 노드: 관절값 녹화와 /labper/run 신호를 내지 않음 (화면 기록 .log 는 그대로 남음)


class Log:
    quiet = False

    def __init__(self, name):
        """여기서부터 화면에 나오는 글을 기록함. 끝날 때 close 를 부를 것"""
        self.screen, self.file, self.path = sys.stdout, None, None
        self.command, self.t0 = " ".join([name] + sys.argv[1:]), time.time()
        self.last_error = ""
        self.brief, self._buf = None, ""   # brief: 화면에 보일 줄만 고르는 정규식 (파일에는 다 남김). None = 다 보임
        # self.quiet: True 면 QUIET 줄을 화면에서 뺌 (brief 가 있으면 그것을 따름)
        try:
            os.makedirs(LOG_DIR, exist_ok=True)
            self.path = os.path.join(LOG_DIR, time.strftime("%Y%m%d_%H%M%S") + f"_{name}_{os.getpid()}.log")
            self.file = open(self.path, "w", encoding="utf-8")
        except OSError as e:
            self.screen.write(f"기록 파일을 만들지 못함: {e}\n")
        self.note("실행: " + self.command)
        global _current
        _current = self
        self.rec = None
        if self.path and name not in NO_RECORD and os.environ.get("LABPER_RECORD", "1") != "0":
            self.rec = JointRecorder(self.path[:-4] + ".joints.jsonl",
                                     time.strftime("%Y%m%d_%H%M%S", time.localtime(self.t0)) + f"_{os.getpid()}", name)
            self.rec.start()
        sys.stdout = self

    def phase(self, name):
        """지금 하는 단계 이름. 관절값 줄마다 붙음 (나중에 단계별로 자르는 용도)"""
        if self.rec:
            self.rec.phase = name
        self.note("단계: " + name)

    def note(self, text):
        """파일에만 남김"""
        if self.file and text.strip():
            try:
                self.file.write(time.strftime("%H:%M:%S ") + text.strip() + "\n")
                self.file.flush()
            except OSError:
                self.file = None

    def error(self, e):
        """오류 내용과 난 자리를 파일에 남김 (except 안에서 부를 것)"""
        self.last_error = " ".join(str(e).split())
        self.note(traceback.format_exc())

    def _show(self, text=None):
        """화면에 씀 (text 없으면 flush). 화면(웹 실행기·터미널)이 먼저 꺼졌으면 조용히 넘어감:
        여기서 오류가 나면 그 뒤의 로봇 정지 명령까지 못 감 (12-17 16:17 Broken pipe)"""
        try:
            if text is None:
                self.screen.flush()
            else:
                self.screen.write(text)
        except (OSError, ValueError):
            pass

    def write(self, text):
        self.note(text)
        if self.brief is None and not self.quiet:
            self._show(text)
            return len(text)
        self._buf += text
        while "\n" in self._buf:
            line, self._buf = self._buf.split("\n", 1)
            if self.brief.search(line) if self.brief else ALARM.search(line) or not QUIET.search(line):
                self._show(line + "\n")
        return len(text)

    def flush(self):
        if (self.brief is not None or self.quiet) and self._buf:      # 줄바꿈 없이 끝난 글 = input() 의 질문: 그대로 보임
            self._show(self._buf)
            self._buf = ""
        self._show()

    def __getattr__(self, name):
        return getattr(self.screen, name)

    def close(self, result):
        """result: 완료, 중단, 오류"""
        sys.stdout = self.screen
        joints = ""
        if self.rec:
            self.rec.stop(result)
            joints = f"관절값 {self.rec.rows}줄"
            if self.rec.error:
                joints += f" ({self.rec.error})"
            if self.rec.rows:
                try:
                    os.rename(self.rec.path, self.path[:-4] + f"_{result}.joints.jsonl")
                except OSError:
                    pass
            else:
                try:
                    os.remove(self.rec.path)          # 한 줄도 못 받았으면 빈 파일을 남기지 않음
                except OSError:
                    pass
        if not self.file:
            return
        try:
            self.file.close()
            done = self.path[:-4] + f"_{result}.log"
            os.rename(self.path, done)
            with open(os.path.join(LOG_DIR, "all_runs.log"), "a", encoding="utf-8") as f:
                f.write(f"{time.strftime('%Y-%m-%d %H:%M:%S', time.localtime(self.t0))} | {result} | {self.command} | "
                        f"{time.time() - self.t0:.0f}초 | {self.last_error or '-'} | {os.path.basename(done)} | {joints or '관절값 기록 안 함'}\n")
            self.screen.write(f"기록: {done}" + (f" ({joints})" if joints else "") + "\n")
        except OSError:
            pass
