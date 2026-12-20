"""실행 녹화(이 PC). 다른 PC 에서 labper 프로그램을 실행하면 /labper/run 토픽으로 시작·진행·끝을 알려 옴.
그동안만 /dsr01/joint_states 를 파일 하나에 쌓음: backend/data/runs/<run>_<이름>_<결과>.jsonl

신호 (std_msgs/String, JSON): {"run": 실행 id, "event": "start"|"alive"|"end", "name": 프로그램, "phase": 단계, "result": 완료/중단/오류}
 - alive 는 실행 중 2초마다 옴. start 를 놓쳐도 alive 로 시작함.
 - 신호가 timeout_s 동안 없으면 '끊김'으로 닫음. 다른 run 이 오면 앞의 것을 '끊김'으로 닫음.
RunRecorder 는 ROS 를 모르는 순수 로직이고, RunListener 가 ROS 구독 스레드를 맡음.
쓰기 오류는 삼킴 (녹화 때문에 로봇 동작이나 서버가 막히면 안 됨).
한 줄: {"t", "joints"[rad x6], "vel"[rad/s x6], "phase", 그리고 새로 읽었을 때만 "tcp"[mm,deg x6], "force"[x6], "ext"[Nm x6], "jt"[Nm x6]}
 vel 은 joint_states 토픽에서 그대로(부담 없음). tcp/force/ext/jt 는 dsr_controller2 서비스를 느리게 불러 얻는다 (ServicePoller).
 서비스 값은 RD2_RECORD_SERVICES=0 으로 끈다.
 "mt"(모터 토크)/"gt"(중력 토크)/"tcpf"(TCP 외력 [N, Nm], 서비스 force 와 같은 종류인데 토픽이라 막히지 않음) x6 은 dsr_controller2 의 /rt_topic/ 토픽에서 받는다. 드라이버 설정(use_rt_topic_pub, rt_topic_keys)이
 켜져 있을 때만 나오고, 꺼져 있으면 이 칸이 없을 뿐이다.
 tcp/ext/jt 도 /rt_topic/ 이 오면 토픽 값을 쓰고(서비스와 같은 값, 12-19 확인) 그 종류는 서비스로 묻지 않는다. 토픽이 RT_STALE_S 동안 안 오면 서비스로 돌아간다.
 force 도 같은 토픽(external_tcp_force)에서 받되 FORCE_PERIOD_S 마다 한 번만 적는다: HMI 가 단계별 최대 힘을 지난 실행(서비스로 1.25초마다 적은 것)과 비교하므로,
 더 자주 적으면 최대값이 커져 잘못 표시된다. 촘촘한 값은 tcpf 에 있다.
 "grip": 그리퍼 폭 [mm] (/dsr01/gripper_joint_states 의 손가락 각도로 구함). "err": [ {"level","group","code","msg"}, ... ] 는 로봇 오류(/dsr01/error, 일이 생길 때만).
 "probe": [ {...}, ... ] 는 로봇 PC 의 시험 프로그램(labper tilt_probe)이 /labper/probe 로 보낸 값(그 프로그램이 이미 읽은 힘·각도).
 이 PC 는 받아 적기만 함 (로봇에 더 묻지 않음). 줄 사이에 온 것을 모두 모아 다음 줄에 싣는다."""
import json
import math
import os
import sys
import threading
import time

from gripper import width_of
from weight import WeightEstimator

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "..", "labper", "src", "labper"))      # 앞에 둔다: 빌드된 옛 labper 가 먼저 잡히지 않게
from labper.runner_status import DEFAULT_DOMAIN, FULL_PROCESS, QOS_DEPTH, RUN_TOPIC, parse as parse_run      # noqa: E402,F401

from labper.names import JOINT_TOPIC, MOVING, STANDBY      # noqa: E402

PROBE_TOPIC = "/labper/probe"   # 시험 프로그램이 읽은 값 (std_msgs/String, JSON 하나)
DROP_ABORTED = tuple(x for x in os.environ.get("RD2_DROP_ABORTED", "pour_move").split(",") if x)   # '중단'으로 끝나면 저장하지 않을 프로그램
WEIGH_NAMES = ("pour_unit",) + FULL_PROCESS    # 병 무게를 추정할 프로그램 (시험용 tilt_probe 등은 화면 무게를 바꾸지 않음)
IGNORE_NAMES = tuple(x for x in os.environ.get("RD2_IGNORE_RUNS", "key_move").split(",") if x)   # 저장하지 않을 프로그램(손으로 움직이는 것)
CTRL = "/dsr01/dsr_controller2/"
RUNNING_STATES = (STANDBY, MOVING)       # STANDBY, MOVING 일 때만 로봇에 묻는다 (안전 정지·비상정지·서보 꺼짐 중에는 묻지 않음)
GRIP_TOPIC, ERROR_TOPIC = "/dsr01/gripper_joint_states", "/dsr01/error"
ERR_MAX = 50                  # 한 줄에 싣는 오류 수 (같은 오류가 쏟아질 때 대비)
RT_TOPICS = {"/rt_topic/actual_motor_torque": "mt", "/rt_topic/gravity_torque": "gt",
             "/rt_topic/actual_tcp_position": "tcp", "/rt_topic/external_joint_torque": "ext", "/rt_topic/actual_joint_torque": "jt",
             "/rt_topic/external_tcp_force": "tcpf"}       # 관절 온도(joint_temperature)는 이 로봇이 항상 -273.15 라 뺌       # 토픽 -> 녹화 줄의 칸 이름
RT_STALE_S = 2.0              # 토픽이 이만큼 안 오면 그 종류는 서비스로 묻는다
FORCE_PERIOD_S = 1.25         # 토픽 힘을 force 칸에 적는 간격 (서비스로 받던 때와 같게)


class RunRecorder:
    def __init__(self, out_dir, timeout_s=10.0, hz=10, on_closed=None, on_weight=None):
        self.on_closed = on_closed        # 파일이 닫히고 이름이 정해진 뒤 불림(경로). 업로드 연결용
        self.on_weight = on_weight        # 병 무게를 새로 재면 불림(결과 dict)
        self.weigher = WeightEstimator()
        self.out_dir, self.timeout_s, self.period = out_dir, timeout_s, 1.0 / hz
        self.lock = threading.Lock()
        self._joints = None
        self._vel = None
        self._rt_at = {}          # 종류 -> 토픽 값이 마지막으로 온 시각
        self._force_next = 0.0    # force 칸에 다음으로 적을 시각
        self._extra = {}          # 종류 -> 값 (아직 파일에 안 쓴 새 값)
        self._run = None          # {"id","name","phase","file","path","last","rows","next"}
        self.error = ""
        self.last_result = ""
        self.runs_done = 0

    def on_joint(self, joints, now=None, vel=None):
        self._joints = list(joints)
        self._vel = list(vel) if vel is not None else None

    def on_extra(self, kind, values):
        """서비스로 읽은 값(tcp/force/ext/jt). 다음에 쓰는 줄에 한 번 실린다."""
        with self.lock:
            self._extra[kind] = [round(float(v), 3) for v in values]

    def rt_fresh(self, kind, now):
        """이 종류의 값이 토픽으로 잘 들어오고 있나 (그러면 서비스로 묻지 않는다)"""
        return now - self._rt_at.get(kind, float("-inf")) <= RT_STALE_S

    def on_rt(self, kind, values, now=None):
        """/rt_topic/ 에서 온 값 6개. 토픽이 녹화 주기보다 빨라 줄마다 마지막 값만 실린다."""
        values = list(values)
        if len(values) == 6 and all(math.isfinite(v) for v in values):
            now = time.time() if now is None else now
            self._rt_at[kind] = now
            self.on_extra(kind, values)
            if kind == "tcpf":
                self._rt_at["force"] = now
                if self._run and now >= self._force_next:
                    self._force_next = now + FORCE_PERIOD_S
                    self.on_extra("force", values)

    def on_probe(self, item):
        """시험 프로그램이 보낸 값 하나(dict). 녹화 중일 때만 모아 두었다가 다음 줄에 목록으로 싣는다 (빠지는 값 없음)."""
        with self.lock:
            if self._run:
                self._extra.setdefault("probe", []).append(item)

    def on_grip(self, width):
        """그리퍼 폭 [mm]. 줄마다 마지막 값만 실린다."""
        if width is not None:
            with self.lock:
                self._extra["grip"] = width

    def on_error(self, level, group, code, text):
        """로봇 오류 하나. 녹화 중일 때만 모아 다음 줄에 싣는다 (닫힐 때 남은 것도 _close 가 적는다)."""
        with self.lock:
            if self._run:
                e = self._extra.setdefault("err", [])
                if len(e) < ERR_MAX:
                    e.append({"level": int(level), "group": int(group), "code": int(code), "msg": str(text)})

    def on_message(self, msg, now=None):
        now = time.time() if now is None else now
        rid, ev = msg.get("run"), msg.get("event")
        if not rid or msg.get("name") in IGNORE_NAMES:
            return                                    # 무시하는 프로그램은 녹화 중인 다른 실행도 건드리지 않는다
        with self.lock:
            if ev == "end":
                if self._run and self._run["id"] == rid:
                    self._close(msg.get("result") or "완료")
                return
            if self._run and self._run["id"] != rid:
                self._close("끊김")
            if not self._run:
                self._extra = {}
                self._force_next = 0.0
                self.weigher.reset()
                self._run = {"id": rid, "name": msg.get("name") or "run", "phase": "", "file": None,
                             "path": None, "last": now, "rows": 0, "next": 0.0, "started": now}
            self._run["last"] = now
            self._run["phase"] = msg.get("phase") or ""

    def tick(self, now=None):
        now = time.time() if now is None else now
        with self.lock:
            r = self._run
            if not r:
                return
            if now - r["last"] > self.timeout_s:
                self._close("끊김")
                return
            if self._joints is None or now < r["next"]:
                return
            r["next"] = now + self.period
            try:
                if r["file"] is None:
                    os.makedirs(self.out_dir, exist_ok=True)
                    r["path"] = os.path.join(self.out_dir, f"{r['id']}_{r['name']}.jsonl")
                    r["file"] = open(r["path"], "w", encoding="utf-8", buffering=1)
                row = {"t": round(now, 3), "joints": [round(v, 5) for v in self._joints]}
                if self._vel is not None:
                    row["vel"] = [round(v, 4) for v in self._vel]
                force, jt = self._extra.get("force"), self._extra.get("jt")
                row.update(self._extra); self._extra = {}
                if r["phase"]:
                    row["phase"] = r["phase"]
                r["file"].write(json.dumps(row, ensure_ascii=False) + "\n")
                r["rows"] += 1
                if r["name"] in WEIGH_NAMES:
                    self._weigh(self.weigher.feed(r["phase"], force, jt))
            except Exception as e:
                self.error = f"수집 실패: {e}"

    def _weigh(self, result):
        if result and self.on_weight:
            try:
                self.on_weight(dict(result, run=self._run["id"], name=self._run["name"]))
            except Exception as e:
                self.error = f"무게 알림 실패: {e}"

    def _close(self, result):
        self._weigh(self.weigher.finish())
        r, self._run = self._run, None
        if not r:
            return
        left, self._extra = self._extra.get("err"), {}
        if left and r["file"] and self._joints is not None:      # 멈추기 직전에 온 오류가 빠지지 않게
            try:
                row = {"t": round(max(r["last"], r["next"] - self.period), 3), "joints": [round(v, 5) for v in self._joints], "err": left}
                if r["phase"]:
                    row["phase"] = r["phase"]
                r["file"].write(json.dumps(row, ensure_ascii=False) + "\n")
                r["rows"] += 1
            except Exception as e:
                self.error = f"수집 실패: {e}"
        self.runs_done += 1
        self.last_result = f"{r['name']} {result} ({r['rows']}줄)"
        if r["file"] and result == "중단" and r["name"] in DROP_ABORTED:
            try:                                      # 도중에 멈춘 기록은 쓸모가 없어 남기지 않는다 (사용자 요청)
                r["file"].close()
                os.remove(r["path"])
                self.last_result += " - 저장 안 함"
            except Exception as e:
                self.error = f"중단 기록 삭제 실패: {e}"
            return
        if r["file"]:
            try:
                r["file"].close()
                final = r["path"][:-6] + f"_{result}.jsonl"
                os.rename(r["path"], final)
                if self.on_closed:
                    self.on_closed(final)
            except Exception as e:
                self.error = f"파일 닫기 실패: {e}"

    def status(self):
        r = self._run
        return {"recording": bool(r), "name": r["name"] if r else "", "phase": r["phase"] if r else "",
                "started": r["started"] if r else None,
                "rows": r["rows"] if r else 0, "runs_done": self.runs_done,
                "last": self.last_result, "error": self.error}


class ServicePoller:
    """실행 녹화 중에만, dsr_controller2 에 느리게 물어서 TCP 위치·외력·외부 토크·관절 토크를 모은다.

    컨트롤러는 서비스를 한 번에 하나씩 처리한다(하나가 막히면 정지·이동도 늦어진다). 그래서
      - 한 번에 요청 하나만 보낸다. 응답이 timeout_s 안에 안 오면 포기하고 backoff_s 동안 쉰다.
      - 가장 가벼운 get_robot_state 를 한 바퀴에 한 번 먼저 보내, STANDBY·MOVING 이 아니면(비상정지 등) 더 묻지 않는다.
      - 요청 사이를 period_s/4 띄운다 (값마다 대략 period_s 마다 갱신).
    send(kind, callback) 은 비동기로 요청하고, 응답이 오면 callback(kind, 값 목록 또는 None) 을 부른다. (ROS 를 모르게 둬서 시험하기 쉽다.)"""
    ORDER = ("state", "tcp", "force", "ext", "jt")

    def __init__(self, rec, send, period_s=1.0, timeout_s=2.0, backoff_s=5.0):
        self.rec, self.send = rec, send
        self.gap, self.timeout_s, self.backoff_s = period_s / 4.0, timeout_s, backoff_s
        self._i = 0
        self._inflight = None          # (종류, 보낸 시각)
        self._next = 0.0
        self._ok = False               # 마지막 상태 조회에서 움직여도 되는 상태였나
        self.sent = self.timeouts = 0

    def poll(self, now=None):
        now = time.time() if now is None else now
        if not self.rec.status()["recording"]:
            self._inflight, self._i, self._ok = None, 0, False
            return
        if self._inflight:
            if now - self._inflight[1] <= self.timeout_s:
                return
            self._inflight = None          # 응답이 없다: 더 보내지 않고 쉰다
            self.timeouts += 1
            self._next = now + self.backoff_s
            return
        if now < self._next:
            return
        kind = self.ORDER[self._i % len(self.ORDER)]
        if kind != "state" and not self._ok:
            self._i = 0; kind = "state"       # 상태가 정상이어야 다른 값을 묻는다
        self._i += 1
        if kind != "state" and self.rec.rt_fresh(kind, now):
            self._next = now + self.gap       # 토픽으로 오는 값은 묻지 않고 차례만 넘긴다 (남은 서비스를 더 자주 부르지 않게)
            return
        self._inflight = (kind, now)
        self._next = now + self.gap
        self.sent += 1
        try:
            self.send(kind, self._done)
        except Exception as e:
            self._inflight = None
            self.rec.error = f"서비스 요청 실패: {e}"

    def _done(self, kind, values):
        if self._inflight and self._inflight[0] == kind:
            self._inflight = None
        if values is None:
            return
        if kind == "state":
            self._ok = bool(values) and int(values[0]) in RUNNING_STATES
        elif self._ok:
            self.rec.on_extra(kind, values)


class RunListener:
    """ROS 구독 스레드. 서버와 별개의 컨텍스트라 DsrDriver 의 노드·executor 와 섞이지 않는다.
    녹화 중에만 ServicePoller 로 서비스를 느리게 부른다 (RD2_RECORD_SERVICES=0 이면 안 부름)."""

    def __init__(self, recorder):
        self.rec = recorder
        self._stop = threading.Event()
        self._thread = None
        self._fast_subs = []           # 녹화 중에만 있는 구독

    def start(self):
        self._thread = threading.Thread(target=self._run, daemon=True)
        self._thread.start()

    def _run(self):
        ctx = node = None
        try:
            import rclpy
            from rclpy.executors import SingleThreadedExecutor
            from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
            from rclpy.signals import SignalHandlerOptions
            from sensor_msgs.msg import JointState
            from std_msgs.msg import Float64MultiArray, String
            ctx = rclpy.Context()
            rclpy.init(context=ctx, domain_id=int(os.environ.get("ROS_DOMAIN_ID", DEFAULT_DOMAIN)),
                       signal_handler_options=SignalHandlerOptions.NO)
            node = rclpy.create_node("labper_run_listener", context=ctx)
            qos = QoSProfile(depth=50, reliability=ReliabilityPolicy.RELIABLE,
                             durability=DurabilityPolicy.TRANSIENT_LOCAL)
            node.create_subscription(String, RUN_TOPIC, self._on_run, qos)
            node.create_subscription(JointState, JOINT_TOPIC, self._on_joint, 10)
            try:
                from dsr_msgs2.msg import RobotError
                node.create_subscription(RobotError, ERROR_TOPIC, self._on_error, 100)
            except Exception as e:
                self.rec.error = f"로봇 오류 기록 끔(dsr_msgs2 없음): {e}"
            node.create_subscription(String, PROBE_TOPIC, self._on_probe, 100)
            fast = [(JointState, GRIP_TOPIC, lambda m: self.rec.on_grip(width_of(m.name, m.position)))]
            fast += [(Float64MultiArray, topic, lambda m, k=kind: self.rec.on_rt(k, m.data)) for topic, kind in RT_TOPICS.items()]
            ex = SingleThreadedExecutor(context=ctx)
            ex.add_node(node)
            poller = self._make_poller(node)
            while not self._stop.is_set():
                ex.spin_once(timeout_sec=0.05)
                self._sync_fast(node, fast)
                self.rec.tick()
                if poller:
                    poller.poll()
        except Exception as e:
            self.rec.error = f"수신 중단: {e}"
        finally:
            for fn in (lambda: node and node.destroy_node(), lambda: ctx and ctx.shutdown()):
                try:
                    fn()
                except Exception:
                    pass

    def _sync_fast(self, node, fast):
        """자주 오는 토픽(RT 100 Hz x6, 그리퍼 50 Hz)은 녹화 중에만 구독한다. 늘 받으면 대기 중에도 CPU 를 코어의 1/3 쯤 쓴다 (12-19 측정)."""
        recording = self.rec.status()["recording"]
        if recording and not self._fast_subs:
            self._fast_subs = [node.create_subscription(typ, topic, cb, 10) for typ, topic, cb in fast]
        elif not recording and self._fast_subs:
            for s in self._fast_subs:
                node.destroy_subscription(s)
            self._fast_subs = []

    def _make_poller(self, node):
        if os.environ.get("RD2_RECORD_SERVICES", "1") == "0":
            return None
        try:
            from dsr_msgs2.srv import GetCurrentPosx, GetExternalTorque, GetJointTorque, GetRobotState, GetToolForce
        except Exception as e:
            self.rec.error = f"서비스 값 기록 끔(dsr_msgs2 없음): {e}"
            return None
        specs = {"state": (GetRobotState, "system/get_robot_state", lambda r: [r.robot_state] if r.success else None),
                 "tcp": (GetCurrentPosx, "aux_control/get_current_posx",
                         lambda r: list(r.task_pos_info[0].data[:6]) if r.success and r.task_pos_info else None),
                 "force": (GetToolForce, "aux_control/get_tool_force", lambda r: list(r.tool_force[:6]) if r.success else None),
                 "ext": (GetExternalTorque, "aux_control/get_external_torque", lambda r: list(r.ext_torque[:6]) if r.success else None),
                 "jt": (GetJointTorque, "aux_control/get_joint_torque", lambda r: list(r.jts[:6]) if r.success else None)}
        clients = {k: node.create_client(t, CTRL + name) for k, (t, name, _) in specs.items()}

        def send(kind, cb):
            typ, _, parse = specs[kind]
            cli = clients[kind]
            if not cli.service_is_ready():
                cb(kind, None); return
            req = typ.Request()
            if kind == "tcp":
                req.ref = 0
            elif kind == "force":
                req.ref = 0
            fut = cli.call_async(req)

            def done(f):
                try:
                    cb(kind, parse(f.result()))
                except Exception:
                    cb(kind, None)
            fut.add_done_callback(done)
        return ServicePoller(self.rec, send)

    def _on_run(self, msg):
        try:
            d = parse_run(msg.data)
            if d is None:
                raise ValueError("JSON 아님")
            self.rec.on_message(d)
        except Exception as e:
            self.rec.error = f"신호 해석 실패: {e}"

    def _on_probe(self, msg):
        try:
            item = json.loads(msg.data)
            if isinstance(item, dict):
                self.rec.on_probe(item)
        except Exception as e:
            self.rec.error = f"시험 값 해석 실패: {e}"

    def _on_error(self, msg):
        try:
            self.rec.on_error(msg.level, msg.group, msg.code, " ".join(t for t in (msg.msg1, msg.msg2, msg.msg3) if t))
        except Exception as e:
            self.rec.error = f"로봇 오류 해석 실패: {e}"

    def _on_joint(self, msg):
        if not any(msg.position):           # 전부 0 인 메시지는 다른 발행자의 기본값
            return
        pos = dict(zip(msg.name, msg.position))
        vel = dict(zip(msg.name, msg.velocity)) if len(msg.velocity) == len(msg.name) else {}
        try:
            names = [f"joint_{i}" for i in range(1, 7)]
            v = [float(vel[n]) for n in names] if all(n in vel for n in names) else None
            if v is not None and any(x != x for x in v):      # NaN 이면 버림
                v = None
            self.rec.on_joint([float(pos[n]) for n in names], vel=v)
        except KeyError:
            pass

    def stop(self):
        self._stop.set()
        if self._thread:
            self._thread.join(timeout=2.0)
