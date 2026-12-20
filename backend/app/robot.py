"""랩퍼 로봇 연결. DsrDriver 는 실제 M0609: 관절값 구독, 정지, 로봇 노트북의 실행 노드(labper web_runner)에 시작/중단 전달.

동작 자체는 여기서 하지 않는다 (로봇 노트북의 full_process 가 한다).
DsrDriver 는 ROS2 환경(sod)이 적용된 터미널에서만 import 가 된다.
"""
import json
import os
import sys
import threading
import time

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "..", "labper", "src", "labper"))      # labper.runner_client, runner_status
from labper.runner_status import QOS_DEPTH, RUN_TOPIC, RUNNER_TOPIC, alive as runner_alive, parse as parse_run      # noqa: E402  (HMI 와 같은 기준)



class RobotError(Exception):
    pass


# 컨트롤러 서비스는 dsr_controller2 를 통한다 (CLAUDE.md). 접두어 없는 motion/move_stop 은 컨트롤러가 받는 이름이 아니라 정지가 닿지 않았다 (12-15)
CONTROLLER = "dsr_controller2/"
STOP_SRV, SERVO_OFF_SRV = CONTROLLER + "motion/move_stop", CONTROLLER + "system/servo_off"
CONTROL_SRV = CONTROLLER + "system/set_robot_control"


class DsrDriver:
    """두산 M0609. 이 PC 에서 DSR_ROBOT2 를 부르면 DDS 로 로봇 노트북에 전달된다."""
    name = "실제 로봇"
    ROBOT_ID, ROBOT_MODEL = "dsr01", "m0609"

    def __init__(self):
        self._dsr = self._node = None
        self._connected = False
        self._joints = None
        self._runner, self._runner_at = None, 0.0
        self._gripper = (None, 0.0)             # 연결 전에 화면이 먼저 물어도 오류가 나지 않게 여기서 만든다
        self.connect_step = ""                  # 연결하다 멈춘 곳을 서버 로그에 남기려고 지금 단계를 적어 둔다

    TOOL, TCP = "Tool Weight", "GripperDA_v1"    # 펜던트에 등록된 이름

    # ---- 연결 ----
    def connect(self):
        import rclpy
        import DR_init
        # 클래스 안에서 DR_init.__dsr__id 처럼 쓰면 이름이 _DsrDriver__dsr__id 로 바뀌므로 setattr 로 넣는다
        setattr(DR_init, "__dsr__id", self.ROBOT_ID)
        setattr(DR_init, "__dsr__model", self.ROBOT_MODEL)
        if not rclpy.ok():
            rclpy.init()
        node = rclpy.create_node("labper_motion", namespace=self.ROBOT_ID)
        setattr(DR_init, "__dsr__node", node)
        import DSR_ROBOT2 as dsr
        self._dsr, self._node = dsr, node

        self.connect_step = "서비스 찾기"
        for client in (dsr._ros2_set_current_tool, dsr._ros2_set_current_tcp):
            if not client.wait_for_service(timeout_sec=5.0):
                raise RobotError(f"로봇 서비스에 연결되지 않습니다: {client.srv_name}")
        self._prepare(dsr, node)
        from dsr_msgs2.srv import SetRobotControl
        self._control_node, self._control_cli = node, node.create_client(SetRobotControl, CONTROL_SRV)
        self.connect_step = "정지·신호 통신 만들기"
        self._start_stop_channel()
        self.connect_step = ""
        self._connected = True
        return True

    ASK_S, ASK_TRIES = 3.0, 3                   # 답이 사라지는 일이 있어(드라이버 로그 "failed to send response (timeout)") 이만큼 기다리고 다시 묻는다

    def _ask(self, node, client, step, tries=ASK_TRIES, **fields):
        """연결할 때 쓰는 서비스 호출. DSR_ROBOT2 함수는 답이 사라지면 끝없이 기다려서 쓰지 않는다. 여기서 부르는 것은 다시 보내도 되는 것뿐이다."""
        import rclpy
        self.connect_step = step
        for _ in range(tries):
            future = client.call_async(client.srv_type.Request(**fields))
            rclpy.spin_until_future_complete(node, future, timeout_sec=self.ASK_S)
            if future.done():
                return future.result()
            client.remove_pending_request(future)
            print(f"[robot] {step}: {self.ASK_S:g}초 동안 답이 없어 다시 물음", flush=True)
        raise RobotError(f"로봇이 응답하지 않습니다 ({step})")

    def _prepare(self, dsr, node):
        """툴·TCP 를 확인하고 다를 때만 설정한다. 설정은 수동 모드에서만 되는데, 모드를 바꾸면 도는 작업에 영향을 준다 (12-19 cup_pour 도중 수동 모드로 바뀜)."""
        state = self._ask(node, dsr._ros2_get_robot_state, "로봇 상태 묻기")
        tool = self._ask(node, dsr._ros2_get_current_tool, "툴 묻기").info
        tcp = self._ask(node, dsr._ros2_get_current_tcp, "TCP 묻기").info
        if (tool, tcp) == (self.TOOL, self.TCP):
            return
        if state.robot_state == 2:
            raise RobotError("로봇이 움직이는 중이라 툴·TCP 를 설정하지 않음")
        print(f"[robot] 툴·TCP 가 달라 설정함: {tool!r}, {tcp!r}", flush=True)
        try:
            self._ask(node, dsr._ros2_set_robot_mode, "수동 모드로 바꾸기", robot_mode=0)
            ok = (self._ask(node, dsr._ros2_set_current_tool, "툴 설정", name=self.TOOL).success
                  and self._ask(node, dsr._ros2_set_current_tcp, "TCP 설정", name=self.TCP).success)
        finally:
            auto = self._ask(node, dsr._ros2_set_robot_mode, "자동 모드로 되돌리기", robot_mode=1).success
        if not (ok and auto):
            raise RobotError("툴/TCP 설정 실패 (펜던트에 Tool Weight, GripperDA_v1 등록 필요)")

    def _start_stop_channel(self):
        """정지·관절값·실행 노드 통신용 노드. 따로 도는 스레드라 다른 호출을 기다리는 중에도 정지를 보낼 수 있다."""
        import rclpy
        from rclpy.executors import SingleThreadedExecutor
        from dsr_msgs2.srv import MoveStop, ServoOff
        self._MoveStop, self._ServoOff = MoveStop, ServoOff
        self._stop_node = rclpy.create_node("labper_stop", namespace=self.ROBOT_ID)
        self._stop_cli = self._stop_node.create_client(MoveStop, STOP_SRV)
        self._servo_off_cli = self._stop_node.create_client(ServoOff, SERVO_OFF_SRV)
        # 실제 관절값: dsr_controller2 가 내는 /dsr01/joint_states 를 그대로 구독한다
        from sensor_msgs.msg import JointState
        self._joints = None
        self._stop_node.create_subscription(JointState, "joint_states", self._on_joint_states, 10)
        self._stop_node.create_subscription(JointState, "gripper_joint_states", self._on_gripper, 10)
        self._alarm = None                      # 컨트롤러가 낸 마지막 경고·오류 (웹 맨 위에 보임)
        try:
            from dsr_msgs2.msg import RobotError
            self._stop_node.create_subscription(RobotError, "error", self._on_alarm, 100)
        except Exception:
            pass
        from std_msgs.msg import String
        from labper.runner_client import RunnerClient
        self._runner_client = RunnerClient(self._stop_node, log=lambda t: print(f"[robot] {t}", flush=True))      # 시작·중단·이어서
        self._stop_node.create_subscription(String, RUNNER_TOPIC, self._on_runner, 10)
        # 컵·통이 없어 기다리는 중인지: 로봇 프로그램의 실행 신호를 직접 듣는다 (터미널에서 돌린 것도, 수집기가 없어도 보이게)
        from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
        self._stop_node.create_subscription(String, RUN_TOPIC, self._on_run, QoSProfile(
            depth=50, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self._stop_exec = SingleThreadedExecutor()
        self._stop_exec.add_node(self._stop_node)
        threading.Thread(target=self._stop_exec.spin, daemon=True).start()

    def _on_joint_states(self, msg):
        # /dsr01/joint_states 에는 발행자가 둘이다: joint_state_broadcaster(실제 값)와
        # joint_state_publisher(기본값 0). 후자의 전부 0 메시지가 실제 값을 덮지 않게 건너뛴다.
        if not any(msg.position):
            return
        pos = dict(zip(msg.name, msg.position))
        try:
            self._joints = [float(pos[f"joint_{i}"]) for i in range(1, 7)]   # rad
        except KeyError:
            pass

    GRIPPER_FRESH_S = 1.5                       # 이 시간 안에 받은 폭만 씀

    def _on_gripper(self, msg):
        from gripper import width_of
        w = width_of(list(msg.name), list(msg.position))
        if w is not None:
            self._gripper = (w, time.monotonic())

    def gripper(self):
        """그리퍼 폭 [mm]. 토픽이 안 오거나 오래됐으면 None."""
        w, at = self._gripper
        return w if w is not None and time.monotonic() - at < self.GRIPPER_FRESH_S else None

    ALARM_LEVEL = {2: "경고", 3: "오류"}       # 1(정보)은 알람으로 보이지 않음
    ALARM_KEEP_S = 600.0                        # 이 시간이 지나면 화면에서 내림
    ALARM_TITLE = {9011: "충돌이 감지되었습니다"}   # 화면에 쓸 짧은 말 (코드 번호 -> 뜻). 뜻을 확인한 것만 적는다. 나머지는 원문(영어·숫자)을 화면에 안 쓰고 서버 로그와 HMI 로그에 남긴다

    def _on_alarm(self, msg):
        level = self.ALARM_LEVEL.get(msg.level)
        if not level:
            return
        text = " ".join(t.strip() for t in (msg.msg1, msg.msg2, msg.msg3) if t and t.strip())
        self._alarm = {"id": time.time(), "level": level, "group": int(msg.group), "code": int(msg.code), "text": text,
                       "title": self.ALARM_TITLE.get(int(msg.code), f"로봇 {level}가 발생했습니다")}
        print(f"[robot] 컨트롤러 {level} (그룹 {int(msg.group)}, 코드 {int(msg.code)}): {text}", flush=True)

    def alarm(self):
        """컨트롤러가 낸 가장 최근 경고·오류 {id, level, group, code, text}. 없거나 오래됐으면 None"""
        a = getattr(self, "_alarm", None)
        return a if a and time.time() - a["id"] < self.ALARM_KEEP_S else None

    MISSING_WORD = "통이 없음"                # full_process 가 컵·통을 기다릴 때 단계 이름에 넣는 말
    MISSING_KEEP_S = 4.0                      # 신호는 1초마다 온다. 이만큼 안 오면 기다리는 것으로 보지 않음

    def _on_run(self, msg):
        d = parse_run(msg.data)
        if d is None:
            return
        run, phase = d["run"], d["phase"]
        if d.get("event") != "end" and self.MISSING_WORD in phase:
            self._missing = {"run": run, "what": phase[phase.index(self.MISSING_WORD):], "at": time.time()}
        elif (getattr(self, "_missing", None) or {}).get("run") == run:
            self._missing = None

    def missing(self):
        """컵·통이 없어 기다리는 중이면 그 말("통이 없음: C 자리 .."), 아니면 빈 글."""
        m = getattr(self, "_missing", None)
        return m["what"] if m and time.time() - m["at"] < self.MISSING_KEEP_S else ""

    def joints(self):
        """실제 로봇 관절각 [rad] 6개. 아직 못 받았으면 None."""
        return self._joints

    def robot_state(self):
        """dsr_controller2 의 system/get_robot_state 로 묻는다. 번호(0~15), 못 받으면 None."""
        if not self._connected:
            return None
        # DSR_ROBOT2.get_robot_state() 는 답이 올 때까지 끝없이 기다린다. 묻는 중에 로봇 연결(sodreal)이 꺼지면 서버의 lock 을 쥔 채 굳어 비상정지 해제도 못 보냈다 (12-20)
        cli = self._dsr._ros2_get_robot_state
        try:
            if not cli.service_is_ready():
                return None
            return int(self._ask(self._node, cli, "로봇 상태 묻기", tries=2).robot_state)
        except Exception:
            return None

    def release(self, state):
        """비상정지·보호 정지 풀기 = 서보 켜기. HMI 의 '비상정지 해제' 와 같은 서비스와 값이다. 로봇은 움직이지 않는다.
        한 번만 보낸다: 다시 보내다가 그 사이 누른 비상정지를 풀어 버리지 않게. 풀렸는지는 robot_state() 로 본다."""
        self._ask(self._control_node, self._control_cli, "서보 켜기", tries=1,
                  robot_control=3 if state == 3 else 2)

    # ---- 실행 노드 ----
    def _on_runner(self, msg):
        try:
            d = json.loads(msg.data)
        except ValueError:
            return
        if isinstance(d, dict):
            self._runner, self._runner_at = d, time.monotonic()

    def runner_status(self):
        """로봇 노트북 실행 노드의 마지막 상태. 없거나 오래됐으면 None."""
        return self._runner if runner_alive(self._runner_at, time.monotonic()) else None

    def _send(self, cmd):
        self._runner_client.send(cmd)

    def start_process(self, rid, parts, goals):
        """goals: 컵마다 쏟을 자갈 g (full_process a= b=) {"a": g, "b": g}. 컵 무게는 보내지 않는다 (full_process 가 든 직후 로봇이 잰 값으로 시작함. 못 재면 안 부음)"""
        self._send({"type": "start", "id": rid, "parts": parts, **goals, "resume": True})   # 충돌로 멈추면 끝내지 않고 복구 답을 기다림

    def resume(self):
        """충돌로 멈춰 답을 기다리는 실행에 '복구하고 이어서' 를 보낸다."""
        self._send({"type": "resume", "id": (getattr(self, "_runner", None) or {}).get("id", "")})     # 다른 곳에서 시작한 작업일 수도 있어 지금 도는 번호로

    def stop(self, stop_mode=1):
        """stop_mode: 1=DR_QSTOP (일반 중단), 0=DR_QSTOP_STO (비상정지, HMI 와 같음)"""
        if not self._connected:               # 연결 전에는 보낼 통로가 없다
            return
        self._send({"type": "stop"})          # 먼저 프로그램을 중단시키고(다음 동작을 안 보내게), 지금 동작도 끊는다
        if self._stop_cli.service_is_ready():
            req = self._MoveStop.Request()
            req.stop_mode = stop_mode
            self._stop_cli.call_async(req)

    def estop(self):
        """비상정지: 프로그램을 끊고 지금 동작을 멈춘 뒤 서보도 꺼서, 화면의 비상정지와 로봇이 같은 상태(서보 꺼짐)가 되게 한다.
        풀 때는 서보 켜기가 필요하다 (웹과 HMI 의 '비상정지 해제')."""
        self.stop(stop_mode=0)                # 12-19: HMI 비상정지와 같은 DR_QSTOP_STO
        if self._connected and self._servo_off_cli.service_is_ready():
            req = self._ServoOff.Request()
            req.stop_type = 0   # STOP_TYPE_QUICK_STO
            self._servo_off_cli.call_async(req)

    def close(self):
        import rclpy
        try:
            self._stop_exec.shutdown()
        except Exception:
            pass
        if rclpy.ok():
            rclpy.shutdown()
