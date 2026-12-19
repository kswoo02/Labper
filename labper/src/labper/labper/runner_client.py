# -*- coding: utf-8 -*-
"""web_runner 에 시작·중단·이어서를 보냄. 웹 서버(backend)와 HMI 가 같이 씀.
  시작: ROS 2 액션 /labper/run_process,  이어서: 서비스 /labper/resume_run
  중단: 토픽 /labper/cmd (누가 시작했든 멈출 수 있고, 답을 기다리지 않고 바로 나감)
labper_msgs 가 없거나 web_runner 가 옛 코드면 시작·이어서도 예전처럼 토픽으로 보냄. 한 번에 한 길로만 보냄 (두 번 시작하지 않게).
진행과 결과는 /labper/runner 토픽으로 봄 (다른 곳에서 시작한 작업도 보이게). 거부된 이유도 거기에 나옴.
모든 함수는 기다리지 않고 바로 돌아옴. 로봇에는 직접 명령하지 않음."""
import json

CMD_TOPIC, ACTION, RESUME_SRV = "/labper/cmd", "/labper/run_process", "/labper/resume_run"


class RunnerClient:
    def __init__(self, node, log=print):
        from std_msgs.msg import String
        self.log, self._String, self.id = log, String, ""
        self._pub = node.create_publisher(String, CMD_TOPIC, 10)
        self._action = self._resume = None
        try:
            from labper_msgs.action import RunProcess
            from labper_msgs.srv import ResumeRun
            from rclpy.action import ActionClient
        except ImportError:
            log("labper_msgs 가 없어 시작·이어서를 토픽으로 보냄 (labper 를 빌드하면 액션을 씀)")
            return
        self._RunProcess, self._ResumeRun = RunProcess, ResumeRun
        self._action = ActionClient(node, RunProcess, ACTION)
        self._resume = node.create_client(ResumeRun, RESUME_SRV)

    def _send(self, cmd):
        self._pub.publish(self._String(data=json.dumps(cmd, ensure_ascii=False)))

    def send(self, cmd):
        """{"type": "start"|"stop"|"resume", ...} (모양은 web_runner 맨 위 설명)"""
        {"start": self.start, "stop": self.stop, "resume": self.resume}[cmd["type"]](cmd)

    def start(self, cmd):
        self.id = str(cmd["id"])
        if self._action is None or not self._action.server_is_ready():
            return self._send(cmd)
        cups = [k for k in "abc" if cmd.get(k) is not None]
        goal = self._RunProcess.Goal(id=self.id, parts=list(cmd["parts"]), cups=cups, grams=[float(cmd[k]) for k in cups])
        self._action.send_goal_async(goal).add_done_callback(self._started)

    def _started(self, future):
        try:
            if not future.result().accepted:
                self.log("실행 노드가 시작을 거부함")
        except Exception as e:
            self.log(f"시작 답을 받지 못함: {e}")

    def stop(self, cmd=None):
        # 중단(토픽)이 시작(액션)보다 먼저 닿아도 그 작업이 나중에 시작되지 않게 번호를 같이 보냄
        self._send({"type": "stop", "id": self.id})

    def resume(self, cmd=None, rid=""):
        rid = rid or (cmd or {}).get("id") or self.id
        if self._resume is None or not self._resume.service_is_ready():
            return self._send({"type": "resume"})
        self._resume.call_async(self._ResumeRun.Request(id=rid)).add_done_callback(self._resumed)

    def _resumed(self, future):
        try:
            r = future.result()
            if not r.success:
                self.log(f"이어서 하기가 거부됨: {r.message}")
        except Exception as e:
            self.log(f"이어서 하기 답을 받지 못함: {e}")
