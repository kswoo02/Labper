"""HMI 의 작업 시작·중단·이어서: 로봇 노트북 web_runner 의 상태를 보고 버튼과 문구를 정한다. ROS·Qt 를 모른다."""
ALIVE_S = 3.5                                  # web_runner 는 1초마다 상태를 보낸다
CMD_TOPIC, RUNNER_TOPIC = "/labper/cmd", "/labper/runner"      # labper/web_runner.py 와 같은 이름
PARTS = (("open", "뚜껑 열기"), ("pour", "붓기"), ("lid", "뚜껑 닫기"), ("shake", "섞기"))


class TaskState:
    def __init__(self):
        self.status, self.at = None, 0.0

    def on_status(self, status, now):
        """상태를 받아 두고, 알릴 일 [(레벨, 문구)] 를 돌려준다. 바뀔 때만 낸다."""
        prev, self.status, self.at = self.status, status, now
        out = []
        if status.get("waiting") and not (prev and prev.get("waiting")):
            out.append(("ERROR", f"작업이 멈춰 복구를 기다립니다: {status.get('wait_what', '')}"))
        if prev is None or status.get("state") != "idle":
            return out                                             # 처음 받은 옛 결과는 알리지 않음
        ended = prev.get("state") == "running"
        refused = status.get("result") == "거부" and (prev.get("id"), prev.get("result")) != (status.get("id"), "거부")
        result, message = status.get("result"), status.get("message", "")
        if refused:
            out.append(("WARN", f"작업 시작 거부: {message}"))
        elif ended and result == "완료":
            out.append(("INFO", "작업 완료"))
        elif ended and result:
            out.append(("WARN", f"작업 {result}: {message}"))
        return out

    def alive(self, now):
        return self.status is not None and now - self.at < ALIVE_S

    def running(self, now):
        return self.alive(now) and self.status.get("state") == "running"

    def waiting(self, now):
        return self.running(now) and bool(self.status.get("waiting"))

    def buttons(self, now, unlocked, robot_state, parts):
        idle = self.alive(now) and not self.running(now)
        return {"start": bool(unlocked and idle and robot_state == "STANDBY" and parts),
                "stop": self.running(now),                        # 멈추는 것은 잠겨 있어도 됨
                "resume": bool(unlocked and self.waiting(now))}

    def line(self, now):
        if not self.alive(now):
            return "실행 노드 꺼짐 · 로봇 노트북에서 ros2 run labper web_runner"
        if self.waiting(now):
            return f"멈춤 · 복구를 기다림: {self.status.get('wait_what', '')}"
        if self.running(now):
            return "작업 실행 중"
        return "시작할 수 있음" + (f" · 지난 결과: {self.status['result']}" if self.status.get("result") else "")
