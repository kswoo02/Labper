"""HMI 의 작업 시작·중단·이어서: 로봇 노트북 web_runner 의 상태를 보고 버튼과 문구를 정한다. ROS·Qt 를 모른다."""
GOAL_DEFAULT = 50     # 컵마다 붓는 양 (g). 범위(GOAL_MIN~GOAL_MAX)는 labper/runner_status.py


import os
import sys
sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "labper", "src", "labper"))      # 앞에 둔다: 빌드된 옛 labper 설치본이 먼저 잡히면 새 파일(runner_status)을 못 찾는다 (backend 와 같은 방식)
from labper.runner_status import ALIVE_S, GOAL_MAX, GOAL_MIN, PICK_N, RUNNER_TOPIC, part_of, restart_parts, version_differs      # noqa: E402,F401  (웹 서버와 같은 해석)
from labper.code_version import code_version      # noqa: E402
from labper.names import MIX_KEYS, PART_KEYS, STEP_NAME, WIPE_KEY      # noqa: E402

PARTS = tuple((k, STEP_NAME[k]) for k in PART_KEYS)
MIX_PARTS = tuple((k, STEP_NAME[k]) for k in MIX_KEYS)      # '작업 시작' 이 하는 부분. 12-18 사용자: 웹처럼 바닥 닦기는 빼고 '바닥 닦기' 버튼으로 따로
WIPE_PARTS = ((WIPE_KEY, STEP_NAME[WIPE_KEY]),)


VERSION = code_version()     # 이 화면을 켤 때의 labper 코드 버전


def make_runner_client(node, log):
    """web_runner 에 명령을 보내는 것 (labper/runner_client.py, 웹 서버와 같이 씀)"""
    import os
    import sys
    sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "labper", "src", "labper"))      # 앞에 둔다: 빌드된 옛 labper 설치본이 먼저 잡히면 새 파일(runner_status)을 못 찾는다 (backend 와 같은 방식)
    from labper.runner_client import RunnerClient
    return RunnerClient(node, log)


def start_command(rid, parts, grams, bottles="AB"):
    """web_runner 에 보낼 시작 명령. grams: {"a": g, "b": g, "c": g}, bottles: 부을 컵 ("AB", "AC", "A" 처럼 A·B·C 중)."""
    cmd = {"type": "start", "id": rid, "parts": list(parts), "resume": True}
    if "pour" in parts:
        cmd.update({k: grams[k] for k in ("a", "b", "c") if k.upper() in bottles})
    return cmd


class TaskState:
    def __init__(self):
        self.status, self.at = None, 0.0

    def on_status(self, status, now):
        """상태를 받아 두고, 알릴 일 [(레벨, 문구)] 를 돌려준다. 바뀔 때만 낸다."""
        prev, self.status, self.at = self.status, status, now
        out = []
        if version_differs(VERSION, status) and status["version"] != (prev or {}).get("version"):
            out.append(("WARN", f"코드 버전이 다릅니다: 로봇 PC {status['version']}, 이 화면 {VERSION}"))
        if status.get("waiting") and not (prev and prev.get("waiting")):
            out.append(("ERROR", f"작업이 멈춰 복구를 기다립니다: {status.get('wait_what', '')}"))
        if prev is None or status.get("state") != "idle":
            return out                                             # 처음 받은 옛 결과는 알리지 않음
        ended = prev.get("state") == "running"
        refused = status.get("result") == "거부" and (prev.get("id"), prev.get("result")) != (status.get("id"), "거부")
        result, message = status.get("result"), status.get("message", "")
        phase = status.get("phase") or ""
        at = f" (멈춘 단계: {phase})" if phase else ""          # 어느 과정에서 안 됐는지
        if refused:
            out.append(("WARN", f"작업 시작 거부: {message}"))
        elif ended and result == "완료":
            out.append(("INFO", "작업 완료"))
        elif ended and result:
            out.append(("ERROR" if result == "오류" else "WARN", f"작업 {result}: {message}{at}"))
        return out

    def alive(self, now):
        return self.status is not None and now - self.at < ALIVE_S

    def running(self, now):
        return self.alive(now) and self.status.get("state") == "running"

    def waiting(self, now):
        return self.running(now) and bool(self.status.get("waiting"))

    def restart_parts(self):
        """중단·오류로 끝난 작업의 남은 부분. 규칙은 웹 서버와 같이 labper/runner_status.py 에 있다"""
        return restart_parts(self.status)

    def buttons(self, now, unlocked, robot_state, parts):
        idle = self.alive(now) and not self.running(now)
        ready = bool(unlocked and idle and robot_state == "STANDBY")
        return {"start": bool(ready and parts),
                "wipe": ready,                                    # 닦기는 컵이 필요 없다
                "restart": bool(ready and self.restart_parts()),
                "stop": self.running(now),                        # 멈추는 것은 잠겨 있어도 됨
                "resume": bool(unlocked and self.waiting(now))}

    def line(self, now):
        if not self.alive(now):
            return "실행 노드 꺼짐"
        if self.waiting(now):
            return f"멈춤 · 복구를 기다림: {self.status.get('wait_what', '')}"
        if self.running(now):
            return "작업 실행 중"
        st = self.status
        if st.get("result") in ("중단", "오류") and part_of(st.get("phase")) == "pour":
            return f"붓기에서 {st['result']} · 통을 비우고 새로 시작하세요"
        return "시작할 수 있음" + (f" · 지난 결과: {st['result']}" if st.get("result") else "")
