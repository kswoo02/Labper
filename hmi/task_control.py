"""HMI 의 작업 시작·중단·이어서: 로봇 노트북 web_runner 의 상태를 보고 버튼과 문구를 정한다. ROS·Qt 를 모른다."""
ALIVE_S = 3.5                                  # web_runner 는 1초마다 상태를 보낸다
RUNNER_TOPIC = "/labper/runner"                # labper/web_runner.py 와 같은 이름
PARTS = (("open", "뚜껑 열기"), ("pour", "붓기"), ("lid", "뚜껑 닫기"), ("shake", "섞기"),
         ("hand", "건네기"), ("wipe", "닦기"))
MIX_PARTS = PARTS[:-1]          # '작업 시작' 이 하는 부분. 12-18 사용자: 웹처럼 바닥 닦기는 빼고 '바닥 닦기' 버튼으로 따로
WIPE_PARTS = PARTS[-1:]


GOAL_MIN, GOAL_MAX, GOAL_DEFAULT = 50, 150, 50     # 컵마다 붓는 양 (g): web_runner·웹 화면과 같은 범위
PICK_N = 2                                          # 부을 컵은 A·B·C 중 정확히 2개 (한 개만 이어 붓는 것은 이어서 하기에서만)


def make_runner_client(node, log):
    """web_runner 에 명령을 보내는 것 (labper/runner_client.py, 웹 서버와 같이 씀)"""
    import os
    import sys
    sys.path.append(os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "labper", "src", "labper"))
    from labper.runner_client import RunnerClient
    return RunnerClient(node, log)


def start_command(rid, parts, grams, bottles="AB"):
    """web_runner 에 보낼 시작 명령. grams: {"a": g, "b": g, "c": g}, bottles: 부을 컵 ("AB", "AC", "A" 처럼 A·B·C 중)."""
    cmd = {"type": "start", "id": rid, "parts": list(parts), "resume": True}
    if "pour" in parts:
        cmd.update({k: grams[k] for k in ("a", "b", "c") if k.upper() in bottles})
    return cmd


def part_of(phase):
    """단계 이름 -> 부분 키. 시작 전(통 확인)이거나 알 수 없으면 None."""
    head = (phase or "").split(" ")[0]
    if head.isdigit() or "/" in head and head.split("/")[0].isdigit():
        return "pour"
    if head == "handover":                          # 건네기는 'handover 설명' 으로 온다
        return "hand"
    key = head.split("_")[0]
    return key if key in ("open", "lid", "shake", "wipe") else None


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
        """중단·오류로 끝난 작업의 남은 부분 (멈춘 부분의 처음부터). 이어 할 것이 없으면 []."""
        st = self.status or {}
        if st.get("state") != "idle" or st.get("result") not in ("중단", "오류") or part_of(st.get("phase")) == "pour":      # 붓기는 이어 하면 두 번 붓게 됨
            return []
        keys = [k for k, _ in MIX_PARTS]
        part = part_of(st.get("phase"))
        if part == "wipe":                                      # 닦기는 따로 하는 일: 닦기만 다시
            return ["wipe"]
        return keys[keys.index(part):] if part else []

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
