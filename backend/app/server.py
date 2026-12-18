"""랩퍼 웹 서버. FastAPI + WebSocket, 로봇 동작은 별도 스레드에서 실행한다.

  (ROS2 환경 적용 터미널에서) python3 backend/app/server.py   — 항상 실제 로봇

비상정지는 소프트웨어 정지다. 물리 비상정지/펜던트에 손을 둔 상태에서만 실제 로봇을 쓴다.
"""
import argparse
import asyncio
import json
import os
import threading
import time

import uvicorn
from fastapi import FastAPI, WebSocket, WebSocketDisconnect
from fastapi.responses import FileResponse
from fastapi.staticfiles import StaticFiles

from run_status import PART_LABEL, describe, read_status
from weight import read_bottles, read_cup_estimate, read_weight
from sequence import (DEFAULT_GOALS, DEFAULT_PICKED, GOAL_MAX, GOAL_MIN, MIX_PARTS, PICK_N, WIPE_PARTS, build_steps, check_goals, check_picked,
                      restart_parts)
from robot import DsrDriver

HERE = os.path.dirname(os.path.abspath(__file__))
# 화면 파일은 저장소 루트의 frontend/ (환경변수 LABPER_FRONTEND 로 바꿀 수 있다)
GRID_JSON = os.path.abspath(os.path.join(HERE, "..", "..", "labper", "grid_coordinates.json"))   # 15cm 격자 좌표 (mm)
ACK_TIMEOUT_S = 5.0          # 시작 명령을 보낸 뒤 실행 노드가 답하기를 기다리는 시간
FRONTEND = os.environ.get("LABPER_FRONTEND") or os.path.abspath(os.path.join(HERE, "..", "..", "frontend"))


# dsr_controller2 의 로봇 상태 번호. 멈춘 상태: 서보 꺼짐·보호 정지·비상정지 (한계 위반 포함)
ROBOT_STATES = {0: "초기화 중", 1: "대기", 2: "움직이는 중", 3: "서보 꺼짐", 4: "티칭", 5: "보호 정지", 6: "비상정지", 7: "홈 이동",
                8: "복구 모드", 9: "보호 정지(한계 위반)", 10: "서보 꺼짐(한계 위반)", 15: "준비 안 됨"}
STOPPED_STATES = (3, 5, 6, 9, 10)


class Labper:
    """상태 한 덩어리. 화면에는 항상 snapshot() 전체를 보낸다."""

    def __init__(self, driver_factory):
        self.driver_factory = driver_factory
        self.driver = None
        self.lock = threading.Lock()          # 로봇 호출 직렬화
        self.state_lock = threading.RLock()   # 화면 상태(state·message·current·done·estop_pending…) 읽고 쓰기. 이 안에서는 로봇 서비스를 부르지 않는다 (느리면 화면·비상정지가 같이 막힘)
        self.signal_lost = False              # 실행 중 신호가 끊겨 error 로 바꾼 상태인가 (다시 오면 되돌림)
        self.state = "connecting"             # connecting/disconnected/ready/running/estop/error
        self.message = "로봇에 연결하는 중"
        self.goals = dict(DEFAULT_GOALS)      # 컵마다 쏟을 자갈 g (full_test a= b=)
        self.picked = list(DEFAULT_PICKED)    # 부을 컵 자리. 처음에는 비어 있고 두 개를 골라야 시작됨
        self.current = -1                     # 실행 중인 단계 인덱스
        self.done = 0                         # 끝난 단계 수
        self.run_id, self.started_at = "", 0.0    # 웹에서 시작한 실행 (실행 노드의 상태와 맞춰 본다)
        self.acked = False                    # 실행 노드가 시작 명령을 받았는가
        self.estop_pending = False            # 비상정지를 보냈고 로봇이 멈췄는지 service 로 확인하는 중 (확인되면 state 를 estop 으로 바꿈)
        self.robot_state = None               # 컨트롤러에 service 로 물어 본 로봇 상태 번호 (비상정지 확인용), 모르면 None
        self.listeners = set()
        self.loop = None
        self.steps = build_steps()

    def snapshot(self):
        with self.state_lock:
            return self._snapshot()

    def _snapshot(self):
        return {
            "state": self.state, "message": self.message, "estop_pending": self.estop_pending, "driver": getattr(self.driver, "name", ""),
            "joints": self.joints(), "goals": self.goals, "goal_range": [GOAL_MIN, GOAL_MAX],
            "picked": self.picked, "started_at": self.started_at,   # 웹에서 마지막으로 시작한 시각 (그 뒤에 나온 결과만 화면에 보임)
            "steps": self.steps, "current": self.current, "done": self.done,
            "robot": {"state": self.robot_state, "name": ROBOT_STATES.get(self.robot_state, ""), "stopped": self.robot_state in STOPPED_STATES}
                     if self.state == "estop" and self.robot_state is not None else None,      # estop 일 때 로봇이 정말 멈췄는지 (service 로 확인)
            "runner": self._runner_status() is not None,   # 로봇 노트북의 실행 노드가 켜져 있는가
            "restart": self._restart_parts(),                # 중단·오류로 끝난 작업을 이어 할 때 할 부분들, 없으면 []
            "waiting": self._waiting(), "wait_what": (self._runner_status() or {}).get("wait_what", "") if self._waiting() else "",
            "missing": self._missing(),      # 컵·통이 없어 기다리는 중이면 {"what", "web"}, 아니면 None (웹 알림 창)
            "external": read_status(),     # 다른 프로그램(전체 과정 등)이 로봇을 움직이는 중이면 그 작업과 단계, 아니면 None
            "gripper": self.driver.gripper() if self.driver and hasattr(self.driver, "gripper") else None,   # 실제 그리퍼 폭 [mm] (웹 3D 손가락). 모르면 None -> 화면은 단계 이름으로 추정
            "alarm": self.driver.alarm() if self.driver and hasattr(self.driver, "alarm") else None,   # 컨트롤러 경고·오류 (코드와 설명), 없으면 None
            "weight": read_weight(),       # 마지막으로 잰 병 무게(붓기 프로그램), 없으면 None
            "cup_estimate": read_cup_estimate(),   # 컵 붓기에서 로봇이 추정한 받는 병 무게 (저울 값 없이), 없으면 None
            "bottles": read_bottles(),     # A·B 병마다 마지막으로 잰 무게 (화면 표시)
        }

    def joints(self):
        j = self.driver.joints() if self.driver and self.state != "connecting" else None
        return [round(v, 4) for v in j] if j else None

    def stream_joints(self):
        """관절값을 화면에 10Hz 로 흘려 보낸다. 로봇에 연결 전이라도 다른 작업·병 무게의 변화는 알린다."""
        import time
        last_ext = last_weight = None
        while True:
            time.sleep(0.1)
            try:                                 # 한 번의 오류로 이 스레드가 죽으면 화면 갱신이 통째로 멈춘다
                self.follow_run()
                ext, weight = read_status(), read_weight()
                if self.listeners and (self.driver or ext != last_ext or weight != last_weight):
                    self.publish()
                last_ext, last_weight = ext, weight
            except Exception as e:
                print(f"[server] 화면 갱신 중 오류 ({type(e).__name__}): {e}", flush=True)
                time.sleep(1.0)

    def publish(self):
        if not self.loop:
            return
        data = json.dumps(self.snapshot(), ensure_ascii=False)
        for ws in list(self.listeners):
            asyncio.run_coroutine_threadsafe(self._send(ws, data), self.loop)

    async def _send(self, ws, data):
        try:
            await ws.send_text(data)
        except Exception:
            self.listeners.discard(ws)

    def _set(self, state, message):
        with self.state_lock:
            self.state, self.message = state, message
        self.publish()

    # ---- 연결 ----
    def connect_async(self):
        threading.Thread(target=self._connect, daemon=True).start()

    CONNECT_SLOW_S = 15.0                        # 연결이 이만큼 걸리면 화면에 "응답하지 않습니다"를 띄운다 (연결은 계속 기다림)

    def _connect_slow(self):
        if self.state == "connecting":
            step = getattr(self.driver, "connect_step", "") or "알 수 없음"
            print(f"[server] 로봇 연결이 {self.CONNECT_SLOW_S:g}초 넘게 끝나지 않음: 멈춘 단계 = {step}", flush=True)
            self._set("connecting", "로봇이 응답하지 않습니다")

    def _connect(self):
        self._set("connecting", "로봇에 연결하는 중")
        slow = threading.Timer(self.CONNECT_SLOW_S, self._connect_slow)
        slow.daemon = True; slow.start()
        try:
            with self.lock:
                self.driver = self.driver_factory()
                self.driver.connect()
            self._set("ready", "준비 완료")
        except Exception as e:                   # 자세한 이유는 서버 로그에만 남기고 화면에는 짧게만 보인다
            print(f"[server] 로봇 연결 실패 ({type(e).__name__}, 단계: {getattr(self.driver, 'connect_step', '') or '알 수 없음'}): {e}", flush=True)
            self._set("disconnected", "로봇에 연결하지 못했습니다")
        finally:
            slow.cancel()

    def watch_connection(self):
        """대기 중일 때만 연결 상태를 확인한다 (동작 중 서비스 호출과 겹치지 않게)."""
        import time
        while True:
            time.sleep(3)
            if self.state not in ("ready", "estop") or not self.lock.acquire(blocking=False):
                continue
            try:
                n = self.driver.robot_state()
            finally:
                self.lock.release()
            if self.state == "estop":                # 비상정지 뒤에는 로봇이 정말 멈췄는지 계속 본다
                self._set_robot_state(n)
            elif n is None and self.state == "ready":
                self._set("disconnected", "로봇이 응답하지 않습니다")

    # ---- 명령 ----
    @staticmethod
    def parse_command(text):
        """화면이 보낸 글 -> 명령(dict). JSON 이 아니거나 객체가 아니거나 type 이 없으면 로그만 남기고 None (연결은 유지)."""
        try:
            cmd = json.loads(text)
        except (TypeError, ValueError):
            print("[server] 화면이 보낸 글이 JSON 이 아니라 버림", flush=True)
            return None
        if not isinstance(cmd, dict) or not isinstance(cmd.get("type"), str):
            print("[server] 화면이 보낸 명령 형식이 달라 버림", flush=True)
            return None
        return cmd

    def run_command(self, cmd):
        """명령 하나를 처리한다. 처리 중 오류가 나도 서버·연결은 그대로 두고 로그만 남김."""
        try:
            self.handle(cmd)
        except Exception as e:
            print(f"[server] 명령 처리 중 오류 ({cmd.get('type')}, {type(e).__name__}): {e}", flush=True)

    def handle(self, cmd):
        with self.state_lock:                  # 명령끼리, 그리고 follow_run·비상정지 확인과 겹치지 않게
            self._handle(cmd)

    def _handle(self, cmd):
        t = cmd.get("type")
        if t == "set" and self.state in ("ready", "error"):
            try:
                picked = check_picked(cmd.get("picked", self.picked))
                goals = check_goals({**self.goals, **(cmd.get("goals") or {})})
                self.goals, self.picked = goals, picked             # 모두 맞을 때만 바꾼다
            except (ValueError, TypeError, KeyError) as e:
                print(f"[server] 붓는 양·컵을 바꾸지 않음: {e}", flush=True)
            self.current, self.done = -1, 0
            self.publish()                     # 잘못된 값이어도 화면을 지금 값으로 되돌리게 보낸다
        elif t == "start" and self.state == "ready":
            self._start()
        elif t == "wipe" and self.state == "ready":   # '바닥 닦기' 버튼: 닦기만 따로 (12-17 사용자)
            self._start(list(WIPE_PARTS))
        elif t == "restart" and self.state in ("ready", "error") and self._restart_parts():
            self._start(self._restart_parts())
        elif t == "resume" and self._waiting():
            self.driver.resume()
        elif t == "estop":
            self._estop()
        elif t == "reset":
            self._reset()

    def _runner_status(self):
        return self.driver.runner_status() if self.driver and self.state != "connecting" else None

    def _waiting(self):
        """돌던 작업이 충돌 등으로 멈춰 '복구하고 이어서' 를 기다리는가."""
        st = self._runner_status()
        return bool(self.state == "running" and st and st.get("waiting"))

    def _missing(self):
        """컵·통이 없어 기다리는 중인가. 웹에서 시작한 실행이면 web=True (웹에서 답할 수 있음), 터미널이면 False (터미널에서 Enter)."""
        if self._waiting():
            what = (self._runner_status() or {}).get("wait_what", "")
            return {"what": what, "web": True} if what.startswith("통이 없음") else None
        what = self.driver.missing() if self.driver and self.state not in ("connecting", "running") and hasattr(self.driver, "missing") else ""
        return {"what": what, "web": False} if what else None

    def _restart_parts(self):
        """실행 노드가 기억한 마지막 실행(중단·오류)에서 이어 할 부분. 다른 작업이 돌거나 실행 노드가 없으면 []."""
        st = self._runner_status()
        return [] if read_status() else restart_parts(st)

    def _wipe_only(self):
        return [s["action"] for s in self.steps] == list(WIPE_PARTS)

    def _start(self, parts=None):
        st = self._runner_status()
        if read_status() or not st or st.get("state") != "idle":
            print("[server] 실행 노드가 없거나 다른 작업이 도는 중이라 시작 요청을 무시함", flush=True)
            return                             # 둘이 동시에 명령하면 위험
        parts = list(parts or MIX_PARTS)
        if "pour" in parts and len(self.picked) != PICK_N:
            print("[server] 부을 컵 두 개를 고르지 않아 시작 요청을 무시함", flush=True)
            return
        self.steps = build_steps(parts)            # 닦기만 하면 닦기 한 칸, 아니면 혼합 단계
        self.current = -1
        self.done = next((i for i, s in enumerate(self.steps) if s["action"] == parts[0]), 0)   # 이어 하면 앞 단계는 이미 한 것으로 본다
        self.run_id, self.started_at, self.acked = f"web-{time.time():.3f}", time.time(), False
        self.driver.start_process(self.run_id, parts, {k: self.goals[k] for k in self.picked})
        self._set("running", "동작 중")

    def follow_run(self):
        with self.state_lock:
            self._follow_run()

    def _follow_run(self):
        """실행 노드의 상태를 보고 진행 단계와 끝을 반영한다. 10Hz 로 불린다."""
        if self.estop_pending:                                 # 비상정지 확인 중에는 화면 상태를 건드리지 않는다
            return
        if self.signal_lost:                                   # 신호가 잠깐 끊겨 오류로 바꿨던 것: 같은 실행의 신호가 다시 오면 정상으로 되돌린다
            st = self._runner_status()
            if self.state == "error" and st and st.get("id") == self.run_id and st.get("state") == "running":
                print("[server] 실행 노드의 신호가 다시 옴: 동작 중으로 되돌림", flush=True)
                self.signal_lost = False
                self._set("running", "동작 중")
            elif self.state != "error":
                self.signal_lost = False                       # 사용자가 다른 일을 해서 상태가 바뀜
            else:
                return
        if self.state == "ready":
            self._adopt_other_run()
        if self.state != "running":
            return
        st = self._runner_status()
        if not st or st.get("id") != self.run_id:
            if self.acked:
                print("[server] 실행 노드의 신호가 3.5초 넘게 안 옴 (실행 노드 발행은 1초마다)", flush=True)
                self.signal_lost = True
                self._set("error", "실행 노드의 신호가 끊겼습니다. 로봇이 멈췄는지 직접 확인하세요")
            elif time.time() - self.started_at > ACK_TIMEOUT_S:
                self.driver.stop()             # 늦게 받아 시작하는 일이 없게
                self._set("error", "실행 노드가 시작 명령에 답하지 않습니다")
            return
        self.acked = True
        if st.get("state") == "running":
            i = self._step_of(st.get("phase"))
            if i is not None and i != self.current:
                self.current = self.done = i
                self.publish()
        elif st.get("result") == "완료":
            self.current, self.done = -1, len(self.steps)
            self._set("ready", "바닥 닦기 완료" if self._wipe_only() else "혼합 완료")
        else:
            result, detail = st.get("result") or "끝남", st.get("message", "")
            if result == "거부":
                print(f"[server] 실행 노드가 시작을 거부함: {detail}", flush=True)
                self._set("error", self._refusal_text(detail))
            else:
                print(f"[server] 실행 노드의 작업이 {result}으로 끝남: {detail}", flush=True)      # 긴 출력은 서버 로그에만
                self._set("error", self._failure_text(result, detail))

    def _adopt_other_run(self):
        """HMI·터미널처럼 웹이 아닌 곳에서 시작한 실행이 돌면 웹도 '동작 중' 으로 따라간다 (실행 노드 id 가 우리 것이 아닐 때).
        단계 이름이 와야 닦기만인지 혼합인지 알 수 있어 그때부터 따라간다. 이후는 웹이 시작한 실행과 같은 길 (진행·복구 대기·끝 결과)."""
        st = self._runner_status()
        if not st or st.get("state") != "running" or not st.get("id") or st.get("id") == self.run_id or not st.get("phase"):
            return
        part = describe("full_process", st["phase"])["part"]
        self.steps = build_steps(WIPE_PARTS if part == PART_LABEL["wipe"] else MIX_PARTS)
        self.current, self.done = -1, 0
        self.run_id, self.started_at, self.acked = st["id"], time.time(), True
        print(f"[server] 다른 곳(HMI·터미널)에서 시작한 실행을 따라감: {st['id']}", flush=True)
        self._set("running", "동작 중")

    SHORT_RESULT = {"중단": "작업을 중단했습니다", "오류": "작업이 오류로 멈췄습니다"}

    @staticmethod
    def _failure_text(result, detail):
        """중단·오류로 끝났을 때 화면에 보일 짧은 문구. 실행 노드가 보낸 마지막 출력 줄(detail)은 길고 내부 말이 섞여 있어 화면에 안 쓴다.
        로봇이 멈췄는지 확인하지 못했다는 말만은 안전과 관계되니 '비상정지를 누르세요' 로 꼭 알린다."""
        head = "그리퍼가 물건을 잡고 있습니다" if "그리퍼가 무언가를 잡고" in detail else Labper.SHORT_RESULT.get(result, "작업이 멈췄습니다")
        return f"{head} · 비상정지를 누르세요" if "정지를 확인하지 못함" in detail else head

    @staticmethod
    def _refusal_text(detail):
        """실행 노드가 시작을 거부했을 때 화면에 보일 짧은 문구 (자세한 이유는 서버 로그에만)."""
        if detail.startswith("알 수 없는 부분"):          # 로봇 PC 프로그램이 옛 버전이라 새 부분(건네기 등)을 모름
            return "로봇 PC 프로그램이 옛 버전입니다. 업데이트 후 다시 켜 주세요"
        if detail.startswith("실행하지 못함"):
            return "로봇 PC에서 시작하지 못했습니다"
        return detail

    def _step_of(self, phase):
        """full_process 의 단계 이름('check_2 ..', 'open ..', '9 ..', 'lid_3 ..', 'shake_2 ..', 'wipe_5 ..') -> 화면 단계 번호."""
        part = describe("full_process", phase)["part"] if phase else None
        key = next((k for k, v in PART_LABEL.items() if v == part), None)
        return next((i for i, s in enumerate(self.steps) if s["action"] == (key or "pour")), None) if part else None

    def _estop(self):
        """비상정지를 로봇에 보내고, 로봇이 정말 멈췄는지 service 로 물어 확인되면 그때 화면 상태를 estop 으로 바꾼다."""
        with self.state_lock:
            if self.estop_pending:
                return
            self.estop_pending, self.robot_state = True, None           # 먼저 표시해 둬야 follow_run 이 상태를 되돌리지 않는다
            self.message = "비상정지를 보냈습니다 · 로봇이 멈췄는지 확인하는 중"
        if self.driver:
            self.driver.estop()
        self.publish()
        threading.Thread(target=self._verify_estop, daemon=True).start()

    def _verify_estop(self, tries=8, gap=0.7):
        """로봇 상태를 service 로 물어 멈춘 상태(서보 꺼짐 등)가 되면 estop 으로 바꾼다. 서비스는 한 번에 하나씩 느리게 부른다.
        끝까지 확인이 안 되면 error 로 바꿔 시작을 막고 직접 멈추라고 알린다."""
        import time
        n = None
        for _ in range(tries):
            time.sleep(gap)
            if self.driver and self.lock.acquire(blocking=False):
                try:
                    n = self.driver.robot_state()
                finally:
                    self.lock.release()
            if n in STOPPED_STATES:
                with self.state_lock:
                    self.robot_state, self.estop_pending = n, False
                    self._set("estop", f"비상정지 상태 · 로봇 {ROBOT_STATES.get(n, n)}")
                return
        what = "컨트롤러가 답하지 않음" if n is None else f"지금 로봇 상태: {ROBOT_STATES.get(n, n)}"
        with self.state_lock:
            self.estop_pending = False
            self._set("error", f"비상정지를 보냈지만 로봇이 멈춘 것을 확인하지 못했습니다 ({what}). 펜던트 비상정지로 직접 멈추세요")

    def _set_robot_state(self, n):
        with self.state_lock:
            if self.state != "estop" or n == self.robot_state:
                return
            self.robot_state = n
            self._set("estop", "비상정지 상태" if n is None else f"비상정지 상태 · 로봇 {ROBOT_STATES.get(n, n)}")

    def _reset(self):
        if self.state == "running":
            return
        if self.state == "disconnected":
            self.connect_async()
            return
        st = self._runner_status()
        if st and st.get("state") == "running":
            self._set(self.state, "실행이 아직 끝나지 않았습니다")
            return
        if self.done >= len(self.steps) and not self._wipe_only():
            self.picked = []                   # 한 번 다 끝난 뒤의 초기화: 다음 작업의 컵은 다시 고른다
        self.steps = build_steps()             # 화면은 다시 혼합 단계로
        self.current, self.done = -1, 0
        self._set("ready", "준비 완료")


def make_app(labper):
    app = FastAPI()

    @app.on_event("startup")
    async def _start():
        labper.loop = asyncio.get_running_loop()
        labper.connect_async()
        threading.Thread(target=labper.watch_connection, daemon=True).start()
        threading.Thread(target=labper.stream_joints, daemon=True).start()
    @app.websocket("/ws")
    async def ws(websocket: WebSocket):
        await websocket.accept()
        labper.listeners.add(websocket)
        await websocket.send_text(json.dumps(labper.snapshot(), ensure_ascii=False))
        try:
            while True:
                cmd = labper.parse_command(await websocket.receive_text())
                if cmd is None:
                    continue
                if cmd["type"] == "estop":                      # 비상정지는 다른 명령 뒤에 줄 서지 않게 바로
                    labper.run_command(cmd)
                else:
                    await asyncio.to_thread(labper.run_command, cmd)   # 느린 명령이 다른 화면의 갱신을 막지 않게
        except WebSocketDisconnect:
            pass
        finally:
            labper.listeners.discard(websocket)

    @app.get("/api/grid")
    def grid():
        return FileResponse(GRID_JSON, media_type="application/json")

    app.mount("/", StaticFiles(directory=FRONTEND, html=True), name="static")
    return app


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--host", default="127.0.0.1")
    ap.add_argument("--port", type=int, default=8000)
    args = ap.parse_args()
    factory = DsrDriver
    uvicorn.run(make_app(Labper(factory)), host=args.host, port=args.port, log_level="warning")


if __name__ == "__main__":
    main()
