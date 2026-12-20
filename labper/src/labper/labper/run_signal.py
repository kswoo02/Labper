# -*- coding: utf-8 -*-
"""실행 신호: 프로그램이 도는 동안 /labper/run 토픽으로 시작·진행·끝을 알림.
관제 PC 의 수집기(pm2 rd2-collector)가 이 신호를 듣고 그동안의 /dsr01/joint_states 를 저장해 MinIO 로 올림.
이 파일은 신호만 냄 (관절값 파일은 만들지 않음). labper/run_log.py 의 JointRecorder 와 같은 형식이라 수집기는 그대로 씀.
제어 노드와 따로 자기 ROS 컨텍스트·스레드를 써서 제어 spin 에 끼지 않음. 어떤 오류도 예외로 내지 않음 (로봇 동작이 막히면 안 됨).
끄려면 환경변수 LABPER_RECORD=0.

신호 (std_msgs/String, JSON): {"run": 실행 id, "event": "start"|"alive"|"end", "name": 프로그램, "phase": 단계, "total": 전체 단계 수(없을 수 있음), "part": 부분(pour|check|open|lid|shake|hand|wipe), "step": 부분 안 번호, "text": 설명 (셋은 단계 이름을 해석할 수 있을 때만. 없으면 받는 쪽이 phase 를 해석), "result": 완료/중단/오류}
"""
import json
import os
import threading
import time

from labper.names import RUN_TOPIC

try:
    from labper.runner_status import sig_fields
except Exception:       # 신호는 어떤 경우에도 로봇 동작을 막지 않음
    def sig_fields(phase):
        return {}

ALIVE_S = 1.0               # 실행 중 이 주기로 진행 신호를 보냄

_current = None             # 지금 실행 중인 신호 (프로그램마다 하나)


def phase(name, total=0):
    """지금 하는 단계 이름을 알림 (total: 이 묶음의 전체 단계 수, 모르면 0). 신호가 없으면 아무 일도 안 함"""
    if _current:
        _current.total = int(total or 0)
        _current.phase = str(name)


def body(run_id, event, name, phase, total=0, **extra):
    """신호 하나의 내용. 실행 신호를 내는 곳(RunSignal, run_log.JointRecorder)이 같이 씀"""
    d = {"run": run_id, "event": event, "name": name, "phase": phase, **extra}
    d.update(sig_fields(phase))              # part·step·text (받는 쪽이 단계 이름을 다시 해석하지 않게)
    if total:
        d["total"] = total                   # 없으면 받는 쪽이 0 으로 봄 (옛 신호와 같음)
    return d


def publisher(node):
    """/labper/run 으로 내용(dict)을 보내는 함수"""
    from std_msgs.msg import String
    from labper.ros_side import latched
    pub = node.create_publisher(String, RUN_TOPIC, latched(50))
    return lambda d: pub.publish(String(data=json.dumps(d, ensure_ascii=False)))


class RunSignal:
    def __init__(self, name):
        self.name = name
        self.run_id = f"{time.strftime('%Y%m%d_%H%M%S')}_{os.getpid()}"
        self._phase = ""
        self.total = 0                   # 지금 단계 묶음의 전체 단계 수 (모르면 0)
        self._now = threading.Event()    # 단계가 바뀌면 진행 신호를 바로 내라는 표시
        self.result = "오류"
        self.error = ""
        self._stop = threading.Event()
        self._thread = None

    @property
    def phase(self):
        return self._phase

    @phase.setter
    def phase(self, name):
        self._phase = name
        self._now.set()

    def start(self):
        global _current
        if os.environ.get("LABPER_RECORD", "1") == "0":
            return self
        _current = self
        self._thread = threading.Thread(target=self._run, daemon=True)
        self._thread.start()
        return self

    def _run(self):
        try:
            from labper.ros_side import side_node
            with side_node("labper_run_signal") as (node, spin):
                send = publisher(node)

                def announce(event, **extra):
                    send(body(self.run_id, event, self.name, self.phase, self.total, **extra))
                announce("start")
                alive = time.time() + ALIVE_S
                while not self._stop.is_set():
                    spin(0.05)
                    if self._now.is_set() or time.time() >= alive:
                        self._now.clear()
                        alive = time.time() + ALIVE_S
                        announce("alive")
                announce("end", result=self.result)
                end = time.time() + 0.5            # 끝 신호가 나갈 시간을 잠깐 줌
                while time.time() < end:
                    spin(0.05)
        except Exception as e:
            self.error = f"실행 신호 중단: {e}"

    def stop(self, result="오류"):
        """result: 완료, 중단, 오류"""
        global _current
        self.result = result
        self._stop.set()
        if self._thread:
            self._thread.join(timeout=3.0)
        if _current is self:
            _current = None
