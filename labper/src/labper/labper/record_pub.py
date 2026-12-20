# -*- coding: utf-8 -*-
"""기록 줄을 /labper/record 토픽으로 내보냄 (2026-12-16 사용자: 백엔드로 신호를 보내면 백엔드가 저장).
관제 PC 의 수집기가 받아 PostgreSQL 에 씀 (backend/app/record_listener.py -> labper/pg_sink.py).
CSV·SQLite 기록은 그대로 남고, 이 모듈은 같은 줄을 한 번 더 알리기만 함. 로봇 동작에 영향 없게 별도 ROS 컨텍스트·스레드를 쓰고,
어떤 오류도 예외로 내지 않음. 끄려면 환경변수 LABPER_RECORD=0 (run_signal 과 같음).

토픽 /labper/record (std_msgs/String, JSON): {"pc": PC 이름, "kind": "run"|"step"|"cup"|"row", "name": 기록 이름(row 일 때. 확장자 없이: "cup_pour6"), "row": {...}}
수집기가 꺼져 있던 동안의 줄은 못 받음 -> `ros2 run labper pg_import` 로 나중에 채움 (중복 없음).
"""
import atexit
import json
import os
import queue
import socket
import threading
import time

from labper.names import DEFAULT_DOMAIN, RECORD_TOPIC

PC = socket.gethostname()
_q = queue.Queue(maxsize=5000)
_thread = None
_lock = threading.Lock()
_ready = threading.Event()
_pub = None


def record_name(name):
    """파일 이름('cup_pour6.csv') -> 기록 이름('cup_pour6'). 보내는 이름에는 확장자를 붙이지 않는다."""
    return os.path.splitext(os.path.basename(name or ""))[0]


def publish(kind, row, name=""):
    """기록 한 줄을 보냄 (dict). 못 보내도 조용히 지나감"""
    global _thread
    if os.environ.get("LABPER_RECORD", "1") == "0":
        return False
    try:
        msg = json.dumps({"pc": PC, "kind": kind, "name": record_name(name), "row": row}, ensure_ascii=False, default=str)
        with _lock:
            if _thread is None:
                _thread = threading.Thread(target=_run, name="record_pub", daemon=True)
                _thread.start()
                atexit.register(flush)
        _q.put_nowait(msg)
        return True
    except Exception:
        return False


def _run():
    global _pub
    ctx = node = None
    try:
        import rclpy
        from rclpy.context import Context
        from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
        from rclpy.signals import SignalHandlerOptions
        from std_msgs.msg import String
        ctx = Context()
        rclpy.init(context=ctx, domain_id=int(os.environ.get("ROS_DOMAIN_ID", DEFAULT_DOMAIN)),
                   signal_handler_options=SignalHandlerOptions.NO)
        node = rclpy.create_node("labper_record_pub", context=ctx)
        # 늦게 붙은 수집기도 받도록 transient_local (이 프로그램이 도는 동안 쌓아 둠)
        pub = node.create_publisher(String, RECORD_TOPIC, QoSProfile(
            depth=1000, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        _pub = pub
        _ready.set()
        while True:
            m = String()
            m.data = _q.get()
            pub.publish(m)
            _q.task_done()
    except Exception:
        _ready.set()
        try:                                      # 못 보내는 처지면 쌓이지 않게 비움
            while True:
                _q.get_nowait(); _q.task_done()
        except Exception:
            pass


def flush(timeout=4.0):
    """프로그램이 끝나기 전에 밀린 것을 내보내고, 수집기가 받을 때까지 기다림 (최대 timeout 초쯤).
    시작하자마자 실패한 실행은 수집기와 이어지기 전에 끝나 기록이 빠질 수 있어, 받는 쪽이 붙는 것부터 기다린다 (12-19)"""
    if _thread is None:
        return
    t0 = time.monotonic()
    _ready.wait(timeout)
    while _q.unfinished_tasks and time.monotonic() - t0 < timeout:
        time.sleep(0.05)
    try:
        while _pub is not None and _pub.get_subscription_count() == 0 and time.monotonic() - t0 < timeout:
            time.sleep(0.05)
        if _pub is not None and _pub.get_subscription_count():
            from rclpy.duration import Duration
            _pub.wait_for_all_acked(Duration(seconds=1.0))
    except Exception:
        pass
    time.sleep(0.5)
