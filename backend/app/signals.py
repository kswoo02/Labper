"""웹 서버가 로봇 PC 의 신호를 직접 듣는다: 지금 도는 작업(/labper/run)과 컵 붓기의 받는 병 무게 추정(/labper/record).

전에는 수집기(collector_main)가 JSON 파일에 적고 서버가 읽었다 (12-19 바꿈). 이제 수집기는 저장만 하고, 서버는 수집기가 꺼져 있어도 된다.
로봇에는 아무것도 묻지 않는다 (구독만). Signals 는 ROS 를 모르는 순수 로직이고, listen() 이 자기 컨텍스트·스레드로 구독한다 (로봇 연결 전에도 들음)."""
import atexit
import json
import threading
import time

import weight
from run_listener import IGNORE_NAMES, RUN_TOPIC
from run_status import describe
from labper.names import RECORD_TOPIC      # labper 경로는 run_listener.py 가 넣는다
from labper.ros_side import latched, side_node

RUN_TIMEOUT_S = 10.0         # 진행 신호는 1초마다 온다. 이만큼 안 오면 도는 작업이 없는 것으로 본다
MISSING_WORD = "통이 없음"     # full_process 가 컵·통을 기다릴 때 단계 이름에 넣는 말
MISSING_KEEP_S = 4.0         # 신호는 1초마다 온다. 이만큼 안 오면 기다리는 것으로 보지 않음
RETRY_S = 5.0                # 구독이 끊기면 다시 시도하기까지


class Signals:
    def __init__(self):
        self._lock = threading.Lock()
        self._stop, self._thread = threading.Event(), None
        self._run = None                      # {"id","name","phase","sig","started","last"}
        self._cup = None                      # {"run","n","weight_g","poured_g","at"}

    def on_run(self, msg, now=None):
        now = time.time() if now is None else now
        rid, name = msg.get("run"), msg.get("name") or ""
        if not rid or name in IGNORE_NAMES:
            return
        with self._lock:
            same = self._run and self._run["id"] == rid
            if msg.get("event") == "end":
                if same:
                    self._run = None
                return
            if not same:
                self._run = {"id": rid, "name": name, "started": now}
            self._run.update(phase=msg.get("phase") or "", sig=msg, last=now)

    def on_record(self, rec, now=None):
        est = weight.cup_estimate_from_record(rec)
        if est:
            with self._lock:
                self._cup = dict(est, at=time.time() if now is None else now)

    def external(self, now=None):
        """도는 작업이 있으면 {"name","label","part","step","total","text","elapsed"}, 없거나 신호가 끊겼으면 None."""
        now = time.time() if now is None else now
        with self._lock:
            r = self._run
            if not r or now - r["last"] > RUN_TIMEOUT_S:
                return None
            return {**describe(r["name"], r["phase"], r["sig"]), "name": r["name"], "elapsed": round(now - r["started"], 1)}

    def missing(self, now=None):
        """컵·통이 없어 기다리는 중이면 그 말("통이 없음: C 자리 .."), 아니면 빈 글 (터미널에서 돌린 것도 보임)."""
        now = time.time() if now is None else now
        with self._lock:
            r = self._run
            at = r["phase"].find(MISSING_WORD) if r and now - r["last"] < MISSING_KEEP_S else -1
            return r["phase"][at:] if at >= 0 else ""

    def cup_estimate(self):
        with self._lock:
            return self._cup

    # ---- ROS ----
    def listen(self):
        self._thread = threading.Thread(target=self._listen, name="signals", daemon=True)
        self._thread.start()
        atexit.register(self.close)           # 듣는 중에 프로그램이 끝나면 강제 종료(Aborted)되므로 먼저 멈춤

    def close(self):
        self._stop.set()
        if self._thread:
            self._thread.join(timeout=2.0)

    def _listen(self):
        while not self._stop.is_set():
            try:
                self._spin()
            except Exception as e:
                print(f"[server] 로봇 PC 신호를 못 들음 ({type(e).__name__}): {e}. {RETRY_S:g}초 뒤 다시", flush=True)
            self._stop.wait(RETRY_S)

    def _spin(self):
        from std_msgs.msg import String
        with side_node("labper_web_signals") as (node, spin):
            for topic, fn, depth in ((RUN_TOPIC, self.on_run, 50), (RECORD_TOPIC, self.on_record, 1000)):
                node.create_subscription(String, topic, lambda m, f=fn: self._take(f, m), latched(depth))
            while node.context.ok() and not self._stop.is_set():
                spin(0.2)

    @staticmethod
    def _take(fn, msg):
        try:
            d = json.loads(msg.data)
            if isinstance(d, dict):
                fn(d)
        except Exception as e:                # 신호 하나가 이상해도 계속 듣는다
            print(f"[server] 신호 처리 실패 ({type(e).__name__}): {e}", flush=True)
