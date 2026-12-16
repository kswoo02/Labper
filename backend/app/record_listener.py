"""/labper/record 를 받아 PostgreSQL 에 씀 (2026-12-16 사용자: 로봇 쪽은 알리기만, 저장은 백엔드가).
로봇 프로그램(labper/record_pub.py)이 기록 줄(pour_runs·단계·CSV)을 내보내면 labper/pg_sink.py 로 쓴다.
접속 주소 RD2_PG_URL (환경변수 또는 저장소 .env) 이 없거나 드라이버·연결이 안 되면 조용히 건너뜀 (pg_sink 가 한 줄만 알림).
RunListener 와 같이 자기 ROS 컨텍스트·스레드를 써서 서로 섞이지 않는다."""
import json
import os
import sys
import threading

import weight

REPO = os.path.abspath(os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", ".."))
sys.path.insert(0, os.path.join(REPO, "labper", "src", "labper"))        # labper.pg_sink (rclpy 없이 읽힘)

RECORD_TOPIC = "/labper/record"
DEFAULT_DOMAIN = 60


class RecordListener:
    def __init__(self):
        self._stop = threading.Event()
        self._thread = None
        self.count = 0
        self.error = ""

    def start(self):
        from labper import pg_sink
        self.pg = pg_sink.enabled()
        print("[collector] PostgreSQL 저장 " + ("켜짐" if self.pg else "꺼짐 (RD2_PG_URL 없음)") + ": /labper/record 를 기다림", flush=True)
        self._thread = threading.Thread(target=self._run, name="record_listener", daemon=True)
        self._thread.start()
        return self.pg

    def stop(self):
        self._stop.set()

    def _on_msg(self, msg):
        from labper import pg_sink
        try:
            rec = json.loads(msg.data)
            self.handle(rec)
            if getattr(self, "pg", False) and pg_sink.send_record(rec):
                self.count += 1
        except Exception as e:                      # 줄 하나가 이상해도 계속 받는다
            self.error = f"기록 처리 실패: {e}"

    @staticmethod
    def handle(rec):
        """컵 붓기 기록이면 받는 병 무게 추정을 파일에 남긴다 (웹이 보여 줌). 저울 값은 없어도 된다"""
        is_row = rec.get("kind") in ("row", "csv")          # "csv" 는 옛 이름 (아직 옛 코드인 로봇 PC 대비)
        if is_row and rec.get("name") == "cup_bottle":          # 로봇이 계산해서 보낸 받는 병 무게: 그대로 쓴다
            row = rec.get("row") or {}
            try:
                weight.write_cup_estimate({"run": row.get("실행ID"), "n": int(float(row["단계"])), "weight_g": round(float(row["받는 병(g)"])), "poured_g": round(float(row["부은 양(g)"]))})
            except (KeyError, TypeError, ValueError):
                pass
        elif is_row and str(rec.get("name", "")).startswith("cup_pour"):      # 옛 로봇 PC 대비: 줄에서 직접 계산 (새 로봇 PC 에서는 위 값이 뒤에 와서 덮어씀)
            est = weight.cup_estimate_from_row(rec.get("row") or {})
            if est:
                weight.write_cup_estimate(est)

    def _run(self):
        ctx = node = None
        try:
            import rclpy
            from rclpy.executors import SingleThreadedExecutor
            from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
            from rclpy.signals import SignalHandlerOptions
            from std_msgs.msg import String
            ctx = rclpy.Context()
            rclpy.init(context=ctx, domain_id=int(os.environ.get("ROS_DOMAIN_ID", DEFAULT_DOMAIN)),
                       signal_handler_options=SignalHandlerOptions.NO)
            node = rclpy.create_node("labper_record_listener", context=ctx)
            node.create_subscription(String, RECORD_TOPIC, self._on_msg, QoSProfile(
                depth=1000, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL))
            ex = SingleThreadedExecutor(context=ctx)
            ex.add_node(node)
            while not self._stop.is_set():
                ex.spin_once(timeout_sec=0.2)
        except Exception as e:
            self.error = f"수신 중단: {e}"
            print(f"[collector] {self.error}", flush=True)
        finally:
            for fn in (lambda: node and node.destroy_node(), lambda: ctx and ctx.shutdown()):
                try:
                    fn()
                except Exception:
                    pass
