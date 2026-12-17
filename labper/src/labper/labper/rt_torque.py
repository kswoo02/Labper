"""dsr_controller2 의 RT 토픽(/rt_topic/actual_joint_torque, 10 ms)을 받아 두었다가 구간 평균을 냄.
12-17 사용자: rt_topic_keys 로 더 받을 데이터 -> 무게 재기를 서비스 6 번 대신 RT 100~200 번 평균으로 비교해 봄.
드라이버 설정(use_rt_topic_pub)이 꺼져 있거나 값이 안 오면 None 을 돌려줄 뿐, 로봇 동작에는 영향 없음.
로봇에 묻지 않고 토픽을 듣기만 함 (자체 계산·직접 접속 아님)."""
import collections
import threading
import time

TOPIC = "/rt_topic/actual_joint_torque"
KEEP = 30.0                 # 이만큼(초) 지난 값은 버림

_inst = None
_lock = threading.Lock()


class RtTorque:
    def __init__(self):
        import rclpy
        from rclpy.executors import SingleThreadedExecutor
        from std_msgs.msg import Float64MultiArray
        self.buf = collections.deque()
        self.node = rclpy.create_node("labper_rt_torque")
        self.node.create_subscription(Float64MultiArray, TOPIC, self._cb, 50)
        self.ex = SingleThreadedExecutor()
        self.ex.add_node(self.node)
        self.th = threading.Thread(target=self._spin, daemon=True)
        self.th.start()
        import atexit
        atexit.register(self.close)            # 끝날 때 듣기를 먼저 멈춤 (안 멈추면 종료 때 프로그램이 죽음)

    def close(self):
        try:
            self.ex.shutdown(timeout_sec=1.0)
            self.th.join(timeout=1.0)
            self.node.destroy_node()
        except Exception:
            pass

    def _spin(self):
        try:
            while self.ex.context.ok() and not self.ex._is_shutdown:
                self.ex.spin_once(timeout_sec=0.1)
        except Exception:
            pass

    def _cb(self, msg):
        now = time.monotonic()
        if len(msg.data) >= 6:
            self.buf.append((now, [1000.0 * float(x) for x in msg.data[:6]]))     # mNm (서비스 값과 같은 단위)
        while self.buf and self.buf[0][0] < now - KEEP:
            self.buf.popleft()

    def window(self, t_from, t_to):
        """t_from~t_to (time.monotonic) 사이 값들의 (평균 6 개, 개수, J4 표준편차). 없으면 None"""
        vals = [v for t, v in list(self.buf) if t_from <= t <= t_to]
        if not vals:
            return None
        n = len(vals)
        mean = [sum(c) / n for c in zip(*vals)]
        j4 = [v[3] for v in vals]
        sd = (sum((x - mean[3]) ** 2 for x in j4) / n) ** 0.5
        return mean, n, sd


def get():
    """처음 부를 때 듣기 시작. 실패하면 None (그 뒤로도 None)"""
    global _inst
    with _lock:
        if _inst is None:
            try:
                _inst = RtTorque()
            except Exception:
                _inst = False
        return _inst or None
