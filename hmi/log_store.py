"""HMI 알람·로그를 파일에 남기고 MinIO 의 hmi_logs/ 에 올린다. Qt 를 모른다."""
import os
import threading
from datetime import datetime

LOG_DIR = os.path.join(os.path.dirname(os.path.abspath(__file__)), "logs")
PREFIX = "hmi_logs"


class LogFile:
    def __init__(self, folder=None, now=None):
        folder = folder or os.environ.get("HMI_LOG_DIR") or LOG_DIR
        self.path = os.path.join(folder, f"hmi_{(now or datetime.now()):%Y%m%d_%H%M%S}.log")
        self.error = ""                              # 마지막 쓰기·업로드 실패 (성공하면 비움)
        self._lines, self._sent = 0, 0
        self._lock = threading.Lock()                # 올리는 동안 다시 올리지 않게

    def write(self, level, kind, msg, when=None):
        """한 줄을 바로 파일에 쓴다. 못 써도 화면은 계속 돌아야 하므로 오류는 적어만 둔다."""
        try:
            os.makedirs(os.path.dirname(self.path), exist_ok=True)
            with open(self.path, "a", encoding="utf-8") as f:
                f.write(f"{(when or datetime.now()):%Y-%m-%d %H:%M:%S}\t{level}\t{kind}\t{' '.join(msg.split())}\n")
            self._lines += 1
        except OSError as e:
            self.error = f"로그 파일 쓰기 실패: {e.strerror or e}"

    def upload(self, store, timeout=20):
        """새 줄이 있을 때만 파일 전체를 올린다. 올렸으면 True."""
        with self._lock:
            n = self._lines
            if n == self._sent or not store.enabled:
                return False
            try:
                store._call("cp", "--quiet", self.path,
                            f"rd2/{store.cfg['bucket']}/{PREFIX}/{os.path.basename(self.path)}", timeout=timeout)
            except Exception as e:                   # noqa: BLE001  (RunStoreError 등: 다음에 다시)
                self.error = f"로그 업로드 실패: {e}"
                return False
            self._sent, self.error = n, ""
            return True
