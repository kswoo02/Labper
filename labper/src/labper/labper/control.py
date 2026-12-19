# -*- coding: utf-8 -*-
"""web_runner 와 그것이 띄운 프로그램(full_process) 사이의 전용 통로 (유닉스 소켓, 한 줄에 JSON 하나).
전에는 화면에 낸 글([RESUME_WAIT])을 읽어 기다림을 알고 빈 파일로 답했음 (12-19 바꿈).
  프로그램 -> web_runner   {"event": "waiting", "what": 무엇 때문에}     연결해 있는 동안이 기다리는 동안
  web_runner -> 프로그램   {"type": "resume"}                            받으면 이어서 함
ROS 를 쓰지 않으므로 네트워크의 다른 프로그램이 이어서 하기를 보낼 수 없음. 소켓은 이 사용자만 여는 임시 폴더에 둠."""
import json
import os
import shutil
import socket
import tempfile
import threading

ENV = "LABPER_CONTROL"


def wait_resume(what, path=None):
    """web_runner 에 기다린다고 알리고 '이어서' 를 받을 때까지 멈춤. 통로가 끊기면 RuntimeError (답 없이 움직이지 않게)"""
    with socket.socket(socket.AF_UNIX, socket.SOCK_STREAM) as s:
        try:
            s.connect(path or os.environ[ENV])
            s.sendall((json.dumps({"event": "waiting", "what": str(what)}, ensure_ascii=False) + "\n").encode("utf-8"))
            with s.makefile("r", encoding="utf-8") as f:
                line = f.readline()
            if json.loads(line or "{}").get("type") == "resume":
                return
        except (OSError, ValueError) as e:
            raise RuntimeError(f"이어서 하기 답을 받지 못함: {e}") from e
    raise RuntimeError("이어서 하기 답을 받지 못함: web_runner 와 연결이 끊김")


class ControlServer:
    """web_runner 쪽. waiting: 기다리는 이유 (안 기다리면 None)"""

    def __init__(self):
        self._dir = tempfile.mkdtemp(prefix="labper_")          # 권한 0700
        self.path = os.path.join(self._dir, "control")
        self._lock = threading.Lock()
        self._conn, self.waiting = None, None
        self._sock = socket.socket(socket.AF_UNIX, socket.SOCK_STREAM)
        self._sock.bind(self.path)
        self._sock.listen(1)
        threading.Thread(target=self._accept, name="control", daemon=True).start()

    def _accept(self):
        while True:
            try:
                conn, _ = self._sock.accept()
            except OSError:                                      # close() 로 닫힘
                return
            try:
                self._serve(conn)
            except (OSError, ValueError) as e:
                print(f"실행 프로그램과의 통로 오류: {e}", flush=True)
            finally:
                with self._lock:
                    self._conn, self.waiting = None, None
                conn.close()

    def _serve(self, conn):
        with conn.makefile("r", encoding="utf-8") as f:
            msg = json.loads(f.readline() or "{}")
            if msg.get("event") != "waiting":
                return
            with self._lock:
                self._conn, self.waiting = conn, str(msg.get("what") or "")
            f.readline()                                         # 프로그램이 답을 받고 닫을 때까지

    def resume(self):
        """기다리는 중일 때만 답함 (미리 눌러 둔 것이 다음 멈춤을 풀지 않게). 보냈으면 True"""
        with self._lock:
            if self._conn is None or self.waiting is None:
                return False
            self.waiting = None
            try:
                self._conn.sendall(b'{"type": "resume"}\n')
                return True
            except OSError as e:
                print(f"이어서 하기 실패: {e}", flush=True)
                return False

    def close(self):
        with self._lock:
            conn = self._conn
        for s in (self._sock, conn):
            try:
                if s:
                    s.shutdown(socket.SHUT_RDWR)
            except OSError:
                pass
        self._sock.close()
        shutil.rmtree(self._dir, ignore_errors=True)
