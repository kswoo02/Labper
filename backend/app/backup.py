"""이 PC 에만 있는 무게 데이터를 MinIO 로 올려 둔다: pour.db(저울 무게, 사람이 입력해서 다시 만들 수 없음)와 추정 이력.

  키: db/<PC 이름>/pour.db, db/<PC 이름>/pour_<YYYYMMDD>.db (그날의 사본), weights/<PC 이름>/weight_history.log (한 줄에 JSON 하나)
파일이 바뀌었을 때만 올리고, 실패하면 다음번에 다시 올린다. 어떤 오류도 예외로 내보내지 않는다.
(실행 기록 목록에 섞이지 않게 키는 .jsonl 로 끝나지 않는다.)"""
import os
import socket
import sqlite3
import tempfile
import time


class Backup:
    def __init__(self, uploader, data_dir, host=None):
        self.up, self.dir = uploader, data_dir
        self.host = host or socket.gethostname()
        self._sent = {}          # 파일 -> 마지막으로 올린 (수정 시각, 크기)

    def run_once(self, day=None):
        """바뀐 파일을 올린다. 올린 키 목록을 돌려준다."""
        day = day or time.strftime("%Y%m%d")
        done = []
        done += self._send("pour.db", [f"db/{self.host}/pour.db", f"db/{self.host}/pour_{day}.db"], self._copy_db)
        done += self._send("weight_history.jsonl", [f"weights/{self.host}/weight_history.log"], None)
        return done

    def _send(self, name, keys, copy):
        path = os.path.join(self.dir, name)
        tmp = None
        try:
            st = os.stat(path)
            mark = (st.st_mtime_ns, st.st_size)
            if self._sent.get(name) == mark:
                return []
            if copy:
                tmp = path = copy(path)
            if not all([self.up.upload_file(path, k) for k in keys]):
                return []
            self._sent[name] = mark
            return keys
        except (OSError, sqlite3.Error):
            return []
        finally:
            if tmp:
                try:
                    os.remove(tmp)
                except OSError:
                    pass

    def _copy_db(self, path):
        """쓰는 중인 DB 를 그대로 올리지 않게 sqlite 의 backup 으로 사본을 뜬다."""
        fd, tmp = tempfile.mkstemp(suffix=".db")
        os.close(fd)
        src = sqlite3.connect(f"file:{os.path.abspath(path)}?mode=ro", uri=True)
        dst = sqlite3.connect(tmp)
        try:
            src.backup(dst)
        finally:
            src.close()
            dst.close()
        return tmp
