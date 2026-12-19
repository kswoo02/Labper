"""지난 기록 조회: 실행 녹화(MinIO)와 컵 붓기 기록(PostgreSQL). HMI 는 저장소에 직접 붙지 않고 서버(/api)에 묻는다.

저장은 수집기가 한다. 여기서 쓰는 것은 HMI 로그 파일 올리기뿐이다.
접속 정보는 서버만 안다 (RD2_S3_*, RD2_PG_URL). 비밀값은 mcli 환경변수로만 넘기고 오류 문구에도 넣지 않는다."""
import json
import os
import re
import subprocess
import sys
import tempfile
from urllib.parse import quote, urlsplit

from uploader import MCLI, config_from_env

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "..", "labper", "src", "labper"))   # labper.pg_sink (rclpy 없이 읽힘)

RUN_NAME = re.compile(r"^(?!\.)[^/\\\x00-\x1f]{1,200}\.jsonl$")
LOG_NAME = re.compile(r"^hmi_\d{8}_\d{6}\.log$")
MAX_LOG_BYTES = 20 * 1024 * 1024


class HistoryError(Exception):
    """화면에 보여도 되는 짧은 문구만 담는다."""

    def __init__(self, text, status=503):
        super().__init__(text)
        self.status = status


class History:
    def __init__(self, cfg=None, runner=subprocess.run):
        self.cfg, self.runner = cfg if cfg is not None else config_from_env(), runner

    def _mcli(self, *args, timeout=30):
        if not self.cfg or not os.path.exists(MCLI):
            print("[server] 기록 저장소를 못 씀: " + ("mcli 없음" if self.cfg else "RD2_S3_* 없음"), flush=True)
            raise HistoryError("기록 저장소가 연결되지 않았습니다")
        u = urlsplit(self.cfg["endpoint"])
        env = {**os.environ, "MC_HOST_rd2": f"{u.scheme}://{quote(self.cfg['access'], safe='')}:{quote(self.cfg['secret'], safe='')}@{u.netloc}"}
        try:
            r = self.runner([MCLI, *args], env=env, capture_output=True, timeout=timeout)
        except (OSError, subprocess.TimeoutExpired) as e:
            print(f"[server] 기록 저장소 오류: {type(e).__name__}", flush=True)
            raise HistoryError("기록 저장소가 응답하지 않습니다") from None
        if r.returncode != 0:
            print(f"[server] 기록 저장소 오류: mcli {args[0]} 종료 코드 {r.returncode}", flush=True)
            raise HistoryError("기록을 읽지 못했습니다")
        return r.stdout

    def _path(self, key):
        return f"rd2/{self.cfg['bucket']}/{key}" if self.cfg else key

    def runs(self):
        """저장된 실행 녹화 [{"key","size","modified"}]."""
        out = []
        for line in self._mcli("ls", "--recursive", "--json", self._path("runs/")).decode("utf-8", "replace").splitlines():
            try:
                o = json.loads(line)
            except ValueError:
                continue
            key = str(o.get("key", ""))
            if o.get("type") == "file" and key.endswith(".jsonl"):
                key = key if key.startswith("runs/") else "runs/" + key          # mcli 는 물어본 폴더 기준으로 이름을 줄 수 있다
                out.append({"key": key, "size": int(o.get("size", 0)), "modified": o.get("lastModified", "")})
        return out

    def run(self, name):
        """실행 녹화 하나의 본문(bytes, 한 줄에 JSON 하나). 자리는 uploader 와 같은 규칙: runs/<날짜>/<이름>"""
        if not RUN_NAME.match(name):
            raise HistoryError("없는 기록입니다", 404)
        day = (re.match(r"(\d{8})_", name) or [None, "misc"])[1]
        return self._mcli("cat", self._path(f"runs/{day}/{name}"), timeout=60)

    def save_log(self, name, body):
        if not LOG_NAME.match(name) or len(body) > MAX_LOG_BYTES:
            raise HistoryError("저장할 수 없는 로그입니다", 422)
        with tempfile.NamedTemporaryFile(suffix=".log") as f:
            f.write(body)
            f.flush()
            self._mcli("cp", "--quiet", f.name, self._path(f"hmi_logs/{name}"), timeout=20)

    @staticmethod
    def cup_rows():
        """컵 붓기 기록 [{"pc","file","row"}] (모든 PC)."""
        from labper import pg_sink
        if not pg_sink.enabled():
            raise HistoryError("데이터베이스가 연결되지 않았습니다")
        try:
            con = pg_sink.connect()
            try:
                with con.cursor() as cur:
                    cur.execute("select pc, file, row from csv_rows where file ~ '^cup_pour[0-9]*$' order by pc, file, saved_at")
                    return [{"pc": pc, "file": file, "row": row if isinstance(row, dict) else json.loads(row)} for pc, file, row in cur.fetchall()]
            finally:
                con.close()
        except Exception as e:                # 드라이버마다 오류 종류가 다르다. 접속 주소가 섞일 수 있어 종류만 적는다
            print(f"[server] PostgreSQL 조회 실패: {type(e).__name__}", flush=True)
            raise HistoryError("데이터베이스를 읽지 못했습니다") from None
