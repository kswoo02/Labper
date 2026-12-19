# -*- coding: utf-8 -*-
"""붓기·컵 기록을 PostgreSQL 에도 보냄 (2026-12-16 사용자: 다른 PC 에서 시험해도 postgres 로 올라가게).

구조 (2026-12-16 사용자): 로봇 프로그램은 기록 줄을 /labper/record 토픽으로 내보내기만 하고(labper/record_pub.py),
         관제 PC 의 수집기(backend/app/record_listener.py)가 받아 이 모듈로 PostgreSQL 에 씀. 그래서 로봇을 돌리는 PC 에는
         psycopg2 도 접속 주소도 필요 없고, 수집기 PC 에만 있으면 됨.
켜는 법: 수집기 PC 에서 접속 주소 RD2_PG_URL (예: postgresql://사용자:비밀번호@호스트:5432/DB이름) 을 환경변수나 <저장소>/.env 에 적음.
         .env 는 git 에 안 올라감. 없으면 아무 일도 안 함 (CSV·SQLite 는 그대로 남음).
보내는 것: pour_runs·pour_target_steps (SQLite pour.db 와 같은 칸 + pc), cup_pours, 그 밖의 CSV 줄은 csv_rows 표에 jsonb 로.
안전:  로봇 동작에 영향이 없게 별도 스레드에서 보내고, 연결이 안 되거나 드라이버(psycopg2 / psycopg)가 없으면 조용히 건너뜀
       (건너뛴 것은 나중에 `ros2 run labper pg_import` 로 한꺼번에 올림. 같은 줄을 두 번 올려도 중복되지 않음).
"""
import atexit
import hashlib
import json
import os
import queue
import re
import socket
import threading
import time

PC = socket.gethostname()
RETRY_S = 30.0                       # 연결 실패 뒤 다시 시도하기까지
_q = queue.Queue(maxsize=2000)
_thread = None
_lock = threading.Lock()
_state = {"conn": None, "down_until": 0.0, "warned": False}


def _repo_env():
    """저장소 맨 위의 .env (run_collector.sh 가 읽는 것과 같은 파일). 없으면 backend/.env"""
    d = os.path.dirname(os.path.realpath(__file__))
    while d != os.path.dirname(d):
        if os.path.isdir(os.path.join(d, "backend")) and os.path.isdir(os.path.join(d, "ws_dsr")):
            for f in (os.path.join(d, ".env"), os.path.join(d, "backend", ".env")):
                if os.path.isfile(f):
                    return f
        d = os.path.dirname(d)
    return os.path.expanduser("~/ws_cobot_pjt/R_D2/.env")


def url():
    """접속 주소 (없으면 None)"""
    u = os.environ.get("RD2_PG_URL")
    if u is not None:                    # 환경변수가 있으면 그 값을 따름 (빈 값 = 일부러 끔: 가상 로봇 시험 등)
        return u or None
    try:
        for line in open(_repo_env(), encoding="utf-8"):
            m = re.match(r"\s*(?:export\s+)?RD2_PG_URL\s*=\s*(.*?)\s*$", line)
            if m:
                return m.group(1).strip("'\"") or None
    except OSError:
        pass
    return None


def enabled():
    return bool(url())


def _driver():
    try:
        import psycopg2
        return psycopg2
    except ImportError:
        pass
    try:
        import psycopg
        return psycopg
    except ImportError:
        return None


def connect():
    """새 연결 (실패하면 예외). 호출한 쪽이 닫음"""
    drv = _driver()
    if drv is None:
        raise RuntimeError("psycopg2 도 psycopg 도 설치돼 있지 않음 (pip install psycopg2-binary)")
    return drv.connect(url(), connect_timeout=3)


def _warn(msg):
    if not _state["warned"]:
        _state["warned"] = True
        print(f"   (postgres 로 못 보냄: {msg} — 기록은 CSV·SQLite 에 남음, 나중에 pg_import 로 올릴 수 있음)", flush=True)


# ---------- 표 ----------
def _sqlite_cols(block):
    """pour_db 의 COLUMNS·STEP_COLUMNS 글에서 (이름, 형) 목록"""
    block = re.sub(r"--[^\n]*", "", block)
    return [(m.group(1), m.group(2)) for m in re.finditer(r"\b(\w+)\s+(TEXT|REAL|INTEGER)\b", block)]


_PGTYPE = {"TEXT": "text", "REAL": "double precision", "INTEGER": "bigint"}


def schema_sql():
    from labper import pour_db
    out = []
    for table, block, pk in (("pour_runs", pour_db.COLUMNS, "pc, run_id"),
                             ("pour_target_steps", pour_db.STEP_COLUMNS, "pc, run_id, step"),
                             ("cup_pours", pour_db.CUP_COLUMNS, "pc, run_id, site, step")):
        cols = ",\n  ".join(f'"{n}" {_PGTYPE[t]}' for n, t in _sqlite_cols(block))
        out.append(f'CREATE TABLE IF NOT EXISTS {table} (\n  pc text NOT NULL,\n  {cols},\n  PRIMARY KEY ({pk})\n)')
    out.append("CREATE TABLE IF NOT EXISTS csv_rows (\n  pc text NOT NULL, file text NOT NULL, row_hash text NOT NULL, run_id text,\n"
               "  row jsonb NOT NULL, saved_at timestamptz NOT NULL DEFAULT now(),\n  PRIMARY KEY (pc, file, row_hash)\n)")
    out.append("CREATE INDEX IF NOT EXISTS csv_rows_run ON csv_rows (file, run_id)")
    return out


def _num(v, typ):
    if v is None or v == "":
        return None
    if typ == "text":
        return str(v)
    try:
        return float(v) if typ == "double precision" else int(float(v))
    except (TypeError, ValueError):
        return None


def _upsert_sql(table, cols, pk):
    names = ", ".join(f'"{c}"' for c in ["pc"] + cols)
    ph = ", ".join(["%s"] * (len(cols) + 1))
    upd = ", ".join(f'"{c}" = EXCLUDED."{c}"' for c in cols if c not in pk)
    return f'INSERT INTO {table} ({names}) VALUES ({ph}) ON CONFLICT ({", ".join(chr(34) + k + chr(34) for k in ["pc"] + pk)}) DO UPDATE SET {upd}'


def table_row_args(table, row, pc=None):
    """(SQL, 값 목록): SQLite 와 같은 칸 이름의 dict -> pg upsert"""
    from labper import pour_db
    block, pk = {"pour_runs": (pour_db.COLUMNS, ["run_id"]), "cup_pours": (pour_db.CUP_COLUMNS, ["run_id", "site", "step"])}.get(
        table, (pour_db.STEP_COLUMNS, ["run_id", "step"]))
    cols = _sqlite_cols(block)
    use = [(n, _PGTYPE[t]) for n, t in cols if n in row]
    sql = _upsert_sql(table, [n for n, _ in use], pk)
    return sql, [pc or PC] + [_num(row[n], t) for n, t in use]


def row_hash(row):
    return hashlib.md5(json.dumps(row, ensure_ascii=False, sort_keys=True).encode("utf-8")).hexdigest()


def csv_row_args(name, row, pc=None):
    row = {k: ("" if v is None else str(v)) for k, v in row.items()}       # CSV 에서 읽은 줄(전부 글자)과 같은 모양으로 맞춤 -> 해시가 같아 중복 안 됨
    rid = row.get("실행ID") or row.get("run_id")
    sql = ("INSERT INTO csv_rows (pc, file, row_hash, run_id, row) VALUES (%s, %s, %s, %s, %s::jsonb) "
           "ON CONFLICT (pc, file, row_hash) DO NOTHING")
    return sql, [pc or PC, os.path.splitext(os.path.basename(name))[0], row_hash(row), rid, json.dumps(row, ensure_ascii=False)]


# ---------- 보내기 (별도 스레드) ----------
def _exec(sql, args):
    now = time.monotonic()
    if now < _state["down_until"]:
        return
    try:
        if _state["conn"] is None:
            c = connect()
            c.autocommit = True
            with c.cursor() as cur:
                for s in schema_sql():
                    cur.execute(s)
            _state["conn"] = c
        with _state["conn"].cursor() as cur:
            cur.execute(sql, args)
    except Exception as e:                      # 연결·드라이버·SQL 어느 것이든 로봇에는 영향 없게
        try:
            if _state["conn"] is not None:
                _state["conn"].close()
        except Exception:
            pass
        _state["conn"] = None
        _state["down_until"] = time.monotonic() + RETRY_S
        _warn(str(e).strip().splitlines()[0][:120] if str(e).strip() else type(e).__name__)


def _worker():
    while True:
        item = _q.get()
        try:
            if item is None:
                return
            _exec(*item)
        finally:
            _q.task_done()


def _submit(sql, args):
    global _thread
    if not enabled():
        return False
    with _lock:
        if _thread is None:
            _thread = threading.Thread(target=_worker, name="pg_sink", daemon=True)
            _thread.start()
            atexit.register(flush)
    try:
        _q.put_nowait((sql, args))
        return True
    except queue.Full:
        return False


def flush(timeout=6.0):
    """프로그램이 끝나기 전에 밀린 것을 보냄 (최대 timeout 초)"""
    if _thread is None:
        return
    t0 = time.monotonic()
    while _q.unfinished_tasks and time.monotonic() - t0 < timeout:
        time.sleep(0.1)


def send_run(row, pc=None):
    """pour_db.save 가 SQLite 에 쓴 한 줄 (dict). pc = 기록을 만든 PC (없으면 이 PC)"""
    return _submit(*table_row_args("pour_runs", row, pc))


def send_step(row, pc=None):
    return _submit(*table_row_args("pour_target_steps", row, pc))


def send_cup(row, pc=None):
    """pour_db.save_cup 이 SQLite 에 쓴 한 줄 (dict). 같은 붓기를 다시 보내면 그 줄을 고침"""
    return _submit(*table_row_args("cup_pours", row, pc))


def send_csv(name, row, pc=None):
    """append_csv 가 쓴 한 줄 (dict)"""
    return _submit(*csv_row_args(name, row, pc))


def send_record(msg):
    """record_pub 가 /labper/record 로 보낸 기록 하나 (dict: pc, kind=run|step|cup|row, name, row). 수집기가 부름. 옛 이름 kind="csv" 도 받는다 (아직 옛 코드인 로봇 PC 대비)"""
    kind, row, pc = msg.get("kind"), msg.get("row"), msg.get("pc")
    if not isinstance(row, dict):
        return False
    if kind == "run":
        return send_run(row, pc)
    if kind == "step":
        return send_step(row, pc)
    if kind == "cup":
        return send_cup(row, pc)
    if kind in ("row", "csv"):
        return send_csv(str(msg.get("name", "")), row, pc)
    return False
