# -*- coding: utf-8 -*-
"""이미 쌓인 기록을 PostgreSQL 에 올림 (pg_sink 가 못 보낸 것, 처음 옮길 때). 같은 줄은 두 번 올려도 중복되지 않음.
   ros2 run labper pg_import --check        올릴 개수만 세어 봄 (접속 안 함)
   ros2 run labper pg_import                pour.db 의 pour_runs·pour_target_steps·cup_pours 와 labper/logs/*.csv 를 올림
   ros2 run labper pg_import --pc 이름      기록을 만든 PC 이름 (기본: 이 PC. 다른 PC 에서 받은 CSV 면 그 PC 이름을 적음)
접속 주소는 RD2_PG_URL (환경변수 또는 backend/.env). 로봇은 안 움직임.
"""
import argparse
import csv
import glob
import os
import sqlite3
import sys

from labper import pg_sink, pour_db


def _sqlite_rows(table):
    path = pour_db.db_path()
    if not os.path.exists(path):
        return []
    db = sqlite3.connect(f"file:{path}?mode=ro", uri=True)
    db.row_factory = sqlite3.Row
    try:
        return [dict(r) for r in db.execute(f"SELECT * FROM {table}")]
    except sqlite3.Error:
        return []
    finally:
        db.close()


def _log_dir():
    """CSV 폴더: 저장소의 labper/logs (소스든 설치본이든 위로 올라가며 찾음), 없으면 pour_move.LOG_DIR"""
    d = os.path.dirname(os.path.realpath(__file__))
    while d != os.path.dirname(d):
        if os.path.isdir(os.path.join(d, "backend")) and os.path.isdir(os.path.join(d, "labper", "logs")):
            return os.path.join(d, "labper", "logs")
        d = os.path.dirname(d)
    from labper import pour_move
    return pour_move.LOG_DIR


def _csv_files():
    return sorted(glob.glob(os.path.join(_log_dir(), "*.csv")))


def _csv_rows(path):
    with open(path, newline="", encoding="utf-8-sig") as fp:
        rows = list(csv.DictReader(fp))
    over = sum(1 for r in rows if None in r)
    if over:                                 # 머리줄보다 칸이 많은 줄: 넘친 값은 이름을 몰라 못 올림 (하나 때문에 전체가 멈추지 않게, 12-17)
        print(f"  !! {os.path.basename(path)}: {over} 줄이 머리줄보다 칸이 많음 -> 넘친 칸은 빼고 올림. 머리줄을 고칠 것", flush=True)
    # 칸이 모자란 옛 줄은 없는 칸을 뺌: 전에 올린 줄과 해시가 같아 중복되지 않음
    return [{k: v for k, v in r.items() if k is not None and v is not None} for r in rows]


def _send_many(con, cur, sql_args):
    """같은 SQL 끼리 묶어 1000줄씩 한 번에 보내고 커밋 (한 줄씩 보내면 초당 70줄 정도라 너무 느림). 보낸 줄 수를 돌려줌"""
    groups = {}
    for sql, args in sql_args:
        groups.setdefault(sql, []).append(args)
    try:
        from psycopg2.extras import execute_batch
    except ImportError:                      # psycopg 3: executemany 가 알아서 묶어 보냄
        execute_batch = None
    n = 0
    for sql, rows in groups.items():
        for i in range(0, len(rows), 1000):
            part = rows[i:i + 1000]
            if execute_batch:
                execute_batch(cur, sql, part, page_size=1000)
            else:
                cur.executemany(sql, part)
            con.commit()
            n += len(part)
    return n


def main():
    ap = argparse.ArgumentParser(description="쌓인 기록을 PostgreSQL 에 올림")
    ap.add_argument("--check", action="store_true", help="올릴 개수만 세고 접속하지 않음")
    ap.add_argument("--pc", default=pg_sink.PC, help="기록을 만든 PC 이름 (기본: 이 PC)")
    a = ap.parse_args(sys.argv[1:] if len(sys.argv) > 1 else [])
    runs, steps, cups = _sqlite_rows("pour_runs"), _sqlite_rows("pour_target_steps"), _sqlite_rows("cup_pours")
    files = [(os.path.basename(f), _csv_rows(f)) for f in _csv_files()]
    print(f"올릴 것: pour_runs {len(runs)}줄, pour_target_steps {len(steps)}줄, cup_pours {len(cups)}줄, CSV {len(files)}개 ({sum(len(r) for _, r in files)}줄) | PC 이름 {a.pc}")
    if a.check:
        return
    if not pg_sink.enabled():
        sys.exit("RD2_PG_URL 이 없음: 환경변수나 backend/.env 에 접속 주소를 적을 것")
    pg_sink.PC = a.pc
    con = pg_sink.connect()
    n = 0
    with con.cursor() as cur:
        for s in pg_sink.schema_sql():
            cur.execute(s)
        con.commit()
        for table, rows in (("pour_runs", runs), ("pour_target_steps", steps), ("cup_pours", cups)):
            n += _send_many(con, cur, [pg_sink.table_row_args(table, r) for r in rows])
            print(f"  {table}: {len(rows)} 줄 보냄", flush=True)
        for name, rows in files:
            n += _send_many(con, cur, [pg_sink.csv_row_args(name, r, a.pc) for r in rows])
            print(f"  {name}: {len(rows)} 줄 보냄", flush=True)
        for t in ("pour_runs", "pour_target_steps", "cup_pours", "csv_rows"):
            cur.execute(f"SELECT count(*) FROM {t}")
            print(f"  {t}: {cur.fetchone()[0]} 줄")
    con.close()
    print(f"보냄 {n} 줄 (이미 있던 줄은 덮어쓰거나 건너뜀)")


if __name__ == "__main__":
    main()
