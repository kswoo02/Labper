"""컵으로 붓기(cup_pour) 기록을 읽는다. 읽기 전용이고 Qt 를 쓰지 않는다(시험하기 쉽게).

데이터: PostgreSQL csv_rows 표(RD2_PG_URL 이 있고 psycopg2 가 있을 때, 모든 PC 의 기록)를 먼저 보고,
        안 되면 이 PC 의 labper/logs/cup_pour*.csv 를 읽는다. 어느 쪽이든 실패해도 빈 결과를 돌려준다 (화면이 죽으면 안 됨).
CSV 는 시기마다 칸이 조금 달라서(cup_pour.csv ~ cup_pour6.csv) 이름을 맞춰 한 모양으로 바꾼다.
"""
import csv
import glob
import json
import os
import re
import socket

HERE = os.path.dirname(os.path.abspath(__file__))
REPO = os.path.abspath(os.path.join(HERE, ".."))
LOG_DIR = os.environ.get("RD2_CUP_LOGS") or os.path.join(REPO, "labper", "logs")
FILE_RE = re.compile(r"^cup_pour\d*$")                  # cup_pour, cup_pour2 ... (cup_steps·cup_force·cup_grip 은 아님)

# 한 모양의 이름 <- CSV 칸 이름 (앞에 있는 것부터 찾음)
FIELDS = {
    "n": ("단계",), "goal": ("목표(g)",), "cup0": ("컵 처음(g)", "들 때 컵(g)"), "cup_before": ("붓기 전 컵(g)",),
    "rec_deg": ("추천(deg)",), "est": ("예상 양(g)",), "pick_deg": ("고른 각도(deg)",), "deg": ("실제 각도(deg)",),
    "safety": ("안전장치",), "slip": ("미끄러짐",), "robot_g": ("로봇 누적(g)",), "scale_g": ("저울 총(g)",),
    "poured": ("이번에 나온 양(g)", "저울 나온 양(g)"), "judge": ("판단",), "force": ("잡는 힘(N)",),
}


def _num(v):
    try:
        return float(v)
    except (TypeError, ValueError):
        return None


def normalize(row):
    """CSV 한 줄(dict) -> 한 모양의 단계 dict (run_id 포함). 실행ID 가 없으면 None"""
    row = {(k or "").lstrip("﻿"): v for k, v in row.items()}
    rid = row.get("실행ID") or row.get("run_id")
    if not rid:
        return None
    out = {"run_id": rid}
    for key, names in FIELDS.items():
        v = next((row[n] for n in names if n in row and row[n] not in ("", None)), None)
        out[key] = v if key in ("safety", "slip", "judge") else _num(v)
    return out


def _from_csv():
    pc, steps = socket.gethostname(), []
    for path in sorted(glob.glob(os.path.join(LOG_DIR, "cup_pour*.csv"))):
        if not FILE_RE.match(os.path.splitext(os.path.basename(path))[0]):
            continue
        with open(path, newline="", encoding="utf-8-sig") as fp:
            for r in csv.DictReader(fp):
                s = normalize(r)
                if s:
                    s.update(pc=pc, file=os.path.basename(path))
                    steps.append(s)
    return steps


def _from_pg():
    """PostgreSQL csv_rows 에서. 접속 주소·드라이버가 없거나 안 붙으면 None"""
    url = os.environ.get("RD2_PG_URL")
    if url is None:                                       # 환경변수가 아예 없을 때만 .env 를 봄 (빈 값 = 일부러 끔)
        try:
            for line in open(os.path.join(REPO, ".env"), encoding="utf-8"):
                m = re.match(r"\s*(?:export\s+)?RD2_PG_URL\s*=\s*(.*?)\s*$", line)
                if m:
                    url = m.group(1).strip("'\"")
        except OSError:
            pass
    if not url:
        return None
    try:
        try:
            import psycopg2 as drv
        except ImportError:
            import psycopg as drv
        con = drv.connect(url, connect_timeout=3)
    except Exception:
        return None
    try:
        with con.cursor() as cur:
            cur.execute("select pc, file, row from csv_rows where file ~ '^cup_pour[0-9]*$' order by pc, file, saved_at")
            out = []
            for pc, file, row in cur.fetchall():
                s = normalize(row if isinstance(row, dict) else json.loads(row))
                if s:
                    s.update(pc=pc, file=file + ".csv")
                    out.append(s)
            return out
    except Exception:
        return None
    finally:
        con.close()


def load_steps():
    """(단계 목록, 출처 글). PostgreSQL 이 되면 거기서 읽고, 거기에 아직 없는 실행(아직 못 올라간 최근 것)은 이 PC 의 CSV 로 채운다.
    PostgreSQL 이 안 되면 이 PC 의 CSV 만"""
    pg = _from_pg()
    local = _from_csv()
    if pg is None:
        return local, "이 PC 의 CSV"
    have = {s["run_id"] for s in pg}
    extra = [s for s in local if s["run_id"] not in have]
    return pg + extra, "PostgreSQL" + (" + 이 PC 의 CSV" if extra else "")


def group_runs(steps):
    """단계 목록 -> 실행 목록 (최근 것부터). 실행 = (pc, run_id) 하나"""
    runs = {}
    for s in steps:
        runs.setdefault((s["pc"], s["run_id"]), []).append(s)
    out = []
    for (pc, rid), ss in runs.items():
        ss.sort(key=lambda x: (x["n"] is None, x["n"]))
        poured = [x["poured"] for x in ss if x["poured"] is not None]
        scale = [x["scale_g"] for x in ss if x["scale_g"] is not None]
        out.append({
            "run_id": rid, "pc": pc, "file": ss[0]["file"], "goal": ss[0]["goal"], "steps": ss, "n": len(ss),
            "poured_total": round(sum(poured), 2) if poured else None,
            "scale_last": scale[-1] if scale else None,
            "deg_max": max((x["deg"] for x in ss if x["deg"] is not None), default=None),
            "slip": any(x["slip"] == "예" for x in ss), "safety": any(x["safety"] == "예" for x in ss),
        })
    out.sort(key=lambda r: r["run_id"], reverse=True)
    return out




def _stat(errs):
    """오차 목록 -> {"n","bias"(평균),"rms"} 없으면 None"""
    if not errs:
        return None
    n = len(errs)
    return {"n": n, "bias": sum(errs) / n, "rms": (sum(e * e for e in errs) / n) ** 0.5}


def base_weights(steps):
    """실행마다 받는 병의 붓기 전 무게 = 1단계의 (저울 총 - 이번에 나온 양). 1단계 값이 없으면 {} 에 없음"""
    first = {}
    for s in steps:
        if s.get("scale_g") is None or s.get("poured") is None or s.get("n") is None:
            continue
        if s["run_id"] not in first or s["n"] < first[s["run_id"]][0]:
            first[s["run_id"]] = (s["n"], s["scale_g"] - s["poured"])
    return {rid: v[1] for rid, v in first.items() if v[0] == 1}


def weight_rows(steps):
    """무게 추정: 로봇이 J4·J5 토크로 잰 받는 병 무게(로봇 누적 + 1단계 붓기 전 무게) 와 저울 총(g) 비교.
    1단계 붓기 전 무게를 모르는 실행은 기준이 없으므로 뺀다.
    -> (줄 목록 [{run_id, n, robot_total, scale_g, err}], 통계)"""
    rows = []
    base = base_weights(steps)
    for s in steps:
        if s.get("robot_g") is None or s.get("scale_g") is None or s["run_id"] not in base:
            continue
        total = s["robot_g"] + base[s["run_id"]]
        rows.append({"run_id": s["run_id"], "pc": s["pc"], "n": s["n"], "robot_total": total, "scale_g": s["scale_g"], "err": total - s["scale_g"]})
    rows.sort(key=lambda r: (r["run_id"], r["n"] is None, r["n"]), reverse=True)
    return rows, _stat([r["err"] for r in rows])


def pour_rows(steps):
    """붓는 양 추정: 붓기 전에 예상한 양(예상 양)과 저울로 잰 이번에 나온 양 비교.
    -> (줄 목록 [{run_id, n, deg, est, poured, err}], 통계)"""
    rows = []
    for s in steps:
        if s.get("est") is None or s.get("poured") is None:
            continue
        rows.append({"run_id": s["run_id"], "pc": s["pc"], "n": s["n"], "deg": s["deg"], "est": s["est"], "poured": s["poured"], "err": s["est"] - s["poured"]})
    rows.sort(key=lambda r: (r["run_id"], r["n"] is None, r["n"]), reverse=True)
    return rows, _stat([r["err"] for r in rows])


EMPTY_G = 80.0          # 받는 병(빈 병) 무게. 저울 값이 없을 때 대시보드의 추정에만 씀 (분석의 무게 추정은 1단계 붓기 전 저울 값을 씀)


def last_line(steps):
    """대시보드용 한 줄: 가장 최근 컵 붓기 단계에서 로봇이 잰 받는 병 무게. 없으면 ''."""
    rows = [s for s in steps if s.get("robot_g") is not None]
    if not rows:
        return ""
    s = max(rows, key=lambda x: (x["run_id"], x["n"] or 0))
    base = base_weights(steps).get(s["run_id"], EMPTY_G)       # 실제로는 저울 값을 안 넣으므로 보통 빈 병 80 g 기준
    text = f"컵 붓기 {int(s['n']) if s['n'] else '?'}번 · 받는 병 약 {s['robot_g'] + base:.0f} g (추정)"
    return text + f" · {s['run_id']}"
