"""들기(무게 재기) 1번을 1줄로 모은 CSV 를 만든다. 원본은 읽기만 한다.

  python3 docs/lift_weights_csv.py            -> backend/data/lift_weights.csv

읽는 것: backend/data/runs/*.jsonl (수집기 녹화), backend/data/pour.db (로봇 PC 가 읽은 Z, 저울 값).
로봇 PC 에만 있는 labper/logs/*.csv 는 읽지 않는다. 저울 값 중 work.log 에만 있는 것은 아래 LOG_SCALE 에 손으로 옮김."""
import csv
import datetime as dt
import glob
import json
import math
import os
import re
import sqlite3

ROOT = os.path.abspath(os.path.join(os.path.dirname(__file__), ".."))
DATA = os.path.join(ROOT, "backend", "data")
OUT = os.path.join(DATA, "lift_weights.csv")
G = 9.80665

# work.log 에 적힌 저울 값: (실행 파일 앞머리, 병 자리) -> g
LOG_SCALE = {("20261214_160044", "B"): 400, ("20261214_163223", "B"): 600}
# 저울 값이 틀렸거나 의심스러운 것 (work.log, docs/2026-12-15-lift-weight-A-vs-B.md)
SUSPECT = {("20261214_165145", "B"): "입력 400 은 틀린 값, 600 g 병으로 보임 (work.log 12-14 16:53)",
           ("20261214_165947", "B"): "입력 확인 안 됨",
           ("20261215_092", "A"): "입력 580 은 앞 B 값을 그대로 친 것으로 보임 (확인 안 됨)"}

COLS = ["날짜", "시각", "실행", "프로그램", "병자리", "빈손재기", "로봇Z_g(pour.db)", "수집기Z_g", "수집기_표본(빈손/든뒤)",
        "dJ1_Nm", "dJ2_Nm", "dJ3_Nm", "dJ4_Nm", "dJ5_Nm", "dJ6_Nm", "저울_g", "저울_출처", "보정식_g", "보정식-저울_g", "비고"]


NAMES = {"unit": "pour_unit", "target": "pour_target", "probe": "tilt_probe"}   # pour.db run_id 앞머리 (없으면 pour_move)


def stamp(s):
    m = re.search(r"(\d{8}_\d{6})", s)
    return dt.datetime.strptime(m.group(1), "%Y%m%d_%H%M%S") if m else None


def mean(rows):
    return [sum(c) / len(c) for c in zip(*rows)] if rows else None


def pairs(path):
    """실행 파일 하나에서 (빈손 단계, 든 뒤 단계) 짝. 멈춰 있는 줄만 평균."""
    segs, last = [], None
    with open(path, encoding="utf-8") as f:
        for line in f:
            try:
                d = json.loads(line)
            except ValueError:
                continue
            p = d.get("phase", "")
            if p != last:
                segs.append((p, []))
                last = p
            segs[-1][1].append(d)
    zero = None
    for p, rows in segs:
        if "빈손 힘 재기" not in p and "무게 재기" not in p:
            continue
        still = [d for d in rows if max(map(abs, d.get("vel") or [1])) < 0.002]
        F = [d["force"] for d in still if d.get("force")]
        T = [d["jt"] for d in still if d.get("jt")]
        rec = {"p": p, "F": mean(F), "T": mean(T), "n": len(F), "t": rows[0].get("t"),
               "F1": F[-1] if F else None, "T1": T[-1] if T else None}   # 마지막 값 (수집기 추정 식은 이것에 맞춤)
        if "빈손 힘 재기" in p:
            zero = rec
        elif zero:
            m = re.search(r"([AB]) 자리|(통) 위", zero["p"])
            yield (m.group(1) or m.group(2)) if m else "", "들 자세" in zero["p"], "아래에서 올라와" in zero["p"], zero, rec
            zero = None


def formula(z, bottle, same, below=False):
    """pour_move / weight.py 의 Z 식: 같은 자세 빈손이면 B·통은 그대로, 아래에서 올라와 잰 A 도 그대로, 그 밖에는 (Z-174)/1.126"""
    return z if same and (below or bottle in ("B", "통")) else (z - 174.0) / 1.126


def load_db():
    c = sqlite3.connect(f"file:{os.path.join(DATA, 'pour.db')}?mode=ro", uri=True)
    c.row_factory = sqlite3.Row
    out = []
    for r in c.execute("select * from pour_runs"):
        t = stamp(r["run_id"])
        for b in ("A", "B"):
            z, s = r[f"{b.lower()}_robot_gz"], r[f"{b.lower()}_before_g"]
            if t and (z is not None or s is not None):
                out.append({"id": r["run_id"], "t": t, "b": b, "z": z, "scale": s, "used": False})
    return out


def collect():
    """들기 1번 = dict 1개 (시각 순). HMI '무게 추정' 화면도 이것을 쓴다."""
    db, rows = load_db(), []
    for path in sorted(glob.glob(os.path.join(DATA, "runs", "*.jsonl"))):
        name = os.path.basename(path)
        t0 = stamp(name)
        prog = name.split("_", 3)[3].rsplit("_", 1)[0]
        if t0 is None or prog == "hyst_test":          # hyst_test 는 빈손 시험이라 병 무게가 없음
            continue
        for bottle, same, below, z, l in pairs(path):
            cz = abs(l["F"][2] - z["F"][2]) / G * 1000 if z["F"] and l["F"] else None
            dj = [b - a for a, b in zip(z["T"], l["T"])] if z["T"] and l["T"] else None
            m = next((d for d in db if not d["used"] and d["b"] == bottle and -5 <= (d["t"] - t0).total_seconds() <= (150 if prog.startswith("full_process") else 5)), None)
            if m:
                m["used"] = True
            when = dt.datetime.fromtimestamp(l["t"]) if l["t"] else t0
            lz = abs(l["F1"][2] - z["F1"][2]) / G * 1000 if z["F1"] and l["F1"] else None
            ldj = [b - a for a, b in zip(z["T1"], l["T1"])] if z["T1"] and l["T1"] else None
            rows.append((when, name[:15], prog, bottle, same, m and m["z"], cz, f"{z['n']}/{l['n']}", dj, m and m["scale"], below, lz, ldj))
    for d in db:                                       # 녹화 파일이 없는 pour.db 기록
        if not d["used"]:
            rows.append((d["t"], d["t"].strftime("%Y%m%d_%H%M%S"), NAMES.get(d["id"].split("_")[0], "pour_move"), d["b"], None,
                         d["z"], None, "", None, d["scale"], False, None, None))
    out = []
    for when, run, prog, b, same, dbz, cz, n, dj, scale, below, lz, ldj in sorted(rows, key=lambda r: (r[0], r[3])):
        src = "pour.db 입력" if scale is not None else ""
        if (run, b) in LOG_SCALE:
            scale, src = LOG_SCALE[(run, b)], "work.log"
        note = next((v for (k, kb), v in SUSPECT.items() if run.startswith(k) and kb == b), "")
        z = dbz if dbz is not None else cz
        fg = formula(z, b, same, below) if z is not None and same is not None else None
        if z is not None and z < 50:
            note = (note + " 무게가 안 걸림(가상이거나 병 없음)").strip()
            fg = None
        elif fg is not None and scale and dbz is None and abs(fg - scale) > 100 and not note:
            note = "수집기 값만 있고 저울과 100 g 넘게 다름 (표본 의심, 확인 안 됨)"
        out.append({"when": when.strftime("%Y-%m-%d %H:%M:%S"), "run": run, "program": prog, "bottle": b, "same": same,
                    "below": below, "dbz": dbz, "cz": cz, "z": z, "n": n, "djt": dj, "scale": scale, "src": src,
                    "formula": fg, "note": note, "last_z": lz, "last_djt": ldj})
    return out


def main():
    rows = collect()
    r1 = lambda v: "" if v is None or (isinstance(v, float) and math.isnan(v)) else round(v, 1)
    with open(OUT, "w", newline="", encoding="utf-8-sig") as f:
        w = csv.writer(f)
        w.writerow(COLS)
        for r in rows:
            fg, scale, same, dj = r["formula"], r["scale"], r["same"], r["djt"]
            diff = fg - scale if fg is not None and scale and not r["note"] else None
            date, clock = r["when"].split(" ")
            w.writerow([date, clock, r["run"], r["program"], r["bottle"],
                        "" if same is None else ("드는 자세, 아래에서" if r["below"] else "드는 자세" if same else "예전(병 자리)"),
                        r1(r["dbz"]), r1(r["cz"]), r["n"], *([round(x, 3) for x in dj] if dj else [""] * 6),
                        r1(scale), r["src"], r1(fg), r1(diff), r["note"]])
    print(f"{OUT}: {len(rows)} 줄")


if __name__ == "__main__":
    main()
