"""'무게 추정' 화면의 계산. Qt 를 쓰지 않는다(시험하기 쉽게). 읽기 전용이다.

pour_unit 은 병을 잡기 직전(빈손, 5단계)과 들어 올린 직후(7단계)에 멈춰서 힘을 잰다. 실행 기록에는 그 두 단계의 마지막 값이 남아 있으므로
  로봇이 본 무게(g) = |Z 힘(7단계) - Z 힘(5단계)| / 9.80665 * 1000
으로 다시 계산한다. 관절 토크(jt)도 같은 두 시점의 차이를 쓴다. 저울 무게는 pour.db 의 a_before_g (사람이 입력).
"""
import glob
import json
import math
import os
import re
import sqlite3
import time

import pour_store

G = 9.80665
RUNS_DIR = os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "backend", "data", "runs")
EMPTY_MAX_G = 120.0          # 이 이하의 저울 무게는 '빈 병'으로 본다 (빈 병 80 g)
WEIGHT_STATUS = os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "backend", "data", "weight_status.json")   # 수집기가 씀(backend/app/weight.py)
STEP_ZERO, STEP_LIFT = 5, 7  # 빈손 힘 재기, 들어 올린 뒤 무게 재기
UNIT_RE = re.compile(r"^unit_(\d+)\b")


def load_weighed(path=None):
    """pour.db 에서 pour_unit 완료 실행 [{run_id, file_id, started_at, scale_g, robot_g, robot_gz, recv_g}] (시각 순). 없으면 []."""
    path = path or pour_store.db_path()
    if not os.path.exists(path):
        return []
    try:
        db = sqlite3.connect(f"file:{os.path.abspath(path)}?mode=ro", uri=True)
        db.row_factory = sqlite3.Row
        rows = db.execute("SELECT run_id, started_at, a_before_g, a_robot_g, a_robot_gz, recv_after_g FROM pour_runs "
                          "WHERE note LIKE 'pour_unit%' AND result='완료' AND a_before_g IS NOT NULL ORDER BY started_at").fetchall()
        db.close()
    except sqlite3.Error:
        return []
    out = []
    for r in rows:
        rid = r["run_id"] or ""
        out.append({"run_id": rid, "file_id": rid[5:] if rid.startswith("unit_") else rid, "started_at": r["started_at"],
                    "scale_g": float(r["a_before_g"]), "robot_g": r["a_robot_g"], "robot_gz": r["a_robot_gz"], "recv_g": r["recv_after_g"]})
    return out


def local_file(file_id, runs_dir=None):
    """실행 id(YYYYMMDD_HHMMSS) -> 로컬 실행 기록 파일 경로(완료본). 없으면 None."""
    hits = sorted(glob.glob(os.path.join(runs_dir or RUNS_DIR, f"{file_id}_*_pour_unit_완료.jsonl")))
    return hits[-1] if hits else None


def features(rows):
    """실행 기록 줄들(runs_store.parse_rows 결과) -> {"z": 로봇이 본 무게(g), "jt": 관절 6개 토크 차이(Nm)}. 두 단계의 힘을 못 찾으면 None."""
    last = {}
    for r in rows:
        m = UNIT_RE.match(r.get("phase") or "")
        if not m:
            continue
        n = int(m.group(1))
        if n in (STEP_ZERO, STEP_LIFT):
            d = last.setdefault(n, {})
            for k in ("force", "jt"):
                if k in r:
                    d[k] = r[k]
    a, b = last.get(STEP_ZERO, {}), last.get(STEP_LIFT, {})
    if "force" not in a or "force" not in b:
        return None
    out = {"z": abs(b["force"][2] - a["force"][2]) / G * 1000.0, "jt": None}
    if "jt" in a and "jt" in b:
        out["jt"] = [y - x for x, y in zip(a["jt"], b["jt"])]
    return out


def fit_line(xs, ys):
    """y = 기울기*x + 오프셋. 반환 {"n","slope","offset","sd","loo"} (loo: 한 건 빼고 맞힌 무게 오차 g, 거꾸로 y 로 x 를 추정). 점이 모자라면 None."""
    n = len(xs)
    if n < 3 or len(set(xs)) < 2:
        return None

    def ols(a, b):
        ma, mb = sum(a) / len(a), sum(b) / len(b)
        sa = sum((u - ma) ** 2 for u in a)
        if sa == 0:
            return None
        s = sum((u - ma) * (v - mb) for u, v in zip(a, b)) / sa
        return s, mb - s * ma
    f = ols(xs, ys)
    if not f:
        return None
    res = [y - (f[0] * x + f[1]) for x, y in zip(xs, ys)]
    sd = math.sqrt(sum(r * r for r in res) / n)
    errs = []
    for i in range(n):
        g = ols([y for j, y in enumerate(ys) if j != i], [x for j, x in enumerate(xs) if j != i])
        if g:
            errs.append(g[0] * ys[i] + g[1] - xs[i])
    loo = math.sqrt(sum(e * e for e in errs) / len(errs)) if errs else None
    return {"n": n, "slope": f[0], "offset": f[1], "sd": sd, "loo": loo}


def corr(xs, ys):
    n = len(xs)
    if n < 3:
        return None
    mx, my = sum(xs) / n, sum(ys) / n
    sx = math.sqrt(sum((x - mx) ** 2 for x in xs)); sy = math.sqrt(sum((y - my) ** 2 for y in ys))
    return sum((x - mx) * (y - my) for x, y in zip(xs, ys)) / (sx * sy) if sx and sy else None


def by_weight(items):
    """items: [{"scale_g","z"}] -> 무게마다 [{"scale_g","n","mean","sd","gap"}] (gap = 평균 - 저울 무게). 가벼운 것부터."""
    groups = {}
    for it in items:
        groups.setdefault(it["scale_g"], []).append(it["z"])
    out = []
    for w in sorted(groups):
        v = groups[w]; m = sum(v) / len(v)
        out.append({"scale_g": w, "n": len(v), "mean": m, "sd": math.sqrt(sum((x - m) ** 2 for x in v) / len(v)), "gap": m - w})
    return out


def joint_corrs(items):
    """관절 1~6 토크 차이와 저울 무게의 상관 [r1..r6] (없으면 None 칸)."""
    use = [it for it in items if it.get("jt")]
    return [corr([it["scale_g"] for it in use], [it["jt"][j] for it in use]) if len(use) >= 3 else None for j in range(6)]


def analyze(items):
    """items(시각 순): [{"scale_g","z","jt"|None,"started_at"}] -> 화면에 줄 모든 값.
    빈 병(저울 무게 EMPTY_MAX_G 이하)은 직선을 맞출 때 같이 쓰되, 따로 표시하고 400~500 g 직선을 연장한 값과 비교한다."""
    xs, ys = [it["scale_g"] for it in items], [it["z"] for it in items]
    fit = fit_line(xs, ys)
    full = [it for it in items if it["scale_g"] > EMPTY_MAX_G]
    fit_full = fit_line([it["scale_g"] for it in full], [it["z"] for it in full])
    empties = [it for it in items if it["scale_g"] <= EMPTY_MAX_G]
    empty = None
    if empties and fit_full:
        mean = sum(it["z"] for it in empties) / len(empties)
        empty = {"n": len(empties), "mean": mean, "scale_g": sum(it["scale_g"] for it in empties) / len(empties),
                 "predicted": fit_full["slope"] * empties[0]["scale_g"] + fit_full["offset"]}
    resid = [it["z"] - (fit["slope"] * it["scale_g"] + fit["offset"]) for it in items] if fit else []
    return {"n": len(items), "fit": fit, "fit_full": fit_full, "groups": by_weight(items), "joint_corr": joint_corrs(items),
            "empty": empty, "resid": resid, "warnings": warnings(items, fit, empty)}


def warnings(items, fit, empty):
    """지금 데이터로는 모르는 것을 화면에 적을 글."""
    w = []
    if not items:
        return ["분석할 실행이 없습니다 (pour.db 와 실행 기록 파일을 확인하세요)"]
    if len(items) < 20:
        w.append(f"건수가 {len(items)}건뿐입니다. 한 번 흔들림이 약 ±10 g 이라 20건 이상은 있어야 직선이 안정됩니다.")
    if not empty:
        w.append("빈 병 기준이 없습니다. 같은 방식으로 빈 병을 3~5번 들어 재 두면 오프셋 원인을 가릴 수 있습니다.")
    xs = [it["scale_g"] for it in items]
    if len(items) >= 6:
        t = list(range(len(items)))
        c = corr(t, xs)
        if c is not None and abs(c) > 0.7:
            w.append("시험 순서와 무게가 거의 같은 방향으로 바뀌었습니다. 시간이 지나며 값이 밀려도 무게 효과와 구분되지 않습니다. 무게를 섞어서 시험해 보세요.")
    if fit and not (0.9 <= fit["slope"] <= 1.1):
        w.append(f"기울기가 {fit['slope']:.2f} 입니다 (이상값 1.0). 센서 보정 또는 시간 밀림 때문일 수 있고, 원인은 확인되지 않았습니다.")
    if fit and fit["offset"] > 100:
        w.append(f"로봇 값이 저울 무게보다 약 {fit['offset']:.0f} g 큽니다. 빈 병·뚜껑 무게만으로 설명되는지 확인하세요.")
    w.append("저울 무게 범위 밖(너무 가볍거나 무거운 병)은 이 직선을 믿을 수 없습니다.")
    return w


def last_weight(path=None, now=None):
    """수집기가 마지막으로 잰 병 무게 (at 포함). 없거나 12시간보다 오래됐으면 None."""
    now = time.time() if now is None else now
    try:
        with open(path or WEIGHT_STATUS, encoding="utf-8") as f:
            d = json.load(f)
        return d if now - float(d["at"]) <= 12 * 3600 else None
    except (OSError, ValueError, KeyError, TypeError):
        return None


def weight_line(d):
    """화면에 쓸 한 줄. d 는 last_weight 의 결과."""
    at = time.strftime("%H:%M", time.localtime(d["at"]))
    text = f"병 무게 약 {d['weight_g']} g (±{d['error_g']}) · 액체 약 {d['liquid_g']} g · {d['bottle']} 자리 {at}"
    if not d.get("in_range", True):
        text += " · 확인한 범위 밖"
    if not d.get("verified_position", True):
        text += " · 이 자리는 확인 안 됨"
    return text
