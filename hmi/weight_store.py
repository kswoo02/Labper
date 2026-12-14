"""'무게 추정' 화면의 계산. Qt 를 쓰지 않는다(시험하기 쉽게). 읽기 전용이다.
추정 식 자체는 backend/app/weight.py 에 있다.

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
import sys
import time

import pour_store

sys.path.append(os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "backend", "app"))
import weight   # noqa: E402  추정 식은 수집기와 같은 것을 쓴다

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


def corr(xs, ys):
    n = len(xs)
    if n < 3:
        return None
    mx, my = sum(xs) / n, sum(ys) / n
    sx = math.sqrt(sum((x - mx) ** 2 for x in xs)); sy = math.sqrt(sum((y - my) ** 2 for y in ys))
    return sum((x - mx) * (y - my) for x, y in zip(xs, ys)) / (sx * sy) if sx and sy else None


def joint_corrs(items):
    """관절 1~6 토크 차이와 저울 무게의 상관 [r1..r6] (없으면 None 칸)."""
    use = [it for it in items if it.get("jt")]
    return [corr([it["scale_g"] for it in use], [it["jt"][j] for it in use]) if len(use) >= 3 else None for j in range(6)]


def _stats(rows):
    """추정이 있는 줄들 -> {"n","rms","bias","within"(오차 15 g 안 %),"rms_z"(Z 힘만 쓴 식)}. 없으면 None."""
    if not rows:
        return None
    e = [r["est"] - r["scale_g"] for r in rows]
    z = [r["z_only"] - r["scale_g"] for r in rows]
    n = len(rows)
    return {"n": n, "rms": math.sqrt(sum(x * x for x in e) / n), "bias": sum(e) / n,
            "within": 100.0 * sum(abs(x) <= 15 for x in e) / n, "rms_z": math.sqrt(sum(x * x for x in z) / n)}


def compare(items):
    """items(시각 순): [{"scale_g","z","jt"|None,"started_at"}] -> 화면에 줄 값. 지금 쓰는 추정 식을 저울 무게와 비교한다.
    빈 병(EMPTY_MAX_G 이하)은 추정 범위 밖이라 오차에 넣지 않는다. fit = 식을 맞출 때 쓴 날짜의 실행."""
    rows = []
    for it in items:
        r = weight.estimate(it["z"], "A", it.get("jt")) if it["scale_g"] > EMPTY_MAX_G else None
        rows.append(dict(it, est=r and r["weight_g"], z_only=r and r["weight_z_g"], method=r and r["method"],
                         fit=it["started_at"][:10] < weight.FIT_UNTIL))
    used = [r for r in rows if r["est"] is not None]
    groups = []
    for w in sorted({r["scale_g"] for r in rows}):
        g = [r for r in used if r["scale_g"] == w]
        n = len(g)
        mean = sum(r["est"] for r in g) / n if n else None
        groups.append({"scale_g": w, "n": n, "mean": mean,
                       "sd": math.sqrt(sum((r["est"] - mean) ** 2 for r in g) / n) if n else None,
                       "gap": mean - w if n else None, "gap_z": sum(r["z_only"] for r in g) / n - w if n else None})
    new = _stats([r for r in used if not r["fit"]])
    return {"rows": rows, "all": _stats(used), "new": new, "groups": groups, "joint_corr": joint_corrs(items),
            "warnings": warnings(used, new)}


def warnings(used, new):
    if not used:
        return ["분석할 실행이 없습니다 (pour.db 와 실행 기록 파일을 확인하세요)"]
    w = []
    if not new:
        w.append(f"아직 새로 잰 실행이 없습니다. 아래 값은 식을 맞출 때 쓴 {weight.FIT_UNTIL} 전 데이터라 실제보다 좋게 나옵니다.")
    elif new["n"] < 20:
        w.append(f"새로 잰 실행이 {new['n']}건뿐입니다. 20건 이상은 있어야 오차를 믿을 수 있습니다.")
    w.append("토크를 쓰는 식은 A 자리의 잡는 자세에서만 맞췄습니다. B 자리와 다른 자세는 Z 힘만 씁니다.")
    w.append("저울 무게 250~600 g 밖의 병은 확인하지 않았습니다.")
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
