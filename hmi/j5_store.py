"""붓기 단계별 기록(pour.db 의 pour_target_steps)을 읽고 정리한다. Qt 를 쓰지 않는다.

한 단계 = 병을 한 번 기울였다 돌아온 시도. 단계마다 기울인 각도, 손목 J5 토크 변화(mNm), 로봇이 잰 누적 부은 양,
(사람이 저울 값을 넣었으면) 저울로 잰 누적 부은 양이 남는다. 빠진 양(g) = 계수 x J5 변화(mNm) (labper/pour_target.py)."""
import os
import re
import sqlite3

DB = os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "backend", "data", "pour.db")
J5_G_DEFAULT = 0.355          # pour_runs 에 계수가 없을 때


def load_steps(path=None):
    """[{run, when, step, stop_deg, end_deg, j5_mnm, est_j5, est_fz, est, scale, coef}] 실행 시각 순, 단계 순. 파일이 없으면 []."""
    path = path or DB
    if not os.path.exists(path):
        return []
    db = sqlite3.connect(f"file:{path}?mode=ro", uri=True)
    try:
        q = ("SELECT s.run_id, s.at, s.step, s.stop_deg, s.end_deg, s.j5_mnm, s.est_j5_g, s.est_fz_g, s.est_g, s.scale_poured_g, r.j5_g "
             "FROM pour_target_steps s LEFT JOIN pour_runs r ON r.run_id = s.run_id ORDER BY s.at, s.run_id, s.step")
        rows = db.execute(q).fetchall()
    except sqlite3.Error:
        return []
    finally:
        db.close()
    out = []
    for run, at, step, stop, end, j5, e5, ez, est, sc, coef in rows:
        out.append({"run": run, "when": at, "step": step, "stop_deg": stop, "end_deg": end, "j5_mnm": j5, "est_j5": e5,
                    "est_fz": ez, "est": est, "scale": sc, "coef": coef or J5_G_DEFAULT})
    return out


def with_increments(steps):
    """각 단계에 '이번에 나온 양'을 붙인다: gain(로봇 추정 차이), scale_gain(저울 차이, 앞 단계 저울 값이 있을 때만), angle(그래프에 쓸 각도).
    누적 값에서 앞 단계 것을 뺀다. 실행이 바뀌면 처음부터 다시 센다."""
    out, prev = [], None
    for s in steps:
        same = prev is not None and prev["run"] == s["run"]
        d = dict(s)
        d["angle"] = s["stop_deg"] if s["stop_deg"] is not None else s["end_deg"]
        if s["est"] is not None:
            d["gain"] = s["est"] - (prev["est"] if same and prev["est"] is not None else 0.0) if (same or s["step"] == 1) else None
        else:
            d["gain"] = None
        if s["scale"] is not None and (not same and s["step"] == 1):
            d["scale_gain"] = s["scale"]
        elif s["scale"] is not None and same and prev["scale"] is not None:
            d["scale_gain"] = s["scale"] - prev["scale"]
        else:
            d["scale_gain"] = None
        out.append(d)
        prev = s
    return out


def _rms(v):
    return (sum(x * x for x in v) / len(v)) ** 0.5 if v else None


def summary(steps):
    """저울 값이 있는 단계만으로: 건수, 맞춘 계수(원점을 지나는 최소제곱), 지금 계수, J5·Fz 추정 오차(치우침·RMS)."""
    use = [s for s in steps if s["scale"] is not None and s["j5_mnm"] is not None]
    if not use:
        return {"n": 0, "total": len(steps), "coef_fit": None, "coef_now": steps[-1]["coef"] if steps else J5_G_DEFAULT,
                "j5": None, "fz": None}
    xx = sum(s["j5_mnm"] ** 2 for s in use)
    fit = sum(s["j5_mnm"] * s["scale"] for s in use) / xx if xx else None
    now = steps[-1]["coef"]
    e5 = [now * s["j5_mnm"] - s["scale"] for s in use]
    ez = [s["est_fz"] - s["scale"] for s in use if s["est_fz"] is not None]
    pack = lambda e: {"bias": sum(e) / len(e), "rms": _rms(e)} if e else None
    return {"n": len(use), "total": len(steps), "coef_fit": fit, "coef_now": now, "j5": pack(e5), "fz": pack(ez)}


# 무게를 잰 방법 (병 이름과 날짜로 추정한다. pour.db 에 방법 칸이 없다. labper 의 pour_move 가 바뀐 날을 기준으로 함)
METHODS = ["A 토크 식", "A Z 보정식", "B Z 그대로", "B Z 보정식"]
A_TORQUE_FROM = "2026-12-15 12:18"     # A 를 J2+J3 관절 토크로 재기 시작 (92e522c)
B_RAW_FROM = "2026-12-14 15:46"        # B 를 Z 그대로 재기 시작


def method_of(bottle, when):
    """병과 시각으로 로봇이 무게를 잴 때 쓴 방법을 추정."""
    if bottle == "A":
        return METHODS[0] if when >= A_TORQUE_FROM else METHODS[1]
    return METHODS[2] if when >= B_RAW_FROM else METHODS[3]


def load_firsts(steps, path=None):
    """실행마다 한 줄: {run, when, bottle, weight(로봇이 잰 병 무게 g), method, scaled(사람이 저울 값을 넣었나), angle1(첫 시도 각도), poured1(첫 시도에서 나온 양 g, 추정), n(시도 수)}.
    steps 는 load_steps() 결과. 로봇이 잰 무게가 없는 실행은 weight 가 None."""
    path = path or DB
    if not os.path.exists(path):
        return []
    db = sqlite3.connect(f"file:{path}?mode=ro", uri=True)
    try:
        info = {r[0]: r[1:] for r in db.execute("SELECT run_id, started_at, note, a_robot_g, b_robot_g, a_before_g, b_before_g FROM pour_runs")}
    except sqlite3.Error:
        return []
    finally:
        db.close()
    by_run = {}
    for st in steps:
        by_run.setdefault(st["run"], []).append(st)
    out = []
    for run, rs in by_run.items():
        first = min(rs, key=lambda r: r["step"])
        when, note, a_rob, b_rob, a_sc, b_sc = info.get(run, (first["when"], "", None, None, None, None))
        m = re.search(r"pour_target ([AB])", note or "") or re.search(r"_([AB])$", run)
        bottle = m.group(1) if m else "A"
        scale = a_sc if bottle == "A" else b_sc
        out.append({"run": run, "when": when or first["when"], "bottle": bottle, "weight": a_rob if bottle == "A" else b_rob,
                    "method": method_of(bottle, when or first["when"]), "scaled": bool(scale),
                    "angle1": first["stop_deg"] if first["stop_deg"] is not None else first["end_deg"],
                    "poured1": first["est"], "n": len(rs)})
    return sorted(out, key=lambda r: r["when"])
