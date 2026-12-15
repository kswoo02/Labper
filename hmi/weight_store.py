"""'무게 추정' 화면의 계산. Qt 를 쓰지 않는다(시험하기 쉽게). 읽기 전용이다.
추정 식 자체는 backend/app/weight.py 에 있다.

pour_unit 은 병을 잡기 직전(빈손, 5단계)과 들어 올린 직후(7단계)에 멈춰서 힘을 잰다. 실행 기록에는 그 두 단계의 마지막 값이 남아 있으므로
  로봇이 본 무게(g) = |Z 힘(7단계) - Z 힘(5단계)| / 9.80665 * 1000
으로 다시 계산한다. 관절 토크(jt)도 같은 두 시점의 차이를 쓴다. 저울 무게는 pour.db 의 a_before_g (사람이 입력).
"""
import json
import math
import os
import sys
import time

sys.path.append(os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "backend", "app"))
import weight   # noqa: E402  추정 식은 수집기와 같은 것을 쓴다

sys.path.append(os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "docs"))
import lift_weights_csv   # noqa: E402  들기 기록을 모으는 코드 (CSV 와 같은 것)

G = 9.80665
RUNS_DIR = os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "backend", "data", "runs")
EMPTY_MAX_G = 120.0          # 이 이하의 저울 무게는 '빈 병'으로 본다 (빈 병 80 g)
WEIGHT_STATUS = os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "backend", "data", "weight_status.json")   # 수집기가 씀(backend/app/weight.py)


def load_lifts(collect=lift_weights_csv.collect):
    """이 PC 의 모든 들기 기록 (실행 기록 파일 + pour.db). Z 값이 있는 것만. 저울 값이 없으면 scale_g = None."""
    out = []
    for r in collect():
        last = r["program"] == "pour_unit" and r.get("last_z") is not None    # 토크 식은 마지막 값에 맞춘 것
        z, jt = (r["last_z"], r["last_djt"]) if last else (r["z"], r["djt"])
        if z is None:
            continue
        out.append({"scale_g": float(r["scale"]) if r["scale"] else None, "z": z, "jt": jt, "started_at": r["when"],
                    "bottle": r["bottle"] or "A", "same": bool(r["same"]), "below": r["below"], "note": r["note"],
                    "program": r["program"], "run": r["run"]})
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
    """items(시각 순): [{"scale_g"|None,"z","jt"|None,"started_at"(, "bottle","same","below","note","program")}] -> 화면에 줄 값.
    수집기가 지금 쓰는 추정 식을 그대로 돌린다. used = 오차에 넣는 줄 (저울 값이 있고, 빈 병이 아니고, 의심 표시가 없음).
    fit = 식을 맞출 때 쓴 날짜의 실행."""
    rows = []
    for it in items:
        scale = it["scale_g"]
        r = None if scale is not None and scale <= EMPTY_MAX_G else weight.estimate(
            it["z"], it.get("bottle", "A"), it.get("jt") if it.get("program", "pour_unit") == "pour_unit" or it.get("same") else None,   # z+jt 식은 pour_unit 에만, J2+J3 식은 같은 자세 A 에
            it.get("same", False), it.get("below", False))
        rows.append(dict(it, est=r and r["weight_g"], z_only=r and r["weight_z_g"], method=r and r["method"],
                         used=bool(r and scale is not None and not it.get("note")),
                         fit=it["started_at"][:10] < weight.FIT_UNTIL))
    used = [r for r in rows if r["used"]]
    groups = []
    for w in sorted({r["scale_g"] for r in rows if r["scale_g"] is not None and not r.get("note")}):
        g = [r for r in used if r["scale_g"] == w]
        n = len(g)
        mean = sum(r["est"] for r in g) / n if n else None
        groups.append({"scale_g": w, "n": n, "mean": mean,
                       "sd": math.sqrt(sum((r["est"] - mean) ** 2 for r in g) / n) if n else None,
                       "gap": mean - w if n else None, "gap_z": sum(r["z_only"] for r in g) / n - w if n else None})
    new = _stats([r for r in used if not r["fit"]])
    kinds = []
    for name, pick in (("A 예전 동작", lambda r: r.get("bottle", "A") == "A" and not r.get("same")),
                       ("A 드는 자세 빈손", lambda r: r.get("bottle", "A") == "A" and r.get("same")),
                       ("B 병", lambda r: r.get("bottle") == "B")):
        st = _stats([r for r in used if pick(r)])
        if st:
            kinds.append(f"{name}: {st['n']}건, 치우침 {st['bias']:+.0f} g, 오차(RMS) ±{st['rms']:.0f} g")
    return {"rows": rows, "all": _stats(used), "new": new, "groups": groups,
            "joint_corr": joint_corrs([x for x in items if x.get("program", "pour_unit") == "pour_unit" and x["scale_g"] is not None]),
            "warnings": kinds + warnings(used, new)}


def how(r):
    """추정에 쓴 방법을 사람이 읽는 말로."""
    m, b = r.get("method"), r.get("bottle", "A")
    if m == "j23":
        return "J2+J3 관절 토크 식 (같은 자세 빈손)"
    if m == "z+jt":
        return "Z 힘 + 관절 토크 식"
    if m == "same_pose":
        return "Z 힘 그대로 (같은 자세 빈손)" if r.get("below") or b in ("B", "통") else "Z 보정식 (같은 자세 빈손)"
    return "Z 보정식 (Z−174)÷1.126"


def by_bottle(rows):
    """compare()["rows"] -> {"A": {...}, "B": {...}}. 병마다 전체 오차와, 추정 방법별 {how, n, bias, rms}. 저울 값이 있는 줄(used)만."""
    out = {}
    for b in ("A", "B"):
        mine = [r for r in rows if r["used"] and r.get("bottle", "A") == b]
        groups = []
        for h in sorted({how(r) for r in mine}):
            st = _stats([r for r in mine if how(r) == h])
            groups.append({"how": h, "n": st["n"], "bias": st["bias"], "rms": st["rms"]})
        out[b] = {"rows": mine, "all": _stats(mine), "groups": groups}
    return out


def warnings(used, new):
    if not used:
        return ["저울 값이 있는 실행이 없습니다 (pour.db 와 실행 기록 파일을 확인하세요)"]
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
    if d["bottle"] == "통":                        # 섞는 통(결과): 빈 통 무게를 몰라 액체 무게는 안 냄
        text = f"결과 통 약 {d['weight_g']} g (통 포함) {at}"
    if not d.get("in_range", True):
        text += " · 확인한 범위 밖"
    if not d.get("verified_position", True):
        text += " · 이 자리는 확인 안 됨"
    return text
