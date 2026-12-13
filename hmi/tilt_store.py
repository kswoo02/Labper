"""기울기 힘 시험(tilt_probe) 값을 읽고 정리한다. Qt 를 쓰지 않는다.

수집기(backend/app/run_listener.py)가 녹화 줄에 싣는 "probe": [{rep, way(tilt/hold/back), t, tilt, j6, f[3], dz_g, bottle_g, mode, k}] 를 모은다.
dz_g 는 세운 자세(0도) 대비 Fz 변화(g). 병 내용물이 그대로여도 기울기에 따라 바뀌는 값이다."""
import glob
import json
import os

from runs_store import RESULTS

RUNS_DIR = os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "backend", "data", "runs")
NAME = "_tilt_probe"


def local_runs(runs_dir=None):
    """로컬 tilt_probe 녹화 [{"stem","path","result"}] 최근 것 먼저. 녹화 중인 파일(결과 없음)도 포함."""
    out = []
    for path in glob.glob(os.path.join(runs_dir or RUNS_DIR, f"*{NAME}*.jsonl")):
        stem = os.path.basename(path)[:-6]
        last = stem.rsplit("_", 1)[-1]
        out.append({"stem": stem, "path": path, "result": last if last in RESULTS else "진행 중/미완료"})
    return sorted(out, key=lambda r: r["stem"], reverse=True)


def read_probe(text):
    """jsonl 본문 -> probe 값 목록(읽은 순서). 깨진 줄(쓰는 중인 마지막 줄 등)과 모양이 다른 값은 건너뛴다."""
    out = []
    for line in text.splitlines():
        if '"probe"' not in line:
            continue
        try:
            items = json.loads(line)["probe"]
        except (ValueError, KeyError, TypeError):
            continue
        for p in items:
            try:
                f = [float(v) for v in p["f"]]
                if len(f) != 3:
                    continue
                out.append({"rep": int(p["rep"]), "way": p["way"], "t": float(p["t"]), "k": int(p["k"]), "tilt": float(p["tilt"]),
                            "j6": float(p["j6"]), "f": f, "dz_g": float(p["dz_g"]), "bottle_g": p.get("bottle_g"), "mode": p.get("mode", "")})
            except (KeyError, TypeError, ValueError):
                continue
    return out


def stats(samples):
    """반복마다 [{"rep","n","hold"(최대 기울기 유지 중 평균 g 또는 None),"hold_sd","min","max"}]."""
    out = []
    for rep in sorted({s["rep"] for s in samples}):
        mine = [s for s in samples if s["rep"] == rep]
        hold = [s["dz_g"] for s in mine if s["way"] == "hold"]
        mean = sum(hold) / len(hold) if hold else None
        sd = (sum((v - mean) ** 2 for v in hold) / len(hold)) ** 0.5 if hold else None
        out.append({"rep": rep, "n": len(mine), "hold": mean, "hold_sd": sd,
                    "min": min(s["dz_g"] for s in mine), "max": max(s["dz_g"] for s in mine)})
    return out


def hold_spread(rows):
    """반복끼리 유지 중 평균이 벌어진 정도(g). 반복이 2번 미만이면 None."""
    v = [r["hold"] for r in rows if r["hold"] is not None]
    return max(v) - min(v) if len(v) >= 2 else None


def split_gaps(samples):
    """한 반복의 값을, 읽지 못한 구간(평소 간격의 3배 넘게 빔)에서 끊어 조각들로. 그래프가 재지 않은 구간을 선으로 잇지 않게."""
    if not samples:
        return []
    gaps = sorted(b["t"] - a["t"] for a, b in zip(samples, samples[1:]))
    usual = gaps[len(gaps) // 2] if gaps else 0.0
    parts = [[samples[0]]]
    for a, b in zip(samples, samples[1:]):
        if usual > 0 and b["t"] - a["t"] > 3 * usual:
            parts.append([])
        parts[-1].append(b)
    return parts
