"""pour_target 기록 정리 (읽기만): 실행별 요약 + 단계별 J5·Fz·저울 표를 마크다운으로 만든다.
쓰는 법: python3 docs/pour_target_report.py [날짜 예: 20261214] [출력 파일]
읽는 것: install/.../logs/pour_target_runs.csv, pour_target_steps2.csv, src/rokey/logs/screen_*.log (들 때 무게)"""
import csv
import datetime
import glob
import os
import re
import sys

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
LOGS = os.path.join(ROOT, "ws_dsr/install/rokey/lib/python3.12/site-packages/logs")
SCREENS = os.path.join(ROOT, "ws_dsr/src/rokey/logs")
EMPTY = 80.0


def rows(name):
    p = os.path.join(LOGS, name)
    return list(csv.DictReader(open(p, encoding="utf-8-sig"))) if os.path.exists(p) else []


def num(v):
    try:
        return float(v)
    except (TypeError, ValueError):
        return None


def f0(v, sign=False):
    return "-" if v is None else (f"{v:+.0f}" if sign else f"{v:.0f}")


def screen_info(run_id):
    """run_id 시각 직전 60 초 안에 생긴 screen 로그에서 들 때 무게, J5, 설정 줄"""
    t = datetime.datetime.strptime(run_id[:15], "%Y%m%d_%H%M%S")
    best = None
    for p in glob.glob(os.path.join(SCREENS, "screen_*.log")):
        m = re.search(r"screen_(\d{8}_\d{6})\.log", p)
        if not m:
            continue
        ts = datetime.datetime.strptime(m.group(1), "%Y%m%d_%H%M%S")
        if 0 <= (t - ts).total_seconds() <= 60 and (best is None or ts > best[0]):
            best = (ts, p)
    out = {"lift": None, "lift_raw": None, "lift_j5": None, "args": "", "screen": None}
    if not best:
        return out
    out["screen"] = os.path.basename(best[1])
    txt = open(best[1], encoding="utf-8", errors="replace").read()
    m = re.search(r"로봇이 잰 A 병 무게: 약 (-?\d+) g(?: \(XYZ\), (-?\d+) g \(Z만\))?", txt)
    out["lift"] = out["lift_raw"] = None
    if m:
        # 12-14 14:45 전에는 화면에 보정 전 값이 나옴 (Z만 또는 같은 자세 Z) -> 보정식 (Z-174)/1.126 으로 바꿔 보여 줌
        raw = num(m.group(2)) if m.group(2) else num(m.group(1))
        if m.group(2) or best[0] < datetime.datetime(2026, 12, 14, 14, 45):
            out["lift_raw"], out["lift"] = raw, (raw - 174.0) / 1.126
        else:
            out["lift"] = num(m.group(1))
    m = re.search(r"관절 토크 변화 \(든 뒤 - 빈손, mNm\):.*?J5 ([+-]\d+)", txt)
    out["lift_j5"] = num(m.group(1)) if m else None
    m = re.search(r"멈추면 ([\d.]+) 초 기다린 뒤 ([\d.]+) 초 재기", txt)
    out["args"] = f"{m.group(1)}/{m.group(2)} s" if m else ""
    return out


def main():
    day = sys.argv[1] if len(sys.argv) > 1 else datetime.date.today().strftime("%Y%m%d")
    dst = sys.argv[2] if len(sys.argv) > 2 else os.path.join(ROOT, "docs", f"{day[:4]}-{day[4:6]}-{day[6:]}-pour-target-swing.md")
    steps = {}
    for r in rows("pour_target_steps2.csv"):
        if r["실행ID"].startswith(day):
            steps.setdefault(r["실행ID"], []).append(r)
    runs = [r for r in rows("pour_target_runs.csv") if r["실행ID"] in steps]
    L = [f"# pour_target swing 기록 정리 ({day[:4]}-{day[4:6]}-{day[6:]})", "",
         "만든 방법: `python3 docs/pour_target_report.py " + day + "` (기록 파일만 읽음). "
         f"저울 값은 받는 병(빈 병 {EMPTY:g} g 포함), 자갈 = 저울 - {EMPTY:g}. 차이 = 로봇 추정 - 저울 자갈.", "",
         "## 실행별 요약", "",
         "| 실행 | 병 | 들 때 로봇 무게 (차이) | 들 때 J5 mNm/g | 0° 재기 | 붓기 횟수 | 끝 이유 | 마지막 J5 추정 | 저울 총 (목표) | 목표와 차이 | J5 단계 오차 rms / 최대 |",
         "|---|---|---|---|---|---|---|---|---|---|---|"]
    detail = []
    for r in runs:
        rid, st = r["실행ID"], steps[r["실행ID"]]
        info = screen_info(rid)
        bottle, target = num(r["병 무게(g)"]), num(r["목표(g)"])
        lift = info["lift"]
        lift_txt = "-" if lift is None else f"{lift:.0f} ({lift - bottle:+.0f})" if bottle else f"{lift:.0f}"
        if info["lift_raw"] is not None:
            lift_txt += f" ※화면 {info['lift_raw']:.0f}"
        jpg = "-" if not (info["lift_j5"] and bottle) else f"{abs(info['lift_j5']) / bottle:.2f}"
        final = num(r["받는 병(g)"])
        errs = []
        for s in st:
            sc = num(s["저울 부은 양(g)"])
            j = num(s["손목 추정(g)"])
            if sc is not None and j is not None and sc + EMPTY <= (target or 0) + 100:
                errs.append(j - sc)
        last_j = num(st[-1]["손목 추정(g)"]) if st else None
        odd = final is not None and (final > (target or 0) + 100 or final < EMPTY)
        if final is not None and last_j is not None and not odd:
            errs.append(last_j - (final - EMPTY))
        rms = (sum(e * e for e in errs) / len(errs)) ** 0.5 if errs else None
        mx = max(map(abs, errs)) if errs else None
        L.append(f"| {rid[9:15]} | {f0(bottle)} g | {lift_txt} | {jpg} | {info['args'] or '-'} | {len(st)} | {r['세운 이유'].replace('[swing] ', '')} "
                 f"| {f0(last_j)} g | {f0(final)}{' ⚠' if odd else ''} ({f0(target)}) | "
                 f"{'-' if final is None or odd else f0(final - target, True)} g | {f0(rms)} / {f0(mx)} g |")
        detail += ["", f"### {rid[9:11]}:{rid[11:13]}:{rid[13:15]} ({f0(bottle)} g 병)", "",
                   "| 단계 | 끝 각도 | 멈춘 각도 | J5 변화 mNm | J5 추정 | Fz 추정 | 저울 총 | 저울 자갈 | J5 차이 | Fz 차이 | 이번에 나온 양 |",
                   "|---|---|---|---|---|---|---|---|---|---|---|"]
        prev = 0.0
        for k, s in enumerate(st):
            sc_tot = num(s["받는 병 저울(g)"])
            if k == len(st) - 1 and sc_tot is None and final is not None:
                sc_tot = final                                   # 마지막 단계는 끝날 때 넣은 저울 값
            bad = sc_tot is not None and (sc_tot > (target or 0) + 100 or sc_tot < EMPTY)
            sc = None if (sc_tot is None or bad) else sc_tot - EMPTY
            j, fz = num(s["손목 추정(g)"]), num(s["Fz 빠진 양(g)"])
            got = None if sc is None else sc - prev
            if sc is not None:
                prev = sc
            detail.append(f"| {s['단계']} | {num(s['끝 각도(deg)']):.1f} | {num(s['멈춘 각도(deg)']):.1f} | {f0(num(s['J5 변화(mNm)']), True)} "
                          f"| {f0(j)} | {f0(fz)} | {f0(sc_tot)}{' ⚠ 잘못 친 값' if bad else ''} | {f0(sc)} "
                          f"| {'-' if sc is None or j is None else f0(j - sc, True)} | {'-' if sc is None or fz is None else f0(fz - sc, True)} "
                          f"| {f0(got)} |")
    L += ["", "⚠ = 잘못 친 것으로 보이는 저울 값 (계산에서 뺌). ※화면 = 그 회차 화면에 나온 보정 전 값 (12-14 14:45 전), 앞 숫자는 보정식 (Z-174)/1.126 으로 바꾼 값.", "", "## 실행별 단계"] + detail + [""]
    open(dst, "w", encoding="utf-8").write("\n".join(L))
    print(dst)


if __name__ == "__main__":
    main()
