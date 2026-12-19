"""병 무게 추정: 붓기 프로그램 pour_unit 이 (수집기는 pour_unit 실행만 추정함) 병을 잡기 직전(빈손)과 들어 올린 뒤에 멈춰 잰 Z 힘·관절 토크의 차이로 무게를 낸다.

A 자리(2026-12-12~13 72건, 250~600 g): 저울 무게(병 포함) = 0.2278*Z(g) - 318.8*dJ4 - 138.6*dJ5 - 71.5*dJ6 + 213.7 (dJ = 관절 토크 차이 Nm).
  시간대를 통째로 빼고 맞힌 오차(RMS)는 약 8 g 이었다 (Z 힘만 쓰면 약 14 g). 이 계수는 이 자리의 잡는 자세에서만 맞으므로, 자세를 바꾸면 다시 맞춰야 한다.
A 도 빈손을 아래에서 올라와 잰 실행(2026-12-15 부터, 단계 이름에 "아래에서 올라와")은 Z 그대로 (저울 확인 전).
B 자리이거나 토크를 못 읽었으면 Z 힘만 쓰는 예전 식: (로봇 Z(g) - 174) / 1.126, 오차 약 ±15 g.
수집기가 결과를 weight_history.jsonl 에 남긴다. 컵 붓기의 받는 병 무게 추정은 웹 서버(signals.py)가 신호에서 바로 얻는다."""
import json
import os
import re
import time

SLOPE, OFFSET = 1.126, 174.0
TORQUE_Z, TORQUE_J456, TORQUE_OFFSET = 0.2278, (-318.83, -138.56, -71.48), 213.71   # A 자리 전용
TORQUE_ERROR_G = 10
TQ_MNM_PER_G, J23_ERROR_G = 13.39, 10   # A 를 병 드는 자세 빈손과 비교해 잴 때: 무게(g) = -(J2+J3 관절 토크 변화 mNm) / 13.39 (labper/pour_move.py 와 같음, 12-15 12:18~, 저울 19건 오차 약 8 g)
EMPTY_BOTTLE_G = 80.0              # 빈 병 무게 (저울, 사용자 확인)
RANGE_G = (250.0, 500.0)           # 확인한 범위 (병 포함)
ERROR_G = 15
HERE = os.path.dirname(os.path.abspath(__file__))
HISTORY_PATH = os.environ.get("LABPER_WEIGHT_HISTORY") or os.path.abspath(os.path.join(HERE, "..", "data", "weight_history.jsonl"))
FIT_UNTIL = "2026-12-14"           # 이 날짜 전의 실행은 위 식을 맞출 때 쓴 데이터라 오차가 실제보다 좋게 나온다
ZERO_TEXT, LIFT_TEXT = "빈손 힘 재기", "무게 재기"
SAME_POSE_TEXT = "들 자세"            # 빈손을 드는 자세에서 잼 (pour_move lift_zero, shake_move 의 통)
FROM_BELOW_TEXT = "아래에서 올라와"   # 빈손을 병 든 뒤와 같은 방향(아래에서)으로 와서 잼 (pour_move 의 A, 12-15)
_BOTTLE = re.compile(r"([AB]) 자리|(통) 위")   # 통 = 섞는 통(결과)


class WeightEstimator:
    """녹화 중인 실행의 (단계 이름, 힘) 을 받아, 무게 재기 단계가 끝나면 결과를 돌려준다. ROS·파일을 모른다."""

    def __init__(self):
        self.reset()

    def reset(self):
        self.zero = self.loaded = None
        self.zero_jt = self.loaded_jt = None
        self.bottle = ""
        self.same_pose = self.from_below = False

    def feed(self, phase, force=None, jt=None):
        """단계 이름과 (새로 읽었으면) 힘 6개·관절 토크 6개. 결과가 나오면 dict, 아니면 None."""
        phase = phase or ""
        if ZERO_TEXT in phase:
            m = _BOTTLE.search(phase)
            if self.loaded is not None:                     # 앞 병이 아직 정리 안 됐으면 버림
                self.reset()
            self.bottle = (m.group(1) or m.group(2)) if m else self.bottle
            self.same_pose = SAME_POSE_TEXT in phase
            self.from_below = FROM_BELOW_TEXT in phase
            if force:
                self.zero = force[2]
            if jt:
                self.zero_jt = list(jt)
            return None
        if LIFT_TEXT in phase:
            if force:
                self.loaded = force[2]
            if jt:
                self.loaded_jt = list(jt)
            return None
        return self.finish()

    def finish(self):
        """무게 재기 단계가 지나갔으면 결과를 내고 비운다."""
        if self.zero is None or self.loaded is None:
            return None
        z = abs(self.loaded - self.zero) / 9.80665 * 1000.0
        bottle, djt = self.bottle, None
        if self.zero_jt and self.loaded_jt:
            djt = [b - a for a, b in zip(self.zero_jt, self.loaded_jt)]
        same_pose, from_below = self.same_pose, self.from_below
        self.reset()
        return estimate(z, bottle, djt, same_pose, from_below)


def estimate(z_g, bottle="A", djt=None, same_pose=False, from_below=False):
    """로봇 Z(g), 관절 토크 차이 6개(있으면) -> 결과 dict. 말이 안 되는 값(병이 없거나 힘 값 이상)이면 None."""
    bottle = bottle or "A"
    # 같은 자세 빈손이면 labper/pour_move.py 의 식과 같게: B 는 Z 그대로, A 는 아래에서 올라와 잰 것만 Z 그대로 (예전 기록은 보정식). 통은 B 처럼 Z 그대로 (저울로 확인 안 됨) (토크 식은 다른 동작에 맞춘 것이라 안 씀)
    w_z = z_g if same_pose and (from_below or bottle in ("B", "통")) else (z_g - OFFSET) / SLOPE
    if not 0 < w_z < 1500:
        return None
    w, method, error = w_z, "same_pose" if same_pose else "z", ERROR_G
    if djt and bottle == "A" and same_pose:                 # pour_move 의 A: J2+J3 관절 토크 (Z 힘은 손목 토크 이력 때문에 약 +200 g)
        w_t = -1000.0 * (djt[1] + djt[2]) / TQ_MNM_PER_G
        if 0 < w_t < 1500:
            w, method, error = w_t, "j23", J23_ERROR_G
    if djt and bottle == "A" and not same_pose:
        w = TORQUE_Z * z_g + sum(k * d for k, d in zip(TORQUE_J456, djt[3:6])) + TORQUE_OFFSET
        method, error = "z+jt", TORQUE_ERROR_G
        if not 0 < w < 1500:
            w, method, error = w_z, "z", ERROR_G
    return {"z_g": round(z_g, 1), "weight_g": round(w), "weight_z_g": round(w_z), "method": method,
            "liquid_g": max(0, round(w - EMPTY_BOTTLE_G)), "bottle": bottle, "error_g": error,
            "djt": [round(float(v), 3) for v in djt] if djt else None,
            "in_range": RANGE_G[0] - error <= w <= RANGE_G[1] + error, "verified_position": bottle == "A"}


def append_history(result, path=None, now=None):
    """추정할 때마다 한 줄씩 남긴다 (저울 값과 나중에 비교하고 식을 다시 맞출 수 있게)."""
    try:
        path = path or HISTORY_PATH
        os.makedirs(os.path.dirname(path), exist_ok=True)
        with open(path, "a", encoding="utf-8") as f:
            f.write(json.dumps(dict(result, at=time.time() if now is None else now), ensure_ascii=False) + "\n")
    except OSError:
        pass


class CupEstimator:
    """컵 붓기 기록 줄을 차례로 받아 받는 병 무게(병 포함)를 낸다. 로봇 프로그램(cup_pour.py)이 화면에 내는 값과 같게:
    받는 병 80 g + 앞 컵들이 이미 부은 자갈 + 지금 컵의 누적. '로봇 누적(g)' 은 지금 컵만의 값이라 앞 컵 것을 더해 준다.
    한 실행 안에서 단계 번호가 이전 줄보다 커지지 않으면 다음 컵으로 본다. 저울 값이 없어도 된다."""

    def __init__(self):
        self.run, self.n, self.before, self.cup = None, None, 0.0, 0.0     # 실행ID, 마지막 단계, 앞 컵들이 부은 양, 지금 컵 누적

    def feed(self, row):
        """줄 하나 -> {run, n, weight_g, poured_g}. 로봇 누적 칸이 없으면 None (상태는 안 바꿈)"""
        try:
            robot = float(row["로봇 누적(g)"])
        except (KeyError, TypeError, ValueError):
            return None
        try:
            n = int(float(row.get("단계")))
        except (TypeError, ValueError):
            n = None
        run = row.get("실행ID")
        if run != self.run:
            self.run, self.before, self.cup = run, 0.0, 0.0
        elif n is not None and self.n is not None and n <= self.n:        # 단계 번호가 처음으로 돌아오면 다음 컵
            self.before += self.cup
            self.cup = 0.0
        self.n = n
        try:
            scale = float(row["저울 총(g)"])                              # 저울 값이 있으면 그걸 따른다 (저울 총 = 병 + 이 컵 자갈)
            self.cup = max(0.0, scale - EMPTY_BOTTLE_G)
        except (KeyError, TypeError, ValueError):
            self.cup = max(self.cup, robot)
        poured = self.before + self.cup
        return {"run": run, "n": n, "weight_g": round(EMPTY_BOTTLE_G + poured), "poured_g": round(poured)}


_CUP_ESTIMATOR = CupEstimator()


def cup_estimate_from_row(row):
    """컵 붓기 기록 한 줄 -> 받는 병 무게 추정 {run, n, weight_g, poured_g} (앞 컵이 부은 양 포함). 로봇 누적 칸이 없으면 None"""
    return _CUP_ESTIMATOR.feed(row)


def cup_estimate_from_record(rec):
    """/labper/record 기록 하나 -> 받는 병 무게 추정, 컵 붓기 기록이 아니거나 칸이 없으면 None. 저울 값은 없어도 된다"""
    if rec.get("kind") not in ("row", "csv"):               # "csv" 는 옛 이름 (아직 옛 코드인 로봇 PC 대비)
        return None
    row, name = rec.get("row") or {}, str(rec.get("name", ""))
    if name == "cup_bottle":                                # 로봇이 계산해서 보낸 받는 병 무게: 그대로 쓴다
        try:
            return {"run": row.get("실행ID"), "n": int(float(row["단계"])), "weight_g": round(float(row["받는 병(g)"])), "poured_g": round(float(row["부은 양(g)"]))}
        except (KeyError, TypeError, ValueError):
            return None
    return cup_estimate_from_row(row) if name.startswith("cup_pour") else None      # 옛 로봇 PC 대비: 줄에서 직접 계산 (새 로봇 PC 에서는 위 값이 뒤에 와서 덮어씀)
