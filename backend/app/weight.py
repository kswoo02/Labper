"""병 무게 추정: 붓기 프로그램 pour_unit 이 (수집기는 pour_unit 실행만 추정함) 병을 잡기 직전(빈손)과 들어 올린 뒤에 멈춰 잰 Z 힘·관절 토크의 차이로 무게를 낸다.

A 자리(2026-12-12~13 72건, 250~600 g): 저울 무게(병 포함) = 0.2278*Z(g) - 318.8*dJ4 - 138.6*dJ5 - 71.5*dJ6 + 213.7 (dJ = 관절 토크 차이 Nm).
  시간대를 통째로 빼고 맞힌 오차(RMS)는 약 8 g 이었다 (Z 힘만 쓰면 약 14 g). 이 계수는 이 자리의 잡는 자세에서만 맞으므로, 자세를 바꾸면 다시 맞춰야 한다.
B 자리이거나 토크를 못 읽었으면 Z 힘만 쓰는 예전 식: (로봇 Z(g) - 174) / 1.126, 오차 약 ±15 g.
수집기가 결과를 파일로 남기고, 웹 서버(server.py)와 HMI 가 읽는다."""
import json
import os
import re
import time

SLOPE, OFFSET = 1.126, 174.0
TORQUE_Z, TORQUE_J456, TORQUE_OFFSET = 0.2278, (-318.83, -138.56, -71.48), 213.71   # A 자리 전용
TORQUE_ERROR_G = 10
EMPTY_BOTTLE_G = 80.0              # 빈 병 무게 (저울, 사용자 확인)
RANGE_G = (250.0, 500.0)           # 확인한 범위 (병 포함)
ERROR_G = 15
MAX_AGE_S = 12 * 3600
HERE = os.path.dirname(os.path.abspath(__file__))
STATUS_PATH = os.environ.get("LABPER_WEIGHT_STATUS") or os.path.abspath(os.path.join(HERE, "..", "data", "weight_status.json"))
HISTORY_PATH = os.environ.get("LABPER_WEIGHT_HISTORY") or os.path.abspath(os.path.join(HERE, "..", "data", "weight_history.jsonl"))
FIT_UNTIL = "2026-12-14"           # 이 날짜 전의 실행은 위 식을 맞출 때 쓴 데이터라 오차가 실제보다 좋게 나온다
ZERO_TEXT, LIFT_TEXT = "빈손 힘 재기", "무게 재기"
_BOTTLE = re.compile(r"([AB]) 자리")


class WeightEstimator:
    """녹화 중인 실행의 (단계 이름, 힘) 을 받아, 무게 재기 단계가 끝나면 결과를 돌려준다. ROS·파일을 모른다."""

    def __init__(self):
        self.reset()

    def reset(self):
        self.zero = self.loaded = None
        self.zero_jt = self.loaded_jt = None
        self.bottle = ""

    def feed(self, phase, force=None, jt=None):
        """단계 이름과 (새로 읽었으면) 힘 6개·관절 토크 6개. 결과가 나오면 dict, 아니면 None."""
        phase = phase or ""
        if ZERO_TEXT in phase:
            m = _BOTTLE.search(phase)
            if self.loaded is not None:                     # 앞 병이 아직 정리 안 됐으면 버림
                self.reset()
            self.bottle = m.group(1) if m else self.bottle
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
        self.reset()
        return estimate(z, bottle, djt)


def estimate(z_g, bottle="A", djt=None):
    """로봇 Z(g), 관절 토크 차이 6개(있으면) -> 결과 dict. 말이 안 되는 값(병이 없거나 힘 값 이상)이면 None."""
    bottle = bottle or "A"
    w_z = (z_g - OFFSET) / SLOPE
    if not 0 < w_z < 1500:
        return None
    w, method, error = w_z, "z", ERROR_G
    if djt and bottle == "A":
        w = TORQUE_Z * z_g + sum(k * d for k, d in zip(TORQUE_J456, djt[3:6])) + TORQUE_OFFSET
        method, error = "z+jt", TORQUE_ERROR_G
        if not 0 < w < 1500:
            w, method, error = w_z, "z", ERROR_G
    return {"z_g": round(z_g, 1), "weight_g": round(w), "weight_z_g": round(w_z), "method": method,
            "liquid_g": max(0, round(w - EMPTY_BOTTLE_G)), "bottle": bottle, "error_g": error,
            "djt": [round(float(v), 3) for v in djt] if djt else None,
            "in_range": RANGE_G[0] - error <= w <= RANGE_G[1] + error, "verified_position": bottle == "A"}


def write_weight(result, path=None, now=None):
    path = path or STATUS_PATH
    data = dict(result, at=time.time() if now is None else now)
    tmp = path + ".tmp"
    try:
        os.makedirs(os.path.dirname(path), exist_ok=True)
        with open(tmp, "w", encoding="utf-8") as f:
            json.dump(data, f, ensure_ascii=False)
        os.replace(tmp, path)
    except OSError:
        pass


def append_history(result, path=None, now=None):
    """추정할 때마다 한 줄씩 남긴다 (저울 값과 나중에 비교하고 식을 다시 맞출 수 있게)."""
    try:
        path = path or HISTORY_PATH
        os.makedirs(os.path.dirname(path), exist_ok=True)
        with open(path, "a", encoding="utf-8") as f:
            f.write(json.dumps(dict(result, at=time.time() if now is None else now), ensure_ascii=False) + "\n")
    except OSError:
        pass


def read_weight(path=None, now=None):
    """마지막 측정 결과(at 포함). 없거나 12시간보다 오래됐으면 None."""
    path = path or STATUS_PATH
    now = time.time() if now is None else now
    try:
        with open(path, encoding="utf-8") as f:
            d = json.load(f)
        return d if now - float(d["at"]) <= MAX_AGE_S else None
    except (OSError, ValueError, KeyError, TypeError):
        return None
