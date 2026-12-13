"""병 무게 추정: 붓기 프로그램 pour_unit 이 (수집기는 pour_unit 실행만 추정함) 병을 잡기 직전(빈손)과 들어 올린 뒤에 멈춰 잰 Z 힘의 차이로 무게를 낸다.

식은 2026-12-12~13 실험 74건(250~500 g, A 자리)으로 맞춘 것이다: 저울 무게(병 포함) = (로봇 Z(g) - 174) / 1.126.
수집기가 1초에 한 번쯤 읽는 힘 값을 쓰므로 오차는 약 ±15 g (로봇 PC 가 직접 잰 값보다 조금 크다). 다른 병·자리·자세에는 맞지 않을 수 있다.
수집기가 결과를 파일로 남기고, 웹 서버(server.py)와 HMI 가 읽는다."""
import json
import os
import re
import time

SLOPE, OFFSET = 1.126, 174.0
EMPTY_BOTTLE_G = 80.0              # 빈 병 무게 (저울, 사용자 확인)
RANGE_G = (250.0, 500.0)           # 확인한 범위 (병 포함)
ERROR_G = 15
MAX_AGE_S = 12 * 3600
HERE = os.path.dirname(os.path.abspath(__file__))
STATUS_PATH = os.environ.get("LABPER_WEIGHT_STATUS") or os.path.abspath(os.path.join(HERE, "..", "data", "weight_status.json"))
ZERO_TEXT, LIFT_TEXT = "빈손 힘 재기", "무게 재기"
_BOTTLE = re.compile(r"([AB]) 자리")


class WeightEstimator:
    """녹화 중인 실행의 (단계 이름, 힘) 을 받아, 무게 재기 단계가 끝나면 결과를 돌려준다. ROS·파일을 모른다."""

    def __init__(self):
        self.reset()

    def reset(self):
        self.zero = self.loaded = None
        self.bottle = ""

    def feed(self, phase, force=None):
        """단계 이름과 (새로 읽었으면) 힘 6개. 결과가 나오면 dict, 아니면 None."""
        phase = phase or ""
        if ZERO_TEXT in phase:
            m = _BOTTLE.search(phase)
            if self.loaded is not None:                     # 앞 병이 아직 정리 안 됐으면 버림
                self.reset()
            self.bottle = m.group(1) if m else self.bottle
            if force:
                self.zero = force[2]
            return None
        if LIFT_TEXT in phase:
            if force:
                self.loaded = force[2]
            return None
        return self.finish()

    def finish(self):
        """무게 재기 단계가 지나갔으면 결과를 내고 비운다."""
        if self.zero is None or self.loaded is None:
            return None
        z = abs(self.loaded - self.zero) / 9.80665 * 1000.0
        bottle = self.bottle
        self.reset()
        return estimate(z, bottle)


def estimate(z_g, bottle="A"):
    """로봇 Z(g) -> 결과 dict. 말이 안 되는 값(병이 없거나 힘 값 이상)이면 None."""
    w = (z_g - OFFSET) / SLOPE
    if not 0 < w < 1500:
        return None
    return {"z_g": round(z_g, 1), "weight_g": round(w), "liquid_g": max(0, round(w - EMPTY_BOTTLE_G)), "bottle": bottle or "A",
            "error_g": ERROR_G, "in_range": RANGE_G[0] - ERROR_G <= w <= RANGE_G[1] + ERROR_G, "verified_position": (bottle or "A") == "A"}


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
