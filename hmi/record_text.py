"""/labper/record 신호(JSON 문자열)에서 HMI 로그에 남길 한 줄을 만든다 (붓기 무게). ROS·Qt 를 모른다(시험하기 쉽게).

기록 이름은 확장자 없이 온다 (예: "cup_pour6"). 아직 옛 코드를 쓰는 로봇 PC 가 "cup_pour6.csv" 로 보내도 받도록 .csv 는 있어도 된다. '로봇 누적(g)' 은 지금 컵만의 값이라,
받는 병에 들어간 총량은 앞 컵이 부은 양을 더해 구한다 (backend/app/weight.py 의 CupEstimator 와 같은 계산).
"""
import json
import re

POUR_RE = re.compile(r"^cup_pour\d*(\.csv)?$")          # cup_pour, cup_pour6.csv ... (cup_steps·cup_force 는 아님)
EMPTY_BOTTLE_G = 80.0                                    # 빈 병 (labper/cup_pour.py EMPTY_G 와 같음)


def _num(v):
    try:
        return float(v)
    except (TypeError, ValueError):
        return None


class PourLog:
    """붓기 기록 줄을 차례로 받아 로그 한 줄로 바꾼다. 앞 컵 양을 기억하므로 한 줄씩 순서대로 넣는다."""

    def __init__(self):
        self.run, self.n, self.before, self.cup = None, None, 0.0, 0.0

    def line(self, text):
        """-> ('INFO', '무게: 붓기 1단계 · 이번 컵 59 g · 받는 병 약 267 g (로봇 추정)') 또는 None"""
        try:
            m = json.loads(text)
            if m.get("kind") not in ("row", "csv") or not POUR_RE.match(m.get("name") or ""):
                return None
            row = m["row"]
        except (ValueError, AttributeError, KeyError, TypeError):
            return None
        robot, scale = _num(row.get("로봇 누적(g)")), _num(row.get("저울 총(g)"))
        n = _num(row.get("단계"))
        n = None if n is None else int(n)
        run = row.get("실행ID")
        if run != self.run:
            self.run, self.before, self.cup = run, 0.0, 0.0
        elif n is not None and self.n is not None and n <= self.n:      # 단계 번호가 처음으로 돌아오면 다음 컵
            self.before += self.cup
            self.cup = 0.0
        self.n = n
        if scale is not None:
            self.cup, how = max(0.0, scale - EMPTY_BOTTLE_G), "저울"
        elif robot is not None:
            self.cup, how = max(self.cup, robot), "로봇 추정"
        else:
            return None
        parts = [f"붓기 {n}단계" if n is not None else "붓기"]
        goal = _num(row.get("목표(g)"))
        if goal is not None:
            parts.append(f"목표 {goal:g} g")
        parts.append(f"이번 컵 {self.cup:.0f} g")
        parts.append(f"받는 병 약 {EMPTY_BOTTLE_G + self.before + self.cup:.0f} g ({how})")
        return "INFO", "무게: " + " · ".join(parts)
