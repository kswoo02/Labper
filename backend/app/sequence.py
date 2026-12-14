"""웹 '혼합 시작' 의 단계와 붓는 양. 로봇/웹과 무관한 순수 로직이라 단독으로 테스트할 수 있다.

full_process 한 번에 통 확인 -> 뚜껑 열기 -> 붓기(A·B 목표량) -> 뚜껑 닫기 -> 흔들어 섞기 가 다 들어 있다
(12-14: 붓기만/섞기 고르기 없음). 세부 동작은 그 프로그램이 안다.
"""
PARTS = ("open", "pour", "lid", "shake")          # full_process 의 part= 이름 (실행 노드에 보내는 것)
STEPS = (("check", "통 확인"), ("open", "뚜껑 열기"), ("pour", "붓기 (A·B)"),
         ("lid", "뚜껑 닫기"), ("shake", "흔들어서 섞기"))
GOAL_MIN, GOAL_MAX = 10, 320                       # full_process 가 받는 병마다 붓는 양 (g)
DEFAULT_GOALS = {"a": 120, "b": 120}


def build_steps():
    """화면 단계. action 은 full_process 의 part= 이름, 통 확인은 'check' (따로 부르는 부분이 아님)."""
    return [{"id": n, "action": key, "label": label} for n, (key, label) in enumerate(STEPS, start=1)]


def check_goals(goals):
    """{"a": g, "b": g} -> 숫자로 바꾼 것. 범위 밖이거나 숫자가 아니면 ValueError."""
    out = {}
    for k in ("a", "b"):
        g = float(goals[k])
        if not GOAL_MIN <= g <= GOAL_MAX:
            raise ValueError(f"{k.upper()} 병은 {GOAL_MIN}~{GOAL_MAX} g 로 정하세요")
        out[k] = round(g, 1)
    return out
