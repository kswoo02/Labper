"""웹 '혼합 시작' 의 단계. 로봇/웹과 무관한 순수 로직이라 단독으로 테스트할 수 있다.

단계는 로봇 노트북에서 도는 full_process2 의 네 부분 그대로다 (세부 동작은 그 프로그램이 안다).
"""
MODES = {"pour": "그냥 붓기", "shake": "흔들어서 섞기"}
PARTS = (("open", "뚜껑 열기"), ("pour", "붓기 (A·B)"), ("lid", "뚜껑 닫기"), ("shake", "흔들어서 섞기"))


def build_steps(mode):
    """mode: 'pour'(섞기 없음) | 'shake'. 각 단계의 action 은 full_process2 의 part= 이름."""
    if mode not in MODES:
        raise ValueError(f"알 수 없는 섞는 방식: {mode}")
    parts = [p for p in PARTS if p[0] != "shake" or mode == "shake"]
    return [{"id": n, "group": label, "action": key, "label": label} for n, (key, label) in enumerate(parts, start=1)]
