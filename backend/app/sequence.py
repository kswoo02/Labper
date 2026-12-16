"""웹 '혼합 시작' 의 단계와 붓는 양. 로봇/웹과 무관한 순수 로직이라 단독으로 테스트할 수 있다.

full_test 한 번에 통 확인 -> 뚜껑 열기 -> 컵 붓기(A·B·C 중 고른 두 컵, 목표량) -> 뚜껑 닫기 -> 흔들어 섞기 -> 바닥 닦기 가 다 들어 있다 (12-16: 병 full_process -> 컵 full_test)
(12-14: 붓기만/섞기 고르기 없음). 세부 동작은 그 프로그램이 안다.
"""
PARTS = ("open", "pour", "lid", "shake", "wipe")  # full_test 의 part= 이름 (실행 노드에 보내는 것)
STEPS = (("check", "통 확인"), ("open", "뚜껑 열기"), ("pour", "컵 붓기"),
         ("lid", "뚜껑 닫기"), ("shake", "흔들어서 섞기"), ("wipe", "바닥 닦기"))
GOAL_MIN, GOAL_MAX = 10, 150                       # full_test 가 받는 컵마다 쏟는 양 (g)
SITES = ("a", "b", "c")                            # 컵 자리. 이 중 두 개를 골라 부음
DEFAULT_PICKED = ["a", "b"]
DEFAULT_GOALS = {"a": 50, "b": 50, "c": 50}
CUP_G, CUP_MAX = 18, 318                           # 빈 컵 무게, 자갈 담은 컵 최대 무게 (g, 컵 포함)
DEFAULT_CUPS = {"a": 198, "b": 198, "c": 198}               # 자갈 담은 컵 무게 (컵 포함)


def part_of(phase):
    """실행 노드의 단계 이름 -> full_test 부분 이름. 시작 전(통 확인)이거나 알 수 없으면 None.
    붓기 단계는 '9 ..' 또는 '3/10 ..' 처럼 숫자로 시작하고, 나머지는 open ..., lid_3 ..., shake_2 ... (HMI task_control.part_of 와 같은 규칙)"""
    head = (phase or "").split(" ")[0]
    if head.isdigit() or "/" in head and head.split("/")[0].isdigit():
        return "pour"
    key = head.split("_")[0]
    return key if key in ("open", "lid", "shake", "wipe") else None


def restart_parts(status):
    """실행 노드 상태 -> 중단·오류로 끝난 작업의 남은 부분 (멈춘 부분의 처음부터). 이어 할 것이 없으면 []."""
    if not status or status.get("state") != "idle" or status.get("result") not in ("중단", "오류"):
        return []
    part = part_of(status.get("phase"))
    return list(PARTS[PARTS.index(part):]) if part else []


def build_steps():
    """화면 단계. action 은 full_test 의 part= 이름, 통 확인은 'check' (따로 부르는 부분이 아님)."""
    return [{"id": n, "action": key, "label": label} for n, (key, label) in enumerate(STEPS, start=1)]


def check_goals(goals):
    """{"a": g, "b": g, "c": g} -> 숫자로 바꾼 것. 범위 밖이거나 숫자가 아니면 ValueError."""
    out = {}
    for k in SITES:
        g = float(goals[k])
        if not GOAL_MIN <= g <= GOAL_MAX:
            raise ValueError(f"{k.upper()} 컵은 {GOAL_MIN}~{GOAL_MAX} g 로 정하세요")
        out[k] = round(g, 1)
    return out


def check_cups(cups, goals):
    """자갈 담은 컵 무게(컵 포함) -> 숫자로 바꾼 것. 쏟을 양보다 10 g 넘게 담겨 있지 않으면 ValueError (full_test 와 같은 규칙)."""
    out = {}
    for k in SITES:
        g, low = float(cups[k]), max(40.0, goals[k] + 10.0) + CUP_G
        if not low <= g <= CUP_MAX:
            raise ValueError(f"{k.upper()} 컵은 {goals[k]:g} g 을 쏟으려면 컵 포함 {low:g}~{CUP_MAX} g 이어야 합니다")
        out[k] = round(g, 1)
    return out


def check_picked(picked):
    """부을 컵 자리 두 개 -> ["a", "c"] 처럼 자리 순서대로. 서로 다른 두 개가 아니면 ValueError."""
    if not isinstance(picked, list) or len(picked) != 2 or len(set(picked)) != 2 or any(k not in SITES for k in picked):
        raise ValueError("컵은 A·B·C 중 두 개를 고르세요")
    return [k for k in SITES if k in picked]
