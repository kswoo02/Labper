"""웹 '혼합 시작' 의 단계와 붓는 양. 로봇/웹과 무관한 순수 로직이라 단독으로 테스트할 수 있다.

full_process 한 번에 통 확인 -> 뚜껑 열기 -> 컵 붓기(A·B·C 중 고른 두 컵, 목표량) -> 뚜껑 닫기 -> 흔들어 섞기 -> 바닥 닦기 가 다 들어 있다 (12-16: 병 full_process -> 컵 full_process)
(12-14: 붓기만/섞기 고르기 없음). 세부 동작은 그 프로그램이 안다.
"""
PARTS = ("open", "pour", "lid", "shake", "hand", "wipe")  # full_process 의 part= 이름 (실행 노드에 보내는 것)
MIX_PARTS = PARTS[:-1]                             # '혼합 시작' 이 하는 부분. 12-17 사용자: 바닥 닦기는 빼고 '바닥 닦기' 버튼으로 따로
WIPE_PARTS = ("wipe",)                             # '바닥 닦기' 버튼 (걸레 자리·닦는 범위는 full_process 그대로)
STEPS = (("check", "통 확인"), ("open", "뚜껑 열기"), ("pour", "컵 붓기"),
         ("lid", "뚜껑 닫기"), ("shake", "흔들어서 섞기"), ("hand", "사람에게 건네기"), ("wipe", "바닥 닦기"))
GOAL_MIN, GOAL_MAX = 50, 150                       # full_process 가 받는 컵마다 쏟는 양 (g). 최소 50 (12-18 사용자: 50 아래는 안 됨)
SITES = ("a", "b", "c")                            # 컵 자리. 이 중 두 개를 골라 부음
DEFAULT_PICKED = []                                # 처음에는 아무 컵도 안 골라 둠: 사람이 눌러야 골라짐
PICK_N = 2                                         # 붓기를 시작하려면 골라야 하는 컵 수
DEFAULT_GOALS = {"a": 50, "b": 50, "c": 50}


def part_of(phase):
    """실행 노드의 단계 이름 -> full_process 부분 이름. 시작 전(통 확인)이거나 알 수 없으면 None.
    붓기 단계는 '9 ..' 또는 '3/10 ..' 처럼 숫자로 시작하고, 나머지는 open ..., lid_3 ..., shake_2 ... (HMI task_control.part_of 와 같은 규칙)"""
    head = (phase or "").split(" ")[0]
    if head.isdigit() or "/" in head and head.split("/")[0].isdigit():
        return "pour"
    if head == "handover":                          # 건네기는 'handover 설명' 으로 온다
        return "hand"
    key = head.split("_")[0]
    return key if key in ("open", "lid", "shake", "wipe") else None


def restart_parts(status):
    """실행 노드 상태 -> 중단·오류로 끝난 작업의 남은 부분 (멈춘 부분의 처음부터). 이어 할 것이 없으면 [].
    붓기에서 끝났으면 []: 이미 부은 양을 몰라 목표량을 또 붓게 된다 (12-19 사용자). 통을 비우고 새로 시작해야 한다."""
    if not status or status.get("state") != "idle" or status.get("result") not in ("중단", "오류"):
        return []
    part = part_of(status.get("phase"))
    if part == "pour":
        return []
    if part == "wipe":                              # 닦기는 따로 하는 일: 닦기만 다시
        return list(WIPE_PARTS)
    return list(MIX_PARTS[MIX_PARTS.index(part):]) if part else []


def build_steps(parts=MIX_PARTS):
    """화면 단계. action 은 full_process 의 part= 이름, 통 확인은 'check' (따로 부르는 부분이 아님).
    혼합(기본)이면 통 확인 + 혼합 부분, 바닥 닦기만 하면 닦기 한 칸"""
    keys = ["wipe"] if list(parts) == list(WIPE_PARTS) else ["check", *MIX_PARTS]
    return [{"id": n, "action": key, "label": label} for n, (key, label) in enumerate([x for x in STEPS if x[0] in keys], start=1)]


def check_goals(goals):
    """{"a": g, "b": g, "c": g} -> 숫자로 바꾼 것. 범위 밖이거나 숫자가 아니면 ValueError."""
    out = {}
    for k in SITES:
        g = float(goals[k])
        if not GOAL_MIN <= g <= GOAL_MAX:
            raise ValueError(f"{k.upper()} 컵은 {GOAL_MIN}~{GOAL_MAX} g 로 정하세요")
        out[k] = round(g, 1)
    return out


def check_picked(picked):
    """고른 컵 자리(0~2개, 고르는 중일 수 있음) -> ["a", "c"] 처럼 자리 순서대로. 겹치거나 두 개가 넘으면 ValueError."""
    if not isinstance(picked, list) or len(picked) > PICK_N or len(set(picked)) != len(picked) or any(k not in SITES for k in picked):
        raise ValueError("컵은 A·B·C 중 두 개까지 고르세요")
    return [k for k in SITES if k in picked]
