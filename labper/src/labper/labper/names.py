# -*- coding: utf-8 -*-
"""여러 프로그램이 같이 쓰는 이름을 모은 곳: ROS 신호 이름과 도메인, 로봇 상태, 작업 단계 (2026-12-20).
로봇 프로그램, 웹 서버(backend), HMI 가 모두 여기 것을 쓴다. 다른 파일에 같은 이름을 다시 적지 않는다 (backend/tests/test_names.py 가 확인).
ROS 를 모르는 순수한 값만 둔다. 좌표·그리퍼·속도는 settings.py 에 있다.

신호 이름을 바꾸면 두 PC 를 모두 새 코드로 바꿔야 한다 (한쪽만 바꾸면 서로 못 듣는다)."""

# --- ROS 신호 ---
DEFAULT_DOMAIN = 60                      # 이 프로젝트의 ROS 도메인. 환경변수 ROS_DOMAIN_ID 가 없을 때만 씀
RUN_TOPIC = "/labper/run"                # 실행 하나의 시작·진행·끝 (로봇 프로그램 -> 웹·HMI·수집기)
RECORD_TOPIC = "/labper/record"          # 기록 줄 (로봇 프로그램 -> 수집기·웹·HMI)
RUNNER_TOPIC = "/labper/runner"          # web_runner 의 상태
CMD_TOPIC = "/labper/cmd"                # 중단 (옛 방식의 시작·이어서도)
ACTION = "/labper/run_process"           # 시작 (액션)
RESUME_SRV = "/labper/resume_run"        # 이어서 (서비스)
WIPE_TOPIC = "/labper/wipe"              # 닦는 길 (wipe_move -> wipe_viz)
JOINT_TOPIC = "/dsr01/joint_states"

# --- 로봇 상태: dsr_controller2 get_robot_state 의 번호 -> (DRFC.py 의 STATE_ 이름, 화면·기록에 쓰는 말) ---
ROBOT_STATES = {
    0: ("INITIALIZING", "초기화 중"),
    1: ("STANDBY", "대기"),
    2: ("MOVING", "동작 중"),
    3: ("SAFE_OFF", "서보 꺼짐"),
    4: ("TEACHING", "티칭(자유모드)"),
    5: ("SAFE_STOP", "안전 정지"),
    6: ("EMERGENCY_STOP", "비상정지"),
    7: ("HOMMING", "홈 이동 중"),
    8: ("RECOVERY", "복구 모드"),
    9: ("SAFE_STOP2", "안전 정지(한계 위반)"),
    10: ("SAFE_OFF2", "서보 꺼짐(한계 위반)"),
    15: ("NOT_READY", "준비 안 됨"),
}
STANDBY, MOVING = 1, 2
STOPPED_STATES = (3, 5, 6, 9, 10)        # 로봇이 멈춰 있는 상태
RELEASABLE_STATES = (3, 5)               # 서보 켜기·안전 정지 해제로 풀 수 있는 것 (한계 위반은 복구 모드가 필요해 뺀다)
STATE_KEY = {n: key for n, (key, _) in ROBOT_STATES.items()}
STATE_NAME = {n: name for n, (_, name) in ROBOT_STATES.items()}
STATE_SHORT = {key: name.split("(")[0] for key, name in ROBOT_STATES.values()}      # 자리가 좁은 HMI 띠: 괄호 설명은 뺀다


def state_keys(numbers):
    """(3, 5) -> ("SAFE_OFF", "SAFE_STOP")"""
    return tuple(STATE_KEY[n] for n in numbers)


# --- 작업 단계: 키는 full_process 의 part= 이름, 하는 순서대로. (키, 짧은 이름, 웹 단계 칸의 이름) ---
# check(통 확인)는 따로 부르는 부분이 아니라 작업 앞에 붙는다
STEPS = (("check", "통 확인", "통 확인"),
         ("open", "뚜껑 열기", "뚜껑 열기"),
         ("pour", "붓기", "컵 붓기"),
         ("lid", "뚜껑 닫기", "뚜껑 닫기"),
         ("shake", "섞기", "흔들어서 섞기"),
         ("hand", "건네기", "사람에게 건네기"),
         ("wipe", "닦기", "바닥 닦기"))
STEP_NAME = {key: name for key, name, _ in STEPS}
STEP_TITLE = {key: title for key, _, title in STEPS}
PART_KEYS = tuple(key for key, _, _ in STEPS if key != "check")
WIPE_KEY = "wipe"                        # 바닥 닦기는 혼합과 따로 시작한다
MIX_KEYS = tuple(key for key in PART_KEYS if key != WIPE_KEY)      # '혼합 시작' 이 하는 부분
