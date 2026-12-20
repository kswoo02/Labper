"""색, 상태 표, Qt 스타일시트."""
import os
import sys

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "labper", "src", "labper"))      # 앞에 둔다: 빌드된 옛 labper 가 먼저 잡히지 않게
from labper.names import STATE_SHORT      # noqa: E402

# 판넬 회색 / 종이 / 잉크 / 구분선 / 보조 글자
PANEL, PAPER, INK, RULE, MUTED = "#EEF2F9", "#FFFFFF", "#0A1736", "#C9D4EA", "#51607F"
NAVY, NAVY2, YELLOW, BLUE = "#0A1A44", "#12307A", "#FFD23F", "#1F56E0"
GRAY, GREEN, AMBER, RED = "#0A1A44", "#0B8A5F", "#FFB020", "#D63A3F"
LIGHT = "#FFFFFF"

# 로봇 상태 -> (한글, 띠 배경, 띠 글자). 한글 이름은 labper/names.py (웹·로봇 프로그램과 같은 말)
STATES = {
    "INITIALIZING":   (STATE_SHORT["INITIALIZING"], GRAY, LIGHT),
    "STANDBY":        (STATE_SHORT["STANDBY"], GRAY, LIGHT),
    "MOVING":         (STATE_SHORT["MOVING"], YELLOW, INK),
    "SAFE_OFF":       (STATE_SHORT["SAFE_OFF"], GRAY, LIGHT),
    "SAFE_OFF2":      (STATE_SHORT["SAFE_OFF2"], GRAY, LIGHT),
    "TEACHING":       (STATE_SHORT["TEACHING"], AMBER, INK),
    "SAFE_STOP":      (STATE_SHORT["SAFE_STOP"], AMBER, INK),
    "SAFE_STOP2":     (STATE_SHORT["SAFE_STOP2"], AMBER, INK),
    "EMERGENCY_STOP": (STATE_SHORT["EMERGENCY_STOP"], RED, "#FFFFFF"),
    "HOMMING":        (STATE_SHORT["HOMMING"], YELLOW, INK),
    "RECOVERY":       (STATE_SHORT["RECOVERY"], AMBER, INK),
    "NOT_READY":      (STATE_SHORT["NOT_READY"], GRAY, LIGHT),
    "PAUSED":         ("일시정지", AMBER, INK),
    "NO_DATA":        ("수신 끊김", "#3A4560", LIGHT),
}
# 알람으로 취급하는 상태 (로그에 ERROR 로 남긴다)
ALARM_STATES = {"EMERGENCY_STOP", "SAFE_STOP", "SAFE_STOP2", "NO_DATA"}

# 상태 띠 아래 줄: 무슨 일인지, 무엇을 하면 되는지
STATE_HINT = {
    "EMERGENCY_STOP": "비상정지 발동 · 원인을 없앤 뒤 ‘비상정지 해제’를 누르세요",
    "SAFE_STOP": "안전 정지 · 잠금을 풀고 ‘서보 켜기’로 복구하세요",
    "SAFE_STOP2": "안전 정지 · 잠금을 풀고 ‘서보 켜기’로 복구하세요",
    "SAFE_OFF": "서보 꺼짐 · 잠금을 풀고 ‘서보 켜기’를 누르세요",
    "SAFE_OFF2": "서보 꺼짐 · 잠금을 풀고 ‘서보 켜기’를 누르세요",
    "NO_DATA": "M0609 데이터가 오지 않습니다 · ROS2 연결을 확인하세요",
}


def state_style(key):
    return STATES.get(key, (key, GRAY, LIGHT))


def band_qss(bg, fg):
    """상태 띠 전체를 상태색으로 칠한다."""
    if bg == NAVY:      # 남색 띠는 웹 화면처럼 오른쪽으로 갈수록 밝아지는 그라데이션
        bg = f"qlineargradient(x1:0, y1:0, x2:1, y2:0, stop:0 {NAVY}, stop:1 {NAVY2})"
    return f"#band {{ background: {bg}; }} #band QLabel {{ color: {fg}; }}"


STYLE = f"""
* {{ font-family: "Noto Sans CJK KR"; }}
QMainWindow, QWidget {{ background: {PANEL}; color: {INK}; font-size: 14px; }}
QLabel {{ background: transparent; }}
QScrollArea {{ border: none; background: transparent; }}
QScrollArea > QWidget > QWidget {{ background: transparent; }}
QToolTip {{ background: {INK}; color: white; border: none; padding: 4px 8px; }}

#bandState {{ font-size: 36px; font-weight: 900; }}
#bandSub   {{ font-size: 14px; }}
#clock, #value {{ font-family: "DejaVu Sans Mono"; font-weight: 700; }}
#clock {{ font-size: 15px; }}
#value {{ font-size: 19px; }}
#value:disabled {{ color: #6B7898; }}
#cap {{ color: {MUTED}; font-size: 13px; }}
#head {{ font-size: 13px; font-weight: 700; }}

#nav {{ background: transparent; border: none; outline: none; min-width: 140px; max-width: 140px; }}
#nav::item {{ padding: 14px 14px; border-left: 4px solid transparent; color: {MUTED}; }}
#nav::item:hover {{ color: {INK}; }}
#nav::item:selected {{ border-left: 4px solid {NAVY2}; background: {PAPER}; color: {INK}; font-weight: 700; }}

#paper {{ background: {PAPER}; border: 1px solid {RULE}; border-radius: 14px; }}
#rule  {{ background: #D3DCF0; }}
#pageTitle {{ font-size: 20px; font-weight: 700; }}
#pageHint  {{ color: {MUTED}; font-size: 14px; }}

#ctrlbar {{ background: #DDE5F5; border-top: 1px solid {RULE}; }}

QPushButton {{ border: none; border-radius: 12px; padding: 0 22px; min-height: 52px;
               font-size: 15px; font-weight: 700; background: #0A1A44; color: white; }}
QPushButton:pressed {{ background: #050E2A; }}
QPushButton[kind="warn"] {{ background: {AMBER}; color: {INK}; }}
QPushButton[kind="go"] {{ background: {BLUE}; }}
QPushButton[kind="outline"] {{ background: transparent; color: {INK}; border: 2px solid {INK}; }}
QPushButton[kind="danger"] {{ background: {RED}; border: 3px solid {RED}; font-size: 17px;
                              padding: 0 28px; min-height: 58px; }}
QPushButton[kind="danger"]:pressed {{ background: #A82A2F; }}
QPushButton[kind="danger"][active="true"] {{ background: white; color: {RED}; border: 3px solid {RED}; }}
QPushButton[kind="seg"] {{ background: transparent; color: {INK}; border: 2px solid {INK};
                           border-radius: 0; padding: 0 20px; }}
QPushButton[kind="seg"]:checked {{ background: {INK}; color: white; }}
#segL {{ border-top-left-radius: 4px; border-bottom-left-radius: 4px; }}
#segR {{ border-top-right-radius: 4px; border-bottom-right-radius: 4px; border-left-width: 0; }}
#lock:checked {{ background: {AMBER}; color: {INK}; }}
#jog {{ min-width: 70px; min-height: 42px; font-size: 20px; padding: 0 10px; }}
#jog:pressed {{ background: {BLUE}; }}
QPushButton:disabled {{ background: #E6EBF5; color: #5F6E94; border-color: #E6EBF5; }}      /* 눌러도 되는 버튼(진한 색)과 확실히 구분되게 더 옅게 */
QPushButton[kind="seg"]:disabled {{ background: transparent; color: #52618A; border-color: #9AA6C0; }}
QPushButton[kind="seg"]:checked:disabled {{ background: #6B7898; color: {PANEL}; }}
QHeaderView::section {{ background: {PANEL}; color: {INK}; font-weight: 700; padding: 6px 14px; border: none; border-bottom: 1px solid {RULE}; }}

QSlider::groove:horizontal {{ height: 6px; background: #D3DCF0; border-radius: 3px; }}
QSlider::sub-page:horizontal {{ background: {INK}; border-radius: 3px; }}
QSlider::handle:horizontal {{ width: 24px; height: 24px; margin: -9px 0; background: {INK}; border-radius: 12px; }}
QSlider::handle:horizontal:disabled {{ background: #9AA6C0; }}
QSlider::sub-page:horizontal:disabled {{ background: #B8C4DE; }}

QProgressBar {{ border: none; border-radius: 6px; background: #DCE4F4; max-height: 12px; min-height: 12px; }}
QProgressBar::chunk {{ background: {NAVY2}; border-radius: 6px; }}

QLineEdit, QComboBox {{ background: {PAPER}; border: 1px solid {RULE}; border-radius: 3px; padding: 7px 10px;
                        font-family: "DejaVu Sans Mono"; font-size: 15px; selection-background-color: {INK}; }}
QLineEdit:focus, QComboBox:focus {{ border: 2px solid {INK}; padding: 6px 9px; }}
QLineEdit:disabled, QComboBox:disabled {{ color: #9AA6C0; background: #E7ECF7; }}
QComboBox {{ font-family: "Noto Sans CJK KR"; font-size: 14px; min-width: 120px; }}
QComboBox QAbstractItemView {{ background: {PAPER}; border: 1px solid {RULE}; selection-background-color: {INK};
                               selection-color: white; outline: none; }}

QPlainTextEdit, QTextEdit {{ background: {PAPER}; border: 1px solid {RULE}; border-radius: 3px; padding: 4px 8px;
                  font-family: "DejaVu Sans Mono"; font-size: 12px; color: #0A1A44; }}

QTabWidget::pane {{ border: none; background: transparent; top: -1px; }}
QTabBar::tab {{ background: transparent; color: {MUTED}; padding: 10px 22px; margin-right: 4px; border: none; border-bottom: 3px solid transparent; font-size: 15px; }}
QTabBar::tab:hover {{ color: {INK}; }}
QTabBar::tab:selected {{ color: {INK}; font-weight: 700; border-bottom: 3px solid {NAVY2}; }}
"""
