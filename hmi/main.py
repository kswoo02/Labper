"""M0609 HMI (모니터링 + 동작 제어).

메뉴: 대시보드 / 제어 / 모니터링 / 분석(실행 기록·알람·로그) / 설정
항상 보이는 것: 상태 띠(맨 위), 제어 바(비상정지 포함), 최근 로그(맨 아래)
구조: View(이 파일) <-signal/slot-> 워커(QThread: ros_worker) <-> M0609
"""
import html
import re
import signal
import sys
import threading
import time
import uuid
from datetime import datetime

from PyQt5.QtCore import QMetaObject, QRectF, Qt, QThread, QTimer, pyqtSignal
from PyQt5.QtGui import QColor, QDoubleValidator, QPainter
from PyQt5.QtWidgets import (
    QApplication, QButtonGroup, QComboBox, QFrame, QGridLayout, QHBoxLayout, QLabel,
    QInputDialog, QLineEdit, QListWidget, QMainWindow, QMessageBox, QPlainTextEdit, QProgressBar, QSpinBox,
    QPushButton, QScrollArea, QSizePolicy, QSlider, QStackedWidget, QStyledItemDelegate, QTabWidget, QTextEdit, QVBoxLayout, QWidget,
)

from config import (
    FORCE_PLOT_MAX_N, JOG_REFRESH_MS, JOG_REQUIRES_MANUAL, JOG_SPEED_DEFAULT, JOG_SPEED_MAX,
    JOG_SPEED_MIN, JOINT_LIMITS, LATENCY_PLOT_MAX_MS, MOVE_REQUIRES_AUTO, MOVE_SPEED_DEFAULT,
    EVENT_KEYS, MOVE_SPEED_MAX, MOVE_SPEED_MIN, RELOCK_S, RX_TIMEOUT, SOURCES,
)
from theme import (
    ALARM_STATES, GREEN, INK, MUTED, NAVY2, RED, STATE_HINT, STYLE, band_qss, state_style,
)
from widgets import Led, TrendPlot, OFF

OFF_BG = "#E6EBF5"                                  # 값이 아직 없을 때 칩 바탕
BAND_GREEN, BAND_RED = "#3DDC84", "#FF7A7A"     # 짙은 회색 띠 위에서 읽히는 색

from ros_worker import RosWorker as RobotWorker
from trend_page import TrendPage
from cup_page import CupAnglePage, CupPourPage, CupWeightPage
from runs_page import Job, RESULT_COLOR, RunsPage
from runs_store import RunStore, build_profile, describe, progress_percent, remaining_seconds
from run_tracker import korean
from log_store import LogFile
from task_control import GOAL_DEFAULT, GOAL_MAX, GOAL_MIN, MIX_PARTS, PARTS, PICK_N, TaskState, start_command
from labper.names import RELEASABLE_STATES, state_keys      # labper 경로는 task_control.py 가 넣는다
import alarm_text

BANNER_ONCE_S = 10.0       # 상태로 알 수 없는 에러 알람 줄이 보이는 시간 (초)
STRIP = (("check", "통 확인"),) + MIX_PARTS + (("done", "완료"),)      # 진행 목록 칸: 웹의 과정 목록과 같게 (통 확인 ~ 완료). 닦기는 따로라 없음
PAGE_ALARM = 3             # 알람·로그 화면. 안 읽은 알람이 쌓이면 이 메뉴에 빨간 숫자가 붙는다
LOG_UPLOAD_MS = 5 * 60 * 1000   # HMI 로그를 웹 서버에 올리는 간격 (닫을 때도 올린다)
FILTERS = ["전체", "진행 과정", "명령 이력", "정보", "경고", "오류"]
LEVEL_KO = {"INFO": "정보", "WARN": "경고", "ERROR": "오류"}      # 화면에는 한글, 저장 파일에는 원래 영문 등급
LOG_COLOR = {"INFO": INK, "WARN": "#8A5A00", "ERROR": RED}


def paper(layout_cls=QVBoxLayout, margins=(20, 16, 20, 16), spacing=0):
    f = QFrame(); f.setObjectName("paper")
    lay = layout_cls(f); lay.setContentsMargins(*margins); lay.setSpacing(spacing)
    return f, lay


def label(text, obj=None, wrap=False):
    l = QLabel(text)
    if obj:
        l.setObjectName(obj)
    l.setWordWrap(wrap)
    return l


def h_rule():
    line = QFrame(); line.setObjectName("rule"); line.setFixedHeight(1)
    return line


def button(text, kind=None, name=None, tip=None):
    b = QPushButton(text)
    if kind:
        b.setProperty("kind", kind)
    if name:
        b.setObjectName(name)
    if tip:
        b.setToolTip(tip)
    return b


class SegChoice(QWidget):
    """드롭다운 대신 쓰는 선택 버튼 묶음. currentIndex()/currentIndexChanged 는 QComboBox 와 같다."""
    currentIndexChanged = pyqtSignal(int)

    def __init__(self, names):
        super().__init__()
        lay = QHBoxLayout(self); lay.setContentsMargins(0, 0, 0, 0); lay.setSpacing(6)
        self._group = QButtonGroup(self); self._group.setExclusive(True)
        for i, n in enumerate(names):
            b = button(n, "seg"); b.setCheckable(True); b.setChecked(i == 0)
            self._group.addButton(b, i); lay.addWidget(b)
        self._group.buttonClicked[int].connect(self.currentIndexChanged.emit)

    def currentIndex(self):
        return self._group.checkedId()


def make_slider(lo, hi, value):
    s = QSlider(Qt.Horizontal)
    s.setRange(lo, hi); s.setValue(value)
    return s


RELEASABLE = state_keys(RELEASABLE_STATES)      # 서보 켜기(3·2)로 풀 수 있는 정지 상태 (한계 위반의 *2 상태는 복구 모드가 필요해 뺀다)


class _NavDelegate(QStyledItemDelegate):
    """왼쪽 메뉴: 항목 오른쪽에 안 읽은 알람 수를 빨간 배지로 그린다 (Qt.UserRole 에 수)."""

    def paint(self, painter, option, index):
        super().paint(painter, option, index)
        n = index.data(Qt.UserRole) or 0
        if not n:
            return
        painter.save(); painter.setRenderHint(QPainter.Antialiasing)
        text = str(n) if n < 100 else "99+"
        w, h = max(22, 10 + 8 * len(text)), 22
        rect = QRectF(option.rect.right() - w - 12, option.rect.center().y() - h / 2, w, h)
        painter.setPen(Qt.NoPen); painter.setBrush(QColor(RED)); painter.drawRoundedRect(rect, h / 2, h / 2)
        painter.setPen(QColor("white")); f = painter.font(); f.setBold(True); f.setPixelSize(13); painter.setFont(f)
        painter.drawText(rect, Qt.AlignCenter, text)
        painter.restore()


class MainWindow(QMainWindow):
    # View -> Worker 명령 (스레드 사이를 큐로 안전하게 전달)
    req_pause = pyqtSignal()
    req_resume = pyqtSignal()
    req_stop = pyqtSignal()
    req_servo = pyqtSignal()
    req_servo_off = pyqtSignal()
    req_estop = pyqtSignal()
    req_estop_reset = pyqtSignal()
    req_mode = pyqtSignal(str)
    req_home = pyqtSignal(int)
    req_jog = pyqtSignal(int, int, int)         # 관절(0~5), 방향(+1/-1), 속도(%)
    req_jog_task = pyqtSignal(int, int, int)    # 축(0~2 = X,Y,Z), 방향, 속도(%)
    req_jog_stop = pyqtSignal()
    req_move_joint = pyqtSignal(list, int)
    req_move_linear = pyqtSignal(float, float, float, int)
    req_task = pyqtSignal(dict)

    def __init__(self):
        super().__init__()
        self.setWindowTitle("M0609 HMI")
        self.resize(1280, 860)
        self.setStyleSheet(STYLE)
        self._state = None
        self._mode = None                # 로봇에서 처음 받을 때까지 모름
        self._last = None               # 마지막으로 받은 데이터
        self._cmd_busy = False           # 컨트롤러에 보낸 명령의 답을 기다리는 중
        self._dirty = False             # 사용자가 입력칸을 고쳤으면 True (자동 채우기를 멈춘다)
        self._move_sent_at = None       # 이동 명령을 보낸 시각 (이동이 끝날 때까지 입력칸을 다시 채우지 않는다)
        self._seen_moving = False
        self._need_fill = True          # 입력칸을 현재 값으로 한 번 채워야 하면 True (처음, 이동이 끝난 뒤, 방식을 바꿀 때)
        self._last_rx = None
        self.collapser, self._lost_at = alarm_text.Collapser(), None
        self._locked = True
        self._jogging = None            # ("J"|"T", 축, 방향)
        self._logs = []
        self.logfile, self._log_error_shown = LogFile(), ""
        self.task = TaskState()
        self._runner_was_alive = None                          # 실행 노드 신호가 있었는지 (바뀔 때만 로그)
        self._alarm_unseen = 0
        self._collision = False
        self._speed_mode = None                  # 마지막으로 본 로봇 속도 모드
        self._soft_estop = False         # 비상정지 버튼을 눌렀고 아직 해제하지 않음 (예전에는 STO 뒤에도 로봇이 STANDBY 로 남았다. 지금은 정지 뒤 서보도 꺼서 로봇이 서보 꺼짐 상태가 된다)
        self._recent_store, self._recent_busy, self._recent_jobs, self._job_was_running = None, False, [], False
        self._alarm_count = 0
        self._banner_still = None                # 맨 위 알람 줄이 아직 유효한지 (원인이 풀리면 줄이 사라진다)
        self._eta_name, self._eta_profile, self._today_done, self._today_err = None, {}, 0, 0
        self._build_ui()
        self._apply_state("NO_DATA")
        self._start_worker()
        self._start_gripper()

        self._tick = QTimer(self); self._tick.timeout.connect(self._on_tick); self._tick.start(500)
        self._jog_timer = QTimer(self); self._jog_timer.timeout.connect(self._send_jog)
        self._relock_timer = QTimer(self); self._relock_timer.setSingleShot(True)
        self._relock_timer.timeout.connect(lambda: self.btn_lock.setChecked(False))
        self._upload_timer = QTimer(self); self._upload_timer.timeout.connect(self._upload_log)
        self._upload_timer.start(LOG_UPLOAD_MS)
        self._update_controls()
        QTimer.singleShot(800, self._load_recent)

    # ================= 화면 =================
    @staticmethod
    def _scrollable(page):
        """쪽 내용이 창보다 길면 스크롤이 생기게 한다. 안 그러면 쪽의 최소 높이만큼 창이 줄어들지 않는다."""
        if isinstance(page, (QScrollArea, QTabWidget)):
            return page                      # 제어·모니터링 쪽은 이미 스크롤, 분석 쪽은 탭 안의 쪽이 각자 다룬다
        sc = QScrollArea(); sc.setWidgetResizable(True); sc.setFrameShape(QFrame.NoFrame)
        sc.setHorizontalScrollBarPolicy(Qt.ScrollBarAlwaysOff)
        sc.setStyleSheet("QScrollArea, QScrollArea > QWidget > QWidget { background: transparent; } QScrollArea QFrame#paper { background: white; }")      # 카드(흰 바탕)까지 투명해지지 않게
        sc.setWidget(page)
        return sc

    def _build_ui(self):
        central = QWidget(); self.setCentralWidget(central)
        root = QVBoxLayout(central); root.setContentsMargins(0, 0, 0, 0); root.setSpacing(0)
        root.addWidget(self._band())
        root.addWidget(self._alarm_banner())

        body = QHBoxLayout(); body.setContentsMargins(0, 16, 18, 14); body.setSpacing(16)
        self.menu = QListWidget(); self.menu.setObjectName("nav")
        self.menu.addItems(["대시보드", "제어", "모니터링", "알람", "분석"])
        self.menu.setItemDelegate(_NavDelegate(self.menu))
        self.menu.currentRowChanged.connect(self._on_page)
        body.addWidget(self.menu)
        self.pages = QStackedWidget()
        for page in (self._dashboard_page(), self._control_page(), self._monitor_page(),
                     self._log_page(), self._analysis_page()):
            self.pages.addWidget(self._scrollable(page))
        body.addWidget(self.pages, 1)
        root.addLayout(body, 1)

        root.addWidget(self._control_bar())
        # 맨 아래 한 줄 로그는 뺐다: 진행·무게·알람은 대시보드 카드에, 전체 기록은 알람·로그 화면에 있다.
        # 예전 코드가 쓰는 이름이라 보이지 않는 위젯으로만 남긴다.
        self.log_mini = QPlainTextEdit(self); self.log_mini.setMaximumBlockCount(200); self.log_mini.hide()
        self.menu.setCurrentRow(0)

    def _alarm_banner(self):
        """새 ERROR 알람이 있으면 어느 화면에서든 맨 위에 한 줄로 보인다. '확인'을 누르면 사라진다."""
        f = QFrame(); f.setObjectName("alarmBanner")
        f.setStyleSheet("QFrame#alarmBanner { background: #FDECEC; border-bottom: 1px solid #F2B8B8; } QLabel { color: #9B1C1C; font-weight: 700; }")
        lay = QHBoxLayout(f); lay.setContentsMargins(28, 4, 28, 4); lay.setSpacing(12)
        f.setFixedHeight(40)
        self.lbl_banner = QLabel(""); lay.addWidget(self.lbl_banner, 1)
        b_view = button("알람 보기", "outline"); b_view.clicked.connect(lambda: self.menu.setCurrentRow(PAGE_ALARM))
        b_ack = button("확인", "outline"); b_ack.clicked.connect(lambda: (f.hide(), setattr(self, "_banner_still", None)))
        for b in (b_view, b_ack):
            b.setFixedHeight(28); b.setMinimumWidth(80); b.setStyleSheet("padding: 0 14px; font-size: 13px; min-height: 0; border-radius: 8px;")
        lay.addWidget(b_view); lay.addWidget(b_ack)
        f.hide(); self.alarm_banner = f
        return f

    def _band(self):
        """상단 상태 띠. 로봇 상태가 가장 크게 보이는 곳. 비상정지면 붉은색이 우선한다."""
        f = QFrame(); f.setObjectName("band"); f.setFixedHeight(92)
        lay = QHBoxLayout(f); lay.setContentsMargins(28, 0, 28, 0); lay.setSpacing(0)
        left = QVBoxLayout(); left.setSpacing(0)
        self.lbl_state = QLabel(); self.lbl_state.setObjectName("bandState")
        self.lbl_sub = QLabel("M0609"); self.lbl_sub.setObjectName("bandSub")
        self.lbl_dot = QLabel(); self.lbl_dot.setFixedSize(26, 26)      # 상태 글자 앞 동그라미: 정상 초록, 위험 빨강
        self._set_dot(False)
        left.addStretch(); left.addWidget(self.lbl_state); left.addWidget(self.lbl_sub); left.addStretch()
        lay.addWidget(self.lbl_dot); lay.addSpacing(14)
        lay.addLayout(left); lay.addStretch()
        self.lbl_rate = QLabel("-- Hz"); self.lbl_rate.setObjectName("clock")
        self.conn = QLabel("연결 끊김")
        self._set_conn_style(False)
        self.clock = QLabel(datetime.now().strftime("%H:%M:%S")); self.clock.setObjectName("clock")
        lay.addWidget(self.lbl_rate); lay.addSpacing(28); lay.addWidget(self.conn)
        lay.addSpacing(28); lay.addWidget(self.clock)
        self.band = f
        return f

    # ---------- 대시보드 ----------
    def _dashboard_page(self):
        page = QWidget(); lay = QVBoxLayout(page); lay.setContentsMargins(0, 0, 0, 0); lay.setSpacing(16)
        # 구성: 위에 과정 한 줄(전체 과정·진행 목록), 아래 왼쪽은 지금 하는 일·받는 병 무게·로그, 아래 오른쪽은 작업 조작 (좁은 칸)
        body = QHBoxLayout(); body.setSpacing(16)
        left = QVBoxLayout(); left.setSpacing(16)

        # 위 카드: 작업 이름·부분 목록·컵 고르기·버튼. 아래 카드: 지금 하는 일을 크게 (설명·시간·진행 막대)
        prog, pl = paper(margins=(20, 12, 20, 14), spacing=4)
        head_row = QHBoxLayout(); head_row.setSpacing(8)
        self.lbl_job = label("작업 없음", "pageTitle"); head_row.addWidget(self.lbl_job); head_row.addStretch()
        self.led_d_conn, self.led_d_coll = Led(), Led()             # 연결·충돌은 점 두 개로만 (자세한 값은 모니터링)
        for led, name in ((self.led_d_coll, "충돌"),):               # 로봇 연결은 맨 위 띠에 초록 글자로 있다
            head_row.addWidget(led); head_row.addWidget(label(name, "cap")); head_row.addSpacing(10)
        pl.addLayout(head_row)
        self._build_step_strip(pl)
        prog.setSizePolicy(QSizePolicy.Preferred, QSizePolicy.Maximum)          # 위 카드는 내용 높이만큼만, 남는 높이는 아래 카드가 가진다
        lay.addWidget(prog)

        feed, fl = paper(margins=(24, 16, 24, 18), spacing=8)
        fl.addWidget(label("진행 상황", "head"))
        self.lbl_job_phase = label("지금 도는 작업이 없습니다", None, wrap=True)
        self.lbl_job_phase.setStyleSheet("font-size: 28px; font-weight: 800;")
        fl.addWidget(self.lbl_job_phase)
        self.lbl_job_time = label("", None)                        # 예전 코드가 이동 진행 문구로도 쓰던 이름 (lbl_progress)
        self.lbl_job_time.setStyleSheet(f"font-size: 20px; color: {MUTED};")
        self.lbl_progress = self.lbl_job_time
        fl.addWidget(self.lbl_job_time)
        self.bar_progress = QProgressBar(); self.bar_progress.setRange(0, 100); self.bar_progress.setTextVisible(False)
        self.bar_progress.setStyleSheet("QProgressBar { min-height: 22px; max-height: 22px; border-radius: 11px; } QProgressBar::chunk { border-radius: 11px; }")
        fl.addSpacing(6); fl.addWidget(self.bar_progress); self.bar_progress.hide()      # 작업이 도는 동안만 보임
        self.lbl_weight = label("", None)                          # 받는 병 무게 (로봇 추정, 붓기 기록이 올 때마다 갱신)
        self.lbl_weight.setStyleSheet("font-size: 24px; font-weight: 800;"); self.lbl_weight.hide()
        fl.addSpacing(6); fl.addWidget(self.lbl_weight)
        fl.addSpacing(8); fl.addWidget(label("최근 진행 · 무게 · 알람", "cap"))
        self.log_run = QPlainTextEdit(); self.log_run.setReadOnly(True); self.log_run.setMaximumBlockCount(300)       # 진행 과정·무게 줄과 경고·오류만 (_write_log 가 채움)
        self.log_run.setMinimumHeight(70)
        fl.addWidget(self.log_run, 1)
        left.addWidget(feed, 1)
        body.addLayout(left, 1)

        ctl, cl = paper(margins=(18, 14, 18, 14), spacing=6); ctl.setFixedWidth(310)
        cl.addWidget(label("작업", "head"))
        self._task_row(cl)
        cl.addStretch(1)
        body.addWidget(ctl)
        lay.addLayout(body, 1)

        col = QVBoxLayout(); col.setSpacing(12)

        def card(rows_h=23):
            f, g = paper(QGridLayout, margins=(18, 8, 18, 8))
            g.setHorizontalSpacing(8); g.setVerticalSpacing(0); f.setFixedWidth(260)
            return f, g, [0], rows_h

        def head(g, st, text):
            g.addWidget(label(text, "head"), st[0], 0, 1, 2); g.setRowMinimumHeight(st[0], 26); st[0] += 1

        def row(g, st, h, name, val, rule=True):
            val.setObjectName("value"); val.setAlignment(Qt.AlignRight | Qt.AlignVCenter)
            g.addWidget(label(name, "cap"), st[0], 0); g.addWidget(val, st[0], 1); g.setRowMinimumHeight(st[0], h); st[0] += 1
            if rule:
                g.addWidget(h_rule(), st[0], 0, 1, 2); st[0] += 1

        # 안전·연결 요약
        f, g, st, h = card()
        head(g, st, "안전·연결")
        self.lbl_d_conn, self.lbl_d_alarm, self.lbl_d_coll = QLabel("--"), QLabel("0건"), QLabel("--")
        self.lbl_gw, self.lbl_gs, self.lbl_mode, self.lbl_force = QLabel("--"), QLabel("--"), QLabel("--"), QLabel("--")
        row(g, st, h, "알람 (이번 실행)", self.lbl_d_alarm)      # 로봇 연결은 상단 띠에 있어 여기서는 뺀다 (lbl_d_conn 은 갱신 코드용으로만 만들어 둠)
        row(g, st, h, "충돌", self.lbl_d_coll); row(g, st, h, "TCP 외력", self.lbl_force); row(g, st, h, "그리퍼", self.lbl_gs)
        row(g, st, h, "그리퍼 폭", self.lbl_gw); row(g, st, h, "모드", self.lbl_mode, rule=False)
        self.safety_card = f
        col.addWidget(f)

        # TCP 위치
        f, g, st, h = card()
        self.lbl_tcp = [QLabel("--") for _ in range(6)]
        self.lbl_speed, self.lbl_ang = QLabel("--"), QLabel("--")
        head(g, st, "TCP 위치")
        for i, (n, u) in enumerate(zip(["X", "Y", "Z", "Rx", "Ry", "Rz"], ["mm"] * 3 + ["°"] * 3)):
            row(g, st, h, f"{n} ({u})", self.lbl_tcp[i])
        row(g, st, h, "선속도", self.lbl_speed, rule=False)
        self.readout = f
        col.addWidget(f)

        # 최근 실행 (웹 서버가 가진 기록 중 최근 3개)
        f, g, st, h = card()
        head(g, st, "최근 실행")
        self.lbl_recent = label("불러오는 중...", "cap", wrap=True); self.lbl_recent.setTextFormat(Qt.RichText)
        g.addWidget(self.lbl_recent, st[0], 0, 1, 2)
        self.recent_card = f
        col.addWidget(f)
        # 대시보드에는 진행 과정(작업 카드·진행 목록)만 둔다. 오른쪽 카드 셋은 갱신 코드가 값을 넣으므로 만들되 숨긴다
        # (안전·연결 값은 모니터링, TCP 위치는 제어, 최근 실행은 분석 > 실행 기록에서 본다)
        hidden = QWidget(); hidden.setLayout(col); hidden.hide()
        lay.addWidget(hidden)
        return page

    def _task_row(self, lay):
        """작업 시작·중단·이어서. 로봇 노트북의 web_runner 가 full_process 를 실행한다."""
        self.pick_row = QWidget(); grid = QGridLayout(self.pick_row); grid.setContentsMargins(0, 0, 0, 0); grid.setHorizontalSpacing(8); grid.setVerticalSpacing(4)
        self.spin_g, self.pick_btn = {}, {}                     # 컵마다 부을 자갈 g (web_runner 가 요구한다), 부을 컵 고르기 (A·B·C 중 정확히 2개)
        for i, k in enumerate(("a", "b", "c")):
            pb = QPushButton(f"{k.upper()} 컵"); pb.setCheckable(True); pb.setMinimumWidth(84); pb.setMinimumHeight(38); pb.setProperty("kind", "seg")     # 눌린 컵은 진한 색 (theme 의 seg)
            pb.setToolTip("부을 컵을 눌러 고릅니다 (A·B·C 중 2개)")
            s_ = QSpinBox(); s_.setRange(GOAL_MIN, GOAL_MAX); s_.setValue(GOAL_DEFAULT); s_.setSuffix(" g"); s_.setMinimumHeight(32)
            grid.addWidget(pb, i, 0); grid.addWidget(s_, i, 1); self.spin_g[k] = s_; self.pick_btn[k] = pb
        grid.setColumnStretch(1, 1)
        self.pick_row.setSizePolicy(QSizePolicy.Preferred, QSizePolicy.Fixed)
        lay.addWidget(self.pick_row)                            # 부을 컵과 양. 작업 중에는 접고 아래 요약만 보인다
        self.lbl_pick_sum = label("", "cap"); self.lbl_pick_sum.hide(); lay.addWidget(self.lbl_pick_sum)
        lay.addSpacing(6); lay.addWidget(h_rule()); lay.addSpacing(4)
        self.btn_task_start = button("작업 시작", "go", tip="잠금을 풀고 로봇이 대기 상태일 때 누를 수 있습니다")
        self.btn_task_wipe = button("바닥 닦기", "outline", tip="걸레로 바닥만 닦습니다 (컵을 고르지 않아도 됩니다)")
        self.btn_task_resume = button("복구하고 이어서", "warn", tip="충돌 등으로 멈춘 작업을 이어서 합니다")
        self.btn_task_restart = button("남은 부분 이어서", "warn", tip="중단·오류로 끝난 작업을 멈춘 부분의 처음부터 다시 합니다")
        self.btn_task_stop = button("작업 중단", "outline", tip="도는 작업을 멈추고 끝냅니다 (잠금과 무관)")
        self.btn_task_restart.clicked.connect(self._task_restart)
        self.btn_task_start.clicked.connect(self._task_start)
        self.btn_task_wipe.clicked.connect(self._task_wipe)
        self.btn_task_resume.clicked.connect(self._task_resume)
        self.btn_task_stop.clicked.connect(self._task_stop)
        for b in (self.btn_task_start, self.btn_task_wipe, self.btn_task_resume, self.btn_task_restart, self.btn_task_stop):
            b.setMinimumHeight(44); lay.addWidget(b)            # 좁은 칸이라 세로로 쌓는다 (칸 너비를 꽉 채움)
        self.lbl_task = label("", "cap", wrap=True); self.lbl_task.setMinimumHeight(22); lay.addWidget(self.lbl_task)      # 못 누르는 이유 (버튼 아래)

    def _parts(self):
        return [k for k, _ in MIX_PARTS]      # 혼합 과정 (닦기는 '바닥 닦기' 버튼으로 따로, 웹과 같게 12-18 사용자)

    def resizeEvent(self, e):
        super().resizeEvent(e)
        compact = self.height() < 780                                  # 노트북 작은 화면: 아래 로그와 버튼 높이를 줄인다
        if compact != getattr(self, "_compact", None):
            self._compact = compact
            slim = "min-height: 38px; padding: 0 16px;" if compact else ""             # 작업·컵 버튼 높이도 줄인다
            for b in (*self.pick_btn.values(), self.btn_task_start, self.btn_task_wipe, self.btn_task_resume, self.btn_task_restart, self.btn_task_stop):
                b.setStyleSheet(slim)

    def _task_buttons(self):
        return self.task.buttons(time.monotonic(), not self._locked, self._state, self._parts())

    def _update_task(self):
        b = self._task_buttons()
        self.btn_task_start.setEnabled(b["start"])
        self.btn_task_wipe.setEnabled(b["wipe"])
        self.btn_task_resume.setEnabled(b["resume"])
        self.btn_task_restart.setEnabled(b["restart"])
        self.btn_task_stop.setEnabled(b["stop"])
        now = time.monotonic()
        alive = self.task.alive(now)
        if self._runner_was_alive is not None and alive != self._runner_was_alive:       # 실행 노드(다른 컴퓨터의 web_runner) 신호가 끊기거나 돌아옴
            if alive:
                self.add_log("INFO", "실행 노드(web_runner)와 연결됨")
            else:
                self.add_log("WARN", "실행 노드(web_runner) 신호가 끊겼습니다: 로봇 컴퓨터에서 꺼졌거나 네트워크가 끊겼는지 확인하세요")
        self._runner_was_alive = alive
        running = self.task.running(now)
        self.pick_row.setVisible(not running)
        picked = [f"{k.upper()} {self.spin_g[k].value()} g" for k in ("a", "b", "c") if self.pick_btn[k].isChecked()]
        self.lbl_pick_sum.setText("붓는 컵: " + (" · ".join(picked) if picked else "없음"))
        self.lbl_pick_sum.setVisible(running and bool(picked))                 # 웹에서 시작해 HMI 에서 고른 컵이 없으면 안 보임
        self.lbl_task.setText(self.task.line(now))
        self.lbl_task.setStyleSheet(f"color: {RED}; font-weight: 700; font-size: 15px;" if self.task.waiting(now)
                                    else "color: #8A5A00; font-weight: 700; font-size: 15px;" if not b["start"] and not self.task.running(now) else "")   # 시작을 못 누르는 이유를 진한 색으로

    def _on_task_status(self, status):
        for level, msg in self.task.on_status(status, time.monotonic()):
            self.add_log(level, msg)
        self._update_controls()

    def _task_start(self):
        parts = self._parts()
        bottles = self._picked() if "pour" in parts else ""
        if bottles is None:
            return
        names = " → ".join(n for k, n in PARTS if k in parts)
        if not self._confirm("작업 시작", f"{names}\n\n확인을 누르면 로봇과 그리퍼가 바로 움직이기 시작해 끝까지 갑니다.\n"
                             "주변을 확인하고 비상정지 버튼에 손을 두세요.", "시작"):
            return
        if not self._task_buttons()["start"]:                    # 확인 창이 떠 있는 동안 상태가 바뀜
            self.add_log("WARN", "지금은 작업을 시작할 수 없습니다")
            return
        self.add_log("INFO", f"작업 시작: {names}", "command")
        cmd = start_command(uuid.uuid4().hex, parts, self._grams(), bottles)
        self._command(lambda: self.req_task.emit(cmd))

    def _task_wipe(self):
        if not self._confirm("바닥 닦기", "걸레로 바닥을 닦습니다.\n\n확인을 누르면 로봇과 그리퍼가 바로 움직이기 시작해 끝까지 갑니다.\n"
                             "걸레 자리와 닦는 범위가 비었는지 확인하고 비상정지 버튼에 손을 두세요.", "시작"):
            return
        if not self._task_buttons()["wipe"]:                     # 확인 창이 떠 있는 동안 상태가 바뀜
            self.add_log("WARN", "지금은 바닥을 닦을 수 없습니다")
            return
        self.add_log("INFO", "작업 시작: 바닥 닦기", "command")
        cmd = start_command(uuid.uuid4().hex, ["wipe"], {}, "")
        self._command(lambda: self.req_task.emit(cmd))

    def _grams(self):
        return {k: s.value() for k, s in self.spin_g.items()}

    def _picked(self):
        """고른 컵 (예: "AC"). A·B·C 중 정확히 2개가 아니면 알림창을 띄우고 None."""
        got = "".join(k.upper() for k, b in self.pick_btn.items() if b.isChecked())
        if len(got) != PICK_N:
            QMessageBox.warning(self, "부을 컵 선택", f"부을 컵을 {PICK_N}개 골라야 시작할 수 있습니다.\n"
                                f"지금 {len(got)}개 골랐습니다. A·B·C 중 {PICK_N}개를 누르세요.")
            return None
        return got

    def _task_restart(self):
        parts, bottles = self.task.restart_parts(), ""
        if not parts:
            return
        if "pour" in parts:                                      # 이미 부은 컵을 또 붓지 않게 묻는다
            both = self._picked()
            if both is None:
                return
            choices = {f"{both[0]}, {both[1]} 둘 다 붓기": both, f"{both[0]} 컵만 붓기": both[0], f"{both[1]} 컵만 붓기": both[1], "붓기는 끝남 (뚜껑 닫기부터)": ""}
            picked, ok = QInputDialog.getItem(self, "남은 부분 이어서", "아직 부어야 하는 컵을 고르세요.\n"
                                              f"조금 부은 컵은 먼저 {both[0]}·{both[1]} 칸의 값을 남은 양으로 줄이세요.", list(choices), 0, False)
            if not ok:
                return
            bottles = choices[picked]
            if not bottles:
                parts = [p for p in parts if p != "pour"]
        names = " → ".join(n for k, n in PARTS if k in parts)
        grams = self._grams()
        pour = ", ".join(f"{b} {grams[b.lower()]} g" for b in bottles) if "pour" in parts else ""
        if not self._confirm("남은 부분 이어서", f"{names}" + (f"  ({pour})" if pour else "") +
                             "\n\n멈춘 부분의 처음부터 합니다. 뚜껑을 세워 든 채라면 '뚜껑 닫기'가 잡는 동작을 건너뛰고 잇습니다.\n그 밖에 컵·통을 들고 있으면 먼저 내려놓으세요 (시작할 때 벌립니다).\n"
                             "컵·뚜껑·통이 그 부분을 시작할 자리에 있는지 확인하고 비상정지 버튼에 손을 두세요.", "이어서 시작"):
            return
        if not self._task_buttons()["restart"]:
            self.add_log("WARN", "지금은 이어서 시작할 수 없습니다")
            return
        self.add_log("INFO", f"남은 부분 이어서: {names}" + (f" ({pour})" if pour else ""), "command")
        cmd = start_command(uuid.uuid4().hex, parts, grams, bottles)
        self._command(lambda: self.req_task.emit(cmd))

    def _task_resume(self):
        if not self._confirm("복구하고 이어서", "사람과 물건이 로봇에서 떨어졌는지 확인하세요.\n\n"
                             "누르면 로봇을 복구하고 멈춘 동작을 바로 이어서 합니다.\n(그리퍼는 잡은 채 그대로입니다)", "이어서"):
            return
        if not self._task_buttons()["resume"]:
            self.add_log("WARN", "지금은 이어서 할 수 없습니다 (잠금·작업 상태 확인)")
            return
        self.add_log("INFO", "복구하고 이어서", "command")
        self._command(lambda: self.req_task.emit({"type": "resume"}))

    def _task_stop(self):
        self.add_log("INFO", "작업 중단", "command")
        self.req_task.emit({"type": "stop"})

    def _upload_log(self):
        threading.Thread(target=self.logfile.upload, args=(self._store(),), daemon=True).start()

    def _store(self):
        if self._recent_store is None:
            self._recent_store = RunStore()
        return self._recent_store

    def _start_eta(self, name):
        """작업이 시작되면 같은 프로그램의 지난 완료 기록 3개로 단계별 평균 시간을 만든다 (남은 시간 추정용, 스레드)."""
        self._eta_name, self._eta_profile = name, {}
        st = self._store()
        job = Job(lambda: build_profile(st, name), self)
        job.done.connect(lambda prof, n=name: setattr(self, "_eta_profile", prof) if self._eta_name == n else None)
        job.failed.connect(lambda _msg: None)
        job.finished.connect(lambda j=job: self._recent_jobs.remove(j) if j in self._recent_jobs else None)
        self._recent_jobs.append(job); job.start()

    def _load_recent(self):
        """웹 서버의 최근 실행 3개를 따로 읽어 와서 '최근 실행' 칸을 채운다 (화면을 막지 않게 스레드에서)."""
        if self._recent_busy:
            return
        self._recent_busy = True
        job = Job(self._store().list_runs, self)
        def done(runs):
            self._recent_busy = False
            today = datetime.now().strftime("%Y%m%d")
            self._today_done = sum(1 for r in runs if r["day"] == today and r["result"] == "완료")
            self._today_err = sum(1 for r in runs if r["day"] == today and r["result"] in ("오류", "끊김"))
            lines = []
            for r in runs[:3]:
                d = describe(r)
                color = RESULT_COLOR.get(r["result"], MUTED)
                res = r["result"] if r["result"] in RESULT_COLOR else "미완료"
                lines.append(f"<b>{d['label']}</b> <span style='color:{color}'>● {res}</span> <span style='color:{MUTED}'>{d['when']}</span>")
            self.lbl_recent.setText("<br>".join(lines) if lines else "아직 저장된 실행이 없습니다")
        def fail(msg):
            self._recent_busy = False
            self.lbl_recent.setText(msg)
        job.done.connect(done); job.failed.connect(fail)
        job.finished.connect(lambda j=job: self._recent_jobs.remove(j) if j in self._recent_jobs else None)
        self._recent_jobs.append(job); job.start()

    def _today_text(self):
        if not (self._today_done or self._today_err):
            return ""
        return f"  ·  오늘 완료 {self._today_done}" + (f" · 오류 {self._today_err}" if self._today_err else "")

    def _build_step_strip(self, lay):
        """전체 과정의 부분 목록 칩. 전체 과정이 도는 동안만 보인다."""
        self.step_strip = QWidget(); sl = QHBoxLayout(self.step_strip); sl.setContentsMargins(0, 2, 0, 2); sl.setSpacing(6)
        self.step_chips = {}
        for key, name in STRIP:
            c = QLabel(name); c.setAlignment(Qt.AlignCenter); self.step_chips[key] = c; sl.addWidget(c)
        lay.addWidget(self.step_strip); self.step_strip.hide()
        self._part_now, self._part_start, self._part_dur = None, 0.0, {}     # 부분마다 걸린 시간 (작업 시작부터 잰 초)

    @staticmethod
    def _mmss(sec):
        sec = max(0, int(sec))
        return f"{sec // 60}:{sec % 60:02d}"

    def _update_steps(self, part, elapsed=None):
        """진행 목록 칸. part = 지금 하는 부분의 한글 이름(없으면 목록을 숨김, "완료" 면 모두 끝난 모습), elapsed = 작업 시작부터 지난 초.
        끝난 부분은 걸린 시간을, 지금 하는 부분은 흐르는 시간을 칸에 붙인다."""
        names = [n for _, n in STRIP]
        if part not in names:
            self.step_strip.hide()
            self._part_now, self._part_dur = None, {}
            return
        finished = part == "완료"
        if elapsed is not None and not finished:
            if elapsed < self._part_start:                       # 새 작업이 시작됨
                self._part_now, self._part_dur = None, {}
            if part != self._part_now:
                if self._part_now is not None:
                    self._part_dur[self._part_now] = elapsed - self._part_start
                self._part_now, self._part_start = part, elapsed
        at = names.index(part)
        base = "padding: 5px 8px; border-radius: 8px; font-size: 14px; "                 # 로봇 옆에서 멀리 보므로 14px, 글자 대비 4.5:1 이상
        for i, (key, name) in enumerate(STRIP):
            c = self.step_chips[key]
            if i < at or finished:
                t = None if key == "done" else self._part_dur.get(name)
                c.setText(f"✓ {name}" + (f" {self._mmss(t)}" if t is not None else ""))
                c.setStyleSheet(base + "background: #D3EFE2; color: #0B5C37; font-weight: 700;" if key == "done"
                                else base + "background: #DDF3EA; color: #0B5C37;")
            elif i == at:
                c.setText(name + (f" {self._mmss(elapsed - self._part_start)}" if elapsed is not None else ""))
                c.setStyleSheet(base + f"background: {NAVY2}; color: #FFFFFF; font-weight: 700;")
            else:
                c.setText(name); c.setStyleSheet(base + "background: #EEF2F9; color: #4A5878;")
        self.step_strip.show()

    def _update_job(self, runs):
        """현재 작업 칸. runs = 작업 추적기의 snapshot()."""
        cur, last = (runs or {}).get("cur"), (runs or {}).get("last")
        if cur:
            self._job_was_running = True
            self.bar_progress.show()
            self.lbl_job.setText(cur["label"])                          # 부분 이름·시간은 진행 목록과 상단 띠가 보여 준다 (같은 글자를 여러 곳에 두지 않는다)
            self.lbl_job.setStyleSheet("")
            if cur["name"] != self._eta_name:
                self._start_eta(cur["name"])
            sec = int(cur["elapsed"]); txt = f"경과 {sec // 60:02d}:{sec % 60:02d}"
            rem = remaining_seconds(self._eta_profile, cur["num"], cur["phase_elapsed"]) if cur["num"] is not None else None
            if rem is not None:
                txt += f"  ·  남은 약 {int(rem) // 60:02d}:{int(rem) % 60:02d}"
            self._job_time_text = txt                                  # 상단 띠가 보여 준다
            self._update_steps(cur.get("part"), cur["elapsed"])
            if cur.get("part"):                                  # 통합 실행: 어느 부분을 하는 중인지 먼저 보여 준다
                pct = progress_percent(self._eta_profile, cur["num"], cur["phase_elapsed"])      # 단계 번호는 부분마다 다시 시작해 번호로는 못 셈: 지난 기록의 시간 비율로
                self.lbl_job_phase.setText(self._job_time_text)          # 과정·단계 글자는 맨 위 띠와 진행 목록이 보여 주므로 여기서는 시간을 크게
                self.bar_progress.setValue(pct or 0)
                self.lbl_job_time.setText(f"전체 {pct} %" if pct is not None else "")
            elif cur["num"] is not None:
                total = cur["total"] or (max(self._eta_profile) if self._eta_profile else 0)     # 이름에 전체 수가 없으면 지난 기록의 단계 수
                self.lbl_job_phase.setText(self._job_time_text)
                self.bar_progress.setValue(int(100 * cur["num"] / total) if total else 0)
            else:
                self.lbl_job_phase.setText(self._job_time_text)
                self.bar_progress.setValue(0)
            return
        self._update_steps("완료" if last and last.get("result") == "완료" and last.get("name") in ("full_process", "full_process2") else None)     # 방금 끝났으면 완료 칸까지 체크된 모습을 남긴다
        self.lbl_job.setStyleSheet("")
        self.lbl_job.setText("작업 없음")
        self.bar_progress.setValue(0); self.bar_progress.hide()
        self.lbl_job_time.setText("")
        if last:
            ago = int(time.time() - last["at"])
            when = f"{ago // 60}분 전" if ago >= 60 else f"{ago}초 전"
            self.lbl_job_phase.setText(f"마지막 작업: {korean(last['name'])} · {last['result']} ({when})"
                                       + self._today_text())
        else:
            self.lbl_job_phase.setText("지금 도는 작업이 없습니다" + self._today_text())
        self._eta_name = None
        if self._job_was_running:                            # 작업이 방금 끝났다: 업로드를 기다렸다가 최근 실행을 다시 읽는다
            self._job_was_running = False
            QTimer.singleShot(8000, self._load_recent)

    # ---------- 제어 ----------
    def _control_page(self):
        scroll = QScrollArea(); scroll.setWidgetResizable(True)
        scroll.setHorizontalScrollBarPolicy(Qt.ScrollBarAsNeeded)      # 창이 좁으면 가로로 밀어서 볼 수 있게 (예전에는 오른쪽이 잘렸다)
        inner = QWidget(); lay = QHBoxLayout(inner); lay.setContentsMargins(0, 0, 4, 0); lay.setSpacing(16)

        # 왼쪽: 방향 제어(조그). 버튼을 누르는 동안만 움직인다.
        jog, jl = paper(margins=(24, 18, 24, 18), spacing=6)
        jl.addWidget(label("방향 제어", "pageTitle"))
        jl.addWidget(label("버튼을 누르는 동안만 움직이고, 떼면 멈춥니다.", "pageHint", wrap=True))
        jl.addSpacing(6)
        self.jog_btns, self.jog_vals, self.task_vals = [], [], []
        sp = QHBoxLayout()
        self.lbl_jog_speed = label("", "head")
        self.slider = make_slider(JOG_SPEED_MIN, JOG_SPEED_MAX, JOG_SPEED_DEFAULT)
        self.slider.valueChanged.connect(lambda v: self.lbl_jog_speed.setText(f"조그 속도 {v}%"))
        self.lbl_jog_speed.setText(f"조그 속도 {JOG_SPEED_DEFAULT}%")
        sp.addWidget(self.lbl_jog_speed); sp.addSpacing(16); sp.addWidget(self.slider, 1)
        jl.addLayout(sp); jl.addSpacing(8)
        jl.addWidget(label("관절", "head"))
        jl.addLayout(self._jog_grid([f"J{i + 1}" for i in range(6)], "J", self.jog_vals))
        jl.addSpacing(8); jl.addWidget(h_rule()); jl.addSpacing(8)
        jl.addWidget(label("직교 (TCP 방향, mm)", "head"))
        jl.addLayout(self._jog_grid(list("XYZ"), "T", self.task_vals))
        jl.addStretch()
        lay.addWidget(jog, 1)
        self.jog_panel = jog

        # 오른쪽: 목표 이동. 숫자를 입력하고 Enter 또는 '이동 시작'으로만 움직인다 (끌어서 놓으면 바로 움직이는 슬라이더는 없앴다).
        mv, ml = paper(margins=(28, 20, 28, 20), spacing=8)
        ml.addWidget(label("목표 이동", "pageTitle"))
        ml.addWidget(label("숫자를 넣고 Enter 또는 ‘이동 시작’ · 관절은 도(°), 직선은 mm", "pageHint", wrap=True))
        self.cmb_move = SegChoice(["관절 (J1~J6)", "직선 (X, Y, Z)"])
        ml.addWidget(self.cmb_move)
        self.move_stack = QStackedWidget()
        self.move_stack.setStyleSheet("QStackedWidget, QStackedWidget > QWidget { background: transparent; }")
        self.edit_j = [QLineEdit("0") for _ in range(6)]
        self.edit_t = [QLineEdit("0") for _ in range(3)]
        for ed in self.edit_j + self.edit_t:
            v = QDoubleValidator(-9999, 9999, 2); v.setNotation(QDoubleValidator.StandardNotation)
            ed.setValidator(v); ed.setAlignment(Qt.AlignRight)
            ed.setMinimumWidth(90); ed.setMinimumHeight(36)
        for stack_page, edits, names in (
                (QWidget(), self.edit_j, [f"J{i + 1}" for i in range(6)]),
                (QWidget(), self.edit_t, ["X", "Y", "Z"])):
            g = QGridLayout(stack_page); g.setContentsMargins(0, 4, 0, 4); g.setHorizontalSpacing(10); g.setVerticalSpacing(8)
            per = 3                                              # 관절 6개는 3줄×2열, XYZ 는 한 줄 (세로로 길어 잘리던 것을 줄임)
            for i, (n, ed) in enumerate(zip(names, edits)):
                c = (i // per) * 2
                g.addWidget(label(n, "head"), i % per, c); g.addWidget(ed, i % per, c + 1)
                g.setColumnStretch(c + 1, 1)
            self.move_stack.addWidget(stack_page)
        self.cmb_move.currentIndexChanged.connect(self.move_stack.setCurrentIndex)
        self.cmb_move.currentIndexChanged.connect(lambda _i: (self._mark_clean(), self._auto_fill()))
        ml.addWidget(self.move_stack)
        sp2 = QHBoxLayout()
        self.lbl_move_speed = label("", "head")
        self.move_slider = make_slider(MOVE_SPEED_MIN, MOVE_SPEED_MAX, MOVE_SPEED_DEFAULT)
        self.move_slider.valueChanged.connect(lambda v: self.lbl_move_speed.setText(f"이동 속도 {v}%"))
        self.lbl_move_speed.setText(f"이동 속도 {MOVE_SPEED_DEFAULT}%")
        sp2.addWidget(self.lbl_move_speed); sp2.addSpacing(12); sp2.addWidget(self.move_slider, 1)
        ml.addSpacing(6); ml.addLayout(sp2); ml.addSpacing(6)
        row_b = QHBoxLayout()
        self.btn_goto = button("이동 시작", "go", tip="입력한 위치로 바로 이동합니다 (Enter 도 같음)")
        self.btn_goto.clicked.connect(self._go_to)
        row_b.addWidget(self.btn_goto)
        ml.addLayout(row_b)
        for ed in self.edit_j + self.edit_t:
            ed.returnPressed.connect(self.btn_goto.click)     # 숫자 입력 후 Enter 로 이동
            ed.textEdited.connect(self._mark_dirty)
            ed.textEdited.connect(lambda _t: self._relock_timer.isActive() and self._relock_timer.start(RELOCK_S * 1000))
        ml.addStretch()
        mv.setMinimumWidth(400)
        lay.addWidget(mv, 1)
        self.move_panel = mv
        scroll.setWidget(inner)
        return scroll

    def _jog_grid(self, names, kind, value_list):
        """이름, −, +, 현재값 한 묶음을 2열로 배치한다."""
        g = QGridLayout(); g.setHorizontalSpacing(28); g.setVerticalSpacing(6)
        for i, name in enumerate(names):
            row = QHBoxLayout(); row.setSpacing(8)
            n = label(name, "head"); n.setFixedWidth(26)
            minus, plus = button("−", name="jog"), button("+", name="jog")
            for _b in (minus, plus):
                _b.setStyleSheet("min-height: 38px; max-height: 38px; padding: 0 10px;")       # 작은 창에서도 Z 줄까지 보이게
            for b, d in ((minus, -1), (plus, +1)):
                b.pressed.connect(lambda k=kind, i=i, d=d: self._jog_press(k, i, d))
                b.released.connect(self._jog_release)
                self.jog_btns.append(b)
            val = label("--", "value"); val.setAlignment(Qt.AlignRight | Qt.AlignVCenter)
            val.setMinimumWidth(0)
            value_list.append(val)
            row.addWidget(n); row.addWidget(minus); row.addWidget(plus); row.addWidget(val, 1)
            g.addLayout(row, i // 2, i % 2)
        return g

    # ---------- 모니터링 ----------
    def _flow_panel(self):
        """어떤 토픽·서비스에서 데이터를 받아 어디에 쓰는지 보여 주는 표."""
        f, fl = paper(QGridLayout, margins=(20, 10, 20, 10))
        fl.setHorizontalSpacing(14); fl.setVerticalSpacing(0)
        self.flow_rows = {}
        self.lbl_flow_sum = QLabel("통신 상태를 기다리는 중"); self.lbl_flow_sum.setMinimumHeight(78)       # 한눈에 보는 결과 (정상 / 이상)
        self.lbl_flow_sum.setStyleSheet(self._chip_css(OFF_BG, MUTED))
        fl.addWidget(self.lbl_flow_sum, 0, 0, 1, 7); fl.setRowMinimumHeight(0, 82)
        fl.addWidget(h_rule(), 1, 0, 1, 7)
        for c, t in enumerate(("", "수신 대상", "종류", "주기", "마지막 수신", "시간 초과", "화면에서 쓰는 곳")):
            fl.addWidget(label(t, "cap"), 2, c)
        for i, (key, kind, name, use) in enumerate(SOURCES, start=3):
            led = Led()
            hz, age, fail = label("--", "value"), label("--", "value"), label("--", "value")
            for w in (hz, age, fail):
                w.setAlignment(Qt.AlignRight | Qt.AlignVCenter)
            fl.addWidget(led, i, 0)
            nm = label(name, "cap")
            fl.addWidget(nm, i, 1); fl.addWidget(label(kind, "cap"), i, 2)
            fl.addWidget(hz, i, 3); fl.addWidget(age, i, 4); fl.addWidget(fail, i, 5)
            fl.addWidget(label(use, "cap"), i, 6)
            fl.setRowMinimumHeight(i, 26)
            self.flow_rows[key] = (led, hz, age, fail, nm, use)
        fl.setColumnStretch(6, 1)
        return f

    @staticmethod
    def _chip_css(bg, fg):
        return f"background: {bg}; color: {fg}; border-radius: 12px; padding: 8px 16px; font-size: 20px; font-weight: 800;"

    def _comm_summary(self, sources):
        """통신 전체를 한 줄로: (글자, 정상 여부 True/False/None, 이상 항목 이름들). 화면에서 쓰지 않는 확인용 항목은 이상이어도 세지 않는다."""
        if not sources:
            return "수신 없음", None, []
        bad = []
        for s in sources:
            row = self.flow_rows.get(s["key"])
            if row is None or row[5].startswith("(") or s["key"] in EVENT_KEYS:       # 사건 때만 오는 토픽은 안 와도 정상
                continue
            if s["age"] is None or s["age"] >= 5.0:
                bad.append(row[5])
        total = sum(1 for s in sources if (r_ := self.flow_rows.get(s["key"])) is not None and not r_[5].startswith("(") and s["key"] not in EVENT_KEYS)
        if bad:
            return f"통신 이상 · {len(bad)}개 끊김", False, bad
        return f"통신 정상 · {total}개 모두 수신 중", True, []

    def _update_flow(self, sources):
        text, ok, bad = self._comm_summary(sources)
        if ok is not None:
            names = " · ".join(dict.fromkeys(bad[:4]))
            self.lbl_flow_sum.setText(text + (f"<br><span style='font-size:14px; font-weight:600'>{names}{' …' if len(bad) > 4 else ''}</span>" if bad else ""))
            self.lbl_flow_sum.setStyleSheet(self._chip_css("#DDF3EA", "#0B5C37") if ok else self._chip_css("#FBE3E4", "#A82A2F"))
        else:
            self.lbl_flow_sum.setText(text); self.lbl_flow_sum.setStyleSheet(self._chip_css(OFF_BG, MUTED))
        self._set_comm_chip(text, ok)
        for s in sources or []:
            row = self.flow_rows.get(s["key"])
            if row is None:
                continue
            led, hz, age, fail, nm, _use = row
            a = s["age"]
            good = a is not None and a < 5.0
            event = s["key"] in EVENT_KEYS and not good                                  # 사건형인데 최근에 안 옴: 정상이라 빨갛게 하지 않는다
            led.set_color(OFF if event else GREEN if good else RED)
            nm.setStyleSheet("" if good or event else f"color: {RED}; font-weight: 700;")          # 끊긴 줄은 이름을 빨갛게
            hz.setText("--" if s["hz"] is None else f"{s['hz']:.1f} Hz")
            age.setText(("일 생기면 옴" if event else "없음") if a is None else f"{a:.1f}초 전")
            fail.setText(str(s["fail"]) if s["fail"] else "0")

    def _set_comm_chip(self, text, ok):
        self.lbl_comm_chip.setText(text.replace("모두 수신 중", "수신 중") if ok is not None else "통신 --")
        self.lbl_comm_chip.setStyleSheet(self._chip_css("#DDF3EA", "#0B5C37") if ok else self._chip_css("#FBE3E4", "#A82A2F") if ok is False else self._chip_css(OFF_BG, MUTED))

    def _monitor_page(self):
        # 내용이 세로로 길어서(최소 높이 약 740) 그대로 두면 창이 그보다 작아지지 않는다 -> 스크롤 영역에 넣는다
        scroll = QScrollArea(); scroll.setWidgetResizable(True); scroll.setFrameShape(QFrame.NoFrame)
        scroll.setHorizontalScrollBarPolicy(Qt.ScrollBarAlwaysOff)
        scroll.setStyleSheet("QScrollArea, QScrollArea > QWidget > QWidget { background: transparent; } QScrollArea QFrame#paper { background: white; }")      # 카드(흰 바탕)까지 투명해지지 않게
        page = QWidget(); lay = QVBoxLayout(page); lay.setContentsMargins(0, 0, 0, 0); lay.setSpacing(16)
        g = QGridLayout(); g.setSpacing(16)
        self.plot_speed = TrendPlot("TCP 선속도", "mm/s", ymin=0, ymax=1000, decimals=0)
        self.plot_force = TrendPlot("TCP 외력", "N", ymin=0, ymax=FORCE_PLOT_MAX_N)
        self.plot_lat = TrendPlot("통신 지연", "ms", ymin=0, ymax=LATENCY_PLOT_MAX_MS)
        g.addWidget(self.plot_speed, 0, 0); g.addWidget(self.plot_force, 0, 1)
        self.plot_ext = TrendPlot("관절 외부 토크", "Nm", names=[f"J{i + 1}" for i in range(6)])
        self.plot_motor = TrendPlot("관절 모터 토크", "Nm", names=[f"J{i + 1}" for i in range(6)])      # /rt_topic 이 켜져 있을 때만 그려짐
        g.addWidget(self.plot_ext, 1, 0); g.addWidget(self.plot_motor, 1, 1)
        g.addWidget(self.plot_lat, 2, 0, 1, 2)                 # 통신 지연은 진단 줄에도 있어 맨 아래
        g.setRowStretch(0, 1); g.setRowStretch(1, 1); g.setRowStretch(2, 1)
        lay.addLayout(g, 1)

        # 통신이 건강한지 보는 진단 줄. 맨 위에 가로로 둔다. 연결·수신 주기(Hz)는 상단 띠에 있어 여기서는 뺀다
        f = QFrame(); f.setObjectName("paper")
        row_l = QHBoxLayout(f); row_l.setContentsMargins(18, 8, 18, 8); row_l.setSpacing(22)

        def cell(name, led=None, txt=None):
            c = QVBoxLayout(); c.setSpacing(2)
            c.addWidget(label(name, "cap"))
            h = QHBoxLayout(); h.setSpacing(6)
            if led is not None:
                h.addWidget(led)
            txt.setAlignment(Qt.AlignLeft | Qt.AlignVCenter); h.addWidget(txt); h.addStretch()
            c.addLayout(h); row_l.addLayout(c)

        def led_pair():
            return Led(), label("--", "value")

        self.lbl_comm_chip = QLabel("통신 --")                       # 통신 전체를 한 글자 묶음으로 (자세한 표는 '통신 상태' 탭)
        self.lbl_comm_chip.setStyleSheet(self._chip_css(OFF_BG, MUTED)); self.lbl_comm_chip.setToolTip("자세한 표는 ‘통신 상태’ 탭")
        row_l.addWidget(self.lbl_comm_chip)

        self.led_ros, self.t_ros = led_pair()
        self.led_ctrl, self.t_ctrl = led_pair()
        self.led_grip, self.t_grip = led_pair()
        self.led_limit, self.t_limit = led_pair()
        self.led_estop, self.t_estop = led_pair()
        self.led_coll, self.t_coll = led_pair()
        self.t_hz, self.t_lat, self.t_loss = label("--", "value"), label("--", "value"), label("--", "value")
        cell("ROS2 토픽", self.led_ros, self.t_ros)
        cell("컨트롤러", self.led_ctrl, self.t_ctrl)
        cell("그리퍼 통신", self.led_grip, self.t_grip)
        cell("지연", None, self.t_lat)
        cell("손실률", None, self.t_loss)
        cell("속도 제한", self.led_limit, self.t_limit)
        cell("비상정지", self.led_estop, self.t_estop)
        cell("충돌 감지", self.led_coll, self.t_coll)
        row_l.addStretch()
        self.status_panel = f
        lay.insertWidget(0, f)
        scroll.setWidget(page)
        self.monitor_tabs = QTabWidget()
        self.monitor_tabs.addTab(scroll, "운영")
        self.monitor_tabs.addTab(self._scrollable(self._flow_panel()), "통신 상태")    # 토픽·서비스 이름은 운영자가 볼 일이 아니라 따로 둔다
        return self.monitor_tabs

    # ---------- 알람·로그 ----------
    # ---------- 분석: 과거 데이터(실행 기록)와 알람·로그를 한 화면 안의 탭으로 ----------
    def _analysis_page(self):
        self.analysis_tabs = QTabWidget()
        self.analysis_tabs.addTab(self._scrollable(RunsPage()), "실행 기록")
        self.analysis_tabs.addTab(self._scrollable(TrendPage()), "추이")
        self.analysis_tabs.addTab(self._scrollable(CupWeightPage()), "무게 추정")
        self.analysis_tabs.addTab(self._scrollable(CupPourPage()), "붓는 양 추정")
        self.analysis_tabs.addTab(self._scrollable(CupAnglePage()), "붓는 각도 표")
        return self.analysis_tabs

    def _alarm_visible(self):
        return self.menu.currentRow() == PAGE_ALARM

    def _log_page(self):
        f, lay = paper(margins=(24, 18, 24, 18), spacing=10)
        top = QHBoxLayout()
        top.addWidget(label("알람·로그", "pageTitle")); top.addStretch()
        top.addWidget(label("보기", "cap")); top.addSpacing(8)
        self.cmb_filter = QComboBox(); self.cmb_filter.addItems(FILTERS)
        self.cmb_filter.currentIndexChanged.connect(self._render_log)
        top.addWidget(self.cmb_filter)
        lay.addLayout(top)
        self.log_view = QTextEdit(); self.log_view.setReadOnly(True)
        lay.addWidget(self.log_view, 1)
        return f

    # ---------- 설정 ----------
    # ---------- 제어 바 (비상정지는 항상 보이고, 잠금과 무관하게 눌린다) ----------
    def _control_bar(self):
        f = QFrame(); f.setObjectName("ctrlbar")
        lay = QHBoxLayout(f); lay.setContentsMargins(18, 12, 18, 12); lay.setSpacing(10)
        self.btn_lock = button("잠금 해제", name="lock", tip="제어 버튼을 쓰려면 먼저 잠금을 푸세요")
        self.btn_lock.setCheckable(True); self.btn_lock.toggled.connect(self._on_lock)
        self.btn_manual = button("수동", "seg", "segL"); self.btn_auto = button("자동", "seg", "segR")
        grp = QButtonGroup(self)
        for b, m in ((self.btn_manual, "MANUAL"), (self.btn_auto, "AUTO")):
            b.setCheckable(True); grp.addButton(b)
            b.clicked.connect(lambda _=False, mode=m: self._command(lambda: self.req_mode.emit(mode)))
        self.btn_servo = button("서보 켜기")
        self.btn_servo_off = button("서보 끄기", tip="서보를 끄고 브레이크를 겁니다. 대기 상태에서만 누를 수 있고, 다시 움직이려면 ‘서보 켜기’를 누르세요")
        self.btn_pause = button("일시정지", "warn")
        self.btn_resume = button("재개", "go")
        self.btn_stop = button("정지", tip="지금 하던 동작만 멈춥니다. 도는 작업(labper)이 있으면 그 작업도 함께 끄세요")
        self.btn_home = button("홈 위치로", "outline", tip="잠금을 풀고 자동 모드의 대기 상태일 때 누를 수 있습니다")
        self.btn_estop = button("비상정지", "danger", "estop",
                                tip="소프트웨어 정지입니다. 물리 비상정지 스위치를 대신하지 않습니다. 도는 작업이 다음 명령을 보내면 다시 움직일 수 있어 그 작업도 함께 끄세요")
        self.btn_servo.clicked.connect(lambda: self._command(self.req_servo.emit))
        self.btn_servo_off.clicked.connect(self._confirm_servo_off)
        self.btn_pause.clicked.connect(lambda: self._command(self.req_pause.emit))
        self.btn_resume.clicked.connect(lambda: self._command(self.req_resume.emit))
        self.btn_stop.clicked.connect(lambda: self._command(self.req_stop.emit))
        self.btn_home.clicked.connect(self._confirm_home)
        self.btn_estop.clicked.connect(self._estop_clicked)
        lay.addWidget(self.btn_lock); lay.addSpacing(8)
        lay.addWidget(self.btn_manual); lay.addWidget(self.btn_auto); lay.addSpacing(8)
        for b in (self.btn_servo, self.btn_servo_off, self.btn_pause, self.btn_resume, self.btn_stop):
            lay.addWidget(b)
        lay.addStretch(); lay.addWidget(self.btn_home); lay.addSpacing(8); lay.addWidget(self.btn_estop)
        return f

    # ================= 제어 동작 =================
    def _command(self, emit):
        self._relock_timer.start(RELOCK_S * 1000)       # 조작할 때마다 자동 잠금 시간을 늘린다
        emit()

    def _confirm(self, title, text, ok_text):
        box = QMessageBox(self)
        box.setWindowTitle(title); box.setText(text)
        go = box.addButton(ok_text, QMessageBox.AcceptRole)
        cancel = box.addButton("취소", QMessageBox.RejectRole)
        box.setDefaultButton(cancel)
        box.exec_()
        return box.clickedButton() is go

    def _on_cmd_busy(self, busy):
        self._cmd_busy = busy
        self._update_controls()

    def _confirm_servo_off(self):
        if self._confirm("서보 끄기", "서보를 끄고 브레이크를 겁니다.\n다시 움직이려면 ‘서보 켜기’를 눌러야 합니다.", "서보 끄기"):
            self._command(self.req_servo_off.emit)

    def _confirm_home(self):
        if self._confirm("홈 위치로 이동", "로봇이 홈 위치로 움직입니다.\n주변에 사람이나 장애물이 없는지 확인하세요.", "이동"):
            self._command(lambda: self.req_home.emit(self.move_slider.value()))

    def _estop_clicked(self):
        self._jog_release()
        if self._soft_estop:                 # 소프트웨어 정지 표시만 풀면 된다 (로봇은 이미 STANDBY)
            self._soft_estop = False
            self.add_log("INFO", "비상정지 해제 (표시)")
            if self._last:
                self._apply_state(self._last["state"])
        elif self._state == "EMERGENCY_STOP":
            self.req_estop_reset.emit()
        elif self._last and self._last["state"] in RELEASABLE:     # 비상정지로 서보가 꺼졌거나 안전 정지: 이 버튼이 '비상정지 해제' (서보 켜기)
            self.add_log("INFO", "비상정지 해제: 서보 켜기")
            self._command(self.req_servo.emit)
        else:
            self._soft_estop = True
            self.req_estop.emit()
            if self.task.running(time.monotonic()):      # 도는 작업이 다음 명령으로 다시 움직이지 않게 함께 끝낸다
                self._task_stop()
            self._apply_state("EMERGENCY_STOP")

    def _on_lock(self, unlocked):
        self._locked = not unlocked
        self.btn_lock.setText("다시 잠그기" if unlocked else "잠금 해제")
        if unlocked:
            self._relock_timer.start(RELOCK_S * 1000)
            self.add_log("INFO", "제어 잠금 해제")
        else:
            self._relock_timer.stop()
            self._jog_release()
            self.add_log("INFO", "제어 잠김")
        self._update_controls()

    def _jog_press(self, kind, idx, direction):
        self._jogging = (kind, idx, direction)
        self._send_jog()
        self._jog_timer.start(JOG_REFRESH_MS)
        self._update_controls()

    def _send_jog(self):
        if self._jogging:
            self._relock_timer.start(RELOCK_S * 1000)
            kind, idx, d = self._jogging
            (self.req_jog if kind == "J" else self.req_jog_task).emit(idx, d, self.slider.value())

    def _jog_release(self):
        if self._jogging:
            self._jogging = None
            self._jog_timer.stop()
            self.req_jog_stop.emit()
            self._update_controls()

    def _mark_clean(self):
        self._dirty = False
        self._need_fill = True

    def _mark_dirty(self, _t=None):
        self._dirty = True

    def _auto_fill(self):
        """입력칸을 로봇의 현재 값으로 계속 맞춘다. 사용자가 고치기 시작하면 멈춘다."""
        if not self._need_fill or self._dirty or not self._last:
            return
        if self._move_sent_at is not None:
            # 이동을 보낸 직후에는 아직 옛 위치다. 움직였다가 멈추면(또는 3초 안에 안 움직이면) 채운다
            done = self._seen_moving and self._state == "STANDBY"
            if not done and time.monotonic() - self._move_sent_at < 3.0:
                return
            self._move_sent_at = None
        elif self._state not in ("STANDBY", "NO_DATA", "SAFE_OFF", "SAFE_OFF2"):
            return
        edits = self.edit_j + self.edit_t
        if any(ed.hasFocus() for ed in edits):
            return
        if self.cmb_move.currentIndex() == 1 and not any(self._last["tcp"][:3]):
            return                                      # TCP 값을 아직 못 받았다
        self._fill_current()

    def _fill_current(self):
        self._dirty = False
        self._need_fill = False
        if not self._last:
            return
        vals = self._last["joints"] if self.cmb_move.currentIndex() == 0 else self._last["tcp"][:3]
        for ed, v in zip(self.edit_j if self.cmb_move.currentIndex() == 0 else self.edit_t, vals):
            ed.setText(f"{v:.1f}")

    def _go_to(self):
        use_joint = self.cmb_move.currentIndex() == 0
        edits = self.edit_j if use_joint else self.edit_t
        try:
            vals = [float(e.text().replace(",", ".")) for e in edits]
        except ValueError:
            self.add_log("WARN", "입력칸에 숫자가 아닌 값이 있습니다")
            return
        if use_joint:
            for i, v in enumerate(vals):
                if abs(v) > JOINT_LIMITS[i]:
                    self.add_log("WARN", f"J{i + 1} 입력값이 가동 범위(±{JOINT_LIMITS[i]}°)를 벗어났습니다")
                    return
        pct = self.move_slider.value()
        self._dirty = False
        self._need_fill = True                  # 이동이 끝나 값이 안정되면 입력칸을 새 위치로 한 번 채운다
        self._move_sent_at, self._seen_moving = time.monotonic(), False
        if use_joint:
            self._command(lambda: self.req_move_joint.emit(vals, pct))
        else:
            self._command(lambda: self.req_move_linear.emit(vals[0], vals[1], vals[2], pct))

    def _update_controls(self):
        """잠금, 모드, 로봇 상태에 따라 누를 수 있는 버튼만 켠다. 비상정지는 항상 켜 둔다."""
        st = self._state
        ok = not self._locked and st not in (None, "NO_DATA")
        idle = st == "STANDBY"
        busy = self.task.running(time.monotonic())      # 작업이 도는 동안에는 손으로 움직이는 버튼을 막는다
        can_move = ok and idle and not busy and (self._mode == "AUTO" or not MOVE_REQUIRES_AUTO)
        real_stopped = bool(self._last and self._last["state"] in RELEASABLE)
        self.btn_estop.setEnabled(True)                        # 정지도 해제(서보 켜기)도 잠금과 상관없이 늘 누를 수 있다 (사용자 12-17: 비상정지면 풀 수 있어야 함)
        wait = self._cmd_busy                                   # 보낸 명령의 답이 올 때까지 다른 명령 버튼은 막는다 (연타로 같은 명령이 겹치지 않게)
        self.btn_servo.setEnabled(ok and not wait and st in ("SAFE_OFF", "SAFE_OFF2", "SAFE_STOP", "SAFE_STOP2"))
        self.btn_servo_off.setEnabled(ok and not wait and st == "STANDBY" and not busy)
        self.btn_pause.setEnabled(ok and not wait and st == "MOVING")
        self.btn_resume.setEnabled(ok and not wait and st == "PAUSED")
        self.btn_stop.setEnabled(ok and not wait and st in ("MOVING", "PAUSED"))
        self.btn_home.setEnabled(can_move and not wait)
        self.btn_goto.setEnabled(can_move and not wait)
        self._can_move_ui = can_move
        for b in (self.btn_manual, self.btn_auto):
            b.setEnabled(ok and not wait and st not in ("MOVING", "PAUSED"))
        # 모드에 맞는 화면만 보인다: 수동 = 방향 제어, 자동 = 목표 이동 (모드를 아직 모르면 둘 다)
        self.jog_panel.setVisible(not JOG_REQUIRES_MANUAL or self._mode in (None, "MANUAL"))
        self.move_panel.setVisible(not MOVE_REQUIRES_AUTO or self._mode in (None, "AUTO"))
        jog_ok = ok and not busy and (self._mode == "MANUAL" or not JOG_REQUIRES_MANUAL) and (idle or self._jogging is not None)
        for b in self.jog_btns:
            b.setEnabled(jog_ok)
        self.slider.setEnabled(ok)
        self.move_slider.setEnabled(ok)
        active = st == "EMERGENCY_STOP" or real_stopped
        self.btn_estop.setText("비상정지 해제" if active else "비상정지")
        self.btn_estop.setProperty("active", "true" if active else "false")
        self.btn_estop.style().unpolish(self.btn_estop); self.btn_estop.style().polish(self.btn_estop)
        self._update_task()

    # ================= 로그 =================
    def add_log(self, level, msg, kind="event"):
        lines = self.collapser.add(msg, time.monotonic()) if level == "WARN" and kind == "event" else [msg]
        for line in lines:
            tail = self._context() if level != "INFO" and kind == "event" and line == msg else ""
            self._write_log(level, line + tail, kind)

    def _context(self):
        d = self._last or {}
        cur = (d.get("runs") or {}).get("cur")
        return alarm_text.context(self._job_lines(cur) if cur else None, state_style(self._state)[0], d.get("mode", "MANUAL"))

    def _write_log(self, level, msg, kind):
        ts = datetime.now().strftime("%H:%M:%S")
        self._logs.append((ts, level, kind, msg))
        del self._logs[:-1000]
        tag = "› " if kind == "command" else ""
        lvl = "" if level == "INFO" else f"[{LEVEL_KO.get(level, level)}] "
        self.log_mini.appendPlainText(f"{ts}  {lvl}{tag}{msg}")
        if kind == "step":
            m = re.search(r"받는 병 약 (\d+) g \((.+?)\)", msg)
            if m:
                self.lbl_weight.setText(f"받는 병 약 {m.group(1)} g  ·  {m.group(2)}"); self.lbl_weight.show()
            elif msg.startswith("작업 시작"):
                self.lbl_weight.hide()                           # 새 작업이면 지난 무게는 지움
        if kind == "step" or level != "INFO":                    # 대시보드 큰 로그: 진행 과정·무게와 경고·오류만 (안내성 줄은 뺌)
            self.log_run.appendPlainText(f"{ts}  {lvl}{msg}")
        if self._matches(level, kind):
            self.log_view.append(self._html(ts, level, kind, msg))
        self.logfile.write(level, kind, msg)
        if level == "ERROR":
            self.lbl_banner.setText(f"● {ts}  {self._banner_text(msg)}")         # 당시 상황([작업: … | 로봇: …])·긴 출력은 로그에 있다
            self.alarm_banner.show()
            self._banner_still = self._banner_check(msg)
            self._alarm_count += 1
            self.lbl_d_alarm.setText(f"{self._alarm_count}건")
            self.lbl_d_alarm.setStyleSheet(f"color: {RED}; font-weight: 700;")
        if level == "ERROR" and not self._alarm_visible():
            self._alarm_unseen += 1
            self._update_nav_badge()

    @staticmethod
    def _banner_text(msg):
        """맨 위 알람 줄에 띄울 짧은 문구 (프로젝트 규칙: 화면은 짧게). '작업 오류: 로봇 출력 여러 줄' 은 '작업 오류' 만 보이고
        자세한 것은 로그에 남는다. 로봇이 멈췄는지 확인 못 했다는 말만은 안전 때문에 '비상정지를 누르세요' 로 알린다."""
        if msg.startswith(("작업 오류: ", "작업 중단: ")):
            head = msg.split(": ", 1)[0]
            return f"{head} · 비상정지를 누르세요" if "정지를 확인하지 못함" in msg else head
        return msg.split(" [작업:")[0]

    def _banner_check(self, msg):
        """맨 위 알람 줄이 아직 유효한지 알려 주는 함수를 만든다. 원인이 풀리면 False 가 되어 줄이 저절로 사라진다.
        지금 상태로 알 수 있는 것(충돌·정지·수신 끊김·복구 대기)은 그 상태가 풀릴 때까지, 한 번 일어나고 끝나는 일은 10초만 보인다."""
        if msg.startswith("충돌 감지"):
            return lambda: self._collision
        if msg.startswith("상태: "):
            return lambda: self._state in ALARM_STATES
        if msg.startswith("작업이 멈춰 복구를 기다립니다"):
            return lambda: self.task.waiting(time.monotonic())
        until = time.monotonic() + BANNER_ONCE_S
        return lambda: time.monotonic() < until

    def _refresh_banner(self):
        if self.alarm_banner.isVisible() and self._banner_still is not None and not self._banner_still():
            self.alarm_banner.hide()
            self._banner_still = None

    def _matches(self, level, kind):
        f = self.cmb_filter.currentText()
        return f == "전체" or (f == "명령 이력" and kind == "command") or (f == "진행 과정" and kind == "step") or f == LEVEL_KO.get(level)

    def _html(self, ts, level, kind, msg):
        weight = "700" if level == "ERROR" else "400"
        tag = "› " if kind == "command" else ""
        return (f'<span style="color:{LOG_COLOR[level]};font-weight:{weight}">'
                f'{ts}&nbsp;&nbsp;{"" if level == "INFO" else "[" + LEVEL_KO.get(level, level) + "]&nbsp;"}{tag}{html.escape(msg)}</span>')

    def _render_log(self):
        self.log_view.clear()
        for ts, level, kind, msg in self._logs:
            if self._matches(level, kind):
                self.log_view.append(self._html(ts, level, kind, msg))

    def _on_page(self, row):
        self.pages.setCurrentIndex(row)
        if self._alarm_visible():
            self._alarm_unseen = 0
            self._update_nav_badge()

    def _update_nav_badge(self):
        item = self.menu.item(PAGE_ALARM)
        n = self._alarm_unseen
        item.setText("알람")
        item.setData(Qt.UserRole, n)                              # 숫자는 _NavDelegate 가 빨간 배지로 그린다
        self.menu.viewport().update()

    # ================= 워커 =================
    def _start_worker(self):
        self.worker_thread = QThread(self)
        self.worker = RobotWorker()
        self.worker.moveToThread(self.worker_thread)
        self.worker_thread.started.connect(self.worker.start_polling)
        self.worker_thread.finished.connect(self.worker.stop_polling)
        self.worker.data_received.connect(self._on_data)
        self.worker.task_status.connect(self._on_task_status)
        self.worker.connection_changed.connect(self._on_conn)
        self.worker.busy.connect(self._on_cmd_busy)
        self.worker.log.connect(lambda level, kind, msg: self.add_log(level, msg, kind))
        for sig, slot in ((self.req_pause, "pause"), (self.req_resume, "resume"), (self.req_stop, "stop"),
                          (self.req_servo, "servo_on"), (self.req_servo_off, "servo_off"), (self.req_estop, "estop"),
                          (self.req_estop_reset, "reset_estop"), (self.req_mode, "set_mode"),
                          (self.req_home, "go_home"), (self.req_jog, "jog"),
                          (self.req_jog_task, "jog_task"), (self.req_jog_stop, "jog_stop"),
                          (self.req_move_joint, "move_joint"), (self.req_move_linear, "move_linear"),
                          (self.req_task, "send_task")):
            sig.connect(getattr(self.worker, slot))
        self.worker_thread.start()

    def _start_gripper(self):
        """RG2 폭·동작 여부를 ROS 토픽(/dsr01/gripper_joint_states)에서 받는다. 그리퍼 컨트롤러에 직접 접속하지 않는다."""
        self._grip_prev = None             # (연결, 잡음) 이전 값. 바뀔 때만 로그에 남긴다
        self.worker.gripper.connect(self._on_gripper)

    def _on_gripper(self, r):
        ok, gripped = r["ok"], r["gripped"]
        self._set_led(self.led_grip, self.t_grip, ok, "연결됨", "끊김")
        if ok:
            self.lbl_gw.setText(f"{r['width']:.1f} mm")
            text = "동작 중" if r["busy"] else ("물체 잡음" if gripped else "빈손" if gripped is False else "정지")      # 토픽에는 '잡음' 상태가 없어 gripped 는 None
            self.lbl_gs.setText(text)
            self.lbl_gs.setStyleSheet(f"color: {GREEN if gripped else INK}; font-weight: 700;")
        else:
            self.lbl_gw.setText("--"); self.lbl_gs.setText("연결 안 됨"); self.lbl_gs.setStyleSheet(f"color: {RED}; font-weight: 700;")
        cur = (ok, gripped if ok else None)
        if cur != self._grip_prev:
            if self._grip_prev is None or cur[0] != self._grip_prev[0]:
                if ok:
                    self.add_log("INFO", "그리퍼(RG2) 연결됨")
                else:
                    self.add_log("WARN", f"그리퍼(RG2) 읽기 실패: {r['error']}")
            elif ok and gripped is not None:
                self.add_log("INFO", "그리퍼: 물체를 잡음" if gripped else "그리퍼: 물체를 놓음")
            self._grip_prev = cur

    def _set_dot(self, danger):
        c = "#9E0F16" if danger else "#22C55E"
        self.lbl_dot.setStyleSheet(f"background: {c}; border: 3px solid #FFFFFF; border-radius: 13px;")
        self.lbl_dot.setToolTip("위험" if danger else "정상")

    def _update_dot(self):
        """위험: 비상정지·안전 정지·수신 끊김(ALARM_STATES) 이거나 충돌이 감지됨. 그 밖에는 초록."""
        self._set_dot(self._state in ALARM_STATES or self._collision)

    def _set_conn_style(self, ok):
        # 상단 띠 배경이 짙은 회색이라 대시보드보다 밝은 초록/빨강을 쓴다
        self.conn.setStyleSheet(f"color: {BAND_GREEN if ok else BAND_RED}; font-weight: 700;")

    def _on_conn(self, ok):
        self.conn.setText("● 로봇 연결됨" if ok else "● 로봇 연결 끊김")
        self._set_conn_style(ok)

    def _apply_state(self, key):
        """상태가 바뀔 때만 띠 색과 문구를 갈아 끼운다."""
        prev, self._state = self._state, key
        name, bg, fg = state_style(key)
        self.band.setStyleSheet(band_qss(bg, fg))
        self.lbl_state.setText(name)
        self.lbl_sub.setText(STATE_HINT.get(key, "M0609"))
        self._update_dot()
        stale = key == "NO_DATA"
        self._on_conn(not stale)
        if stale:
            self.led_d_conn.set_color(RED)
        self.readout.setEnabled(not stale)
        self.status_panel.setEnabled(not stale)
        if stale:
            self._jog_release()
            for led, txt in ((self.led_ros, self.t_ros), (self.led_ctrl, self.t_ctrl), (self.led_grip, self.t_grip),
                             (self.led_estop, self.t_estop), (self.led_coll, self.t_coll), (self.led_limit, self.t_limit)):
                led.set_color(OFF); txt.setText("--"); txt.setStyleSheet("")
        if prev is not None:
            level = "ERROR" if key in ALARM_STATES else ("WARN" if key == "PAUSED" else "INFO")
            if stale:                                           # 왜 끊겼는지와 언제 돌아왔는지를 남긴다
                self._lost_at = time.monotonic()
                why = getattr(getattr(self, "worker", None), "rx_reason", "") or "원인 확인 안 됨"
                self.add_log(level, f"상태: {name} - {why}")
            else:
                if self._lost_at is not None:
                    self.add_log("INFO", f"수신 복구 ({time.monotonic() - self._lost_at:.0f}초 끊김)")
                    self._lost_at = None
                self.add_log(level, f"상태: {name}")
        self._update_controls()

    @staticmethod
    def _job_lines(cur):
        """도는 작업 -> (제목, 설명). 예: ("전체 과정 · 뚜껑 열기", "뚜껑 열고 내려놓기")"""
        title = cur["label"] + (f" · {cur['part']}" if cur.get("part") else "")
        if cur.get("part"):
            detail = (f"{cur['step']}단계  " if cur.get("step") else "") + cur["text"]
        elif cur["num"] is not None:
            detail = f"{cur['num']}" + (f"/{cur['total']}" if cur["total"] else "") + f"단계  {cur['text']}"
        else:
            detail = cur["text"]
        return title, detail

    def _refresh_band(self, key, cur):
        """맨 위 띠: 작업이 도는 중이고 로봇이 정상이면 '대기' 대신 지금 하는 작업을 크게 보여 준다.
        작업 사이사이에 컨트롤러가 잠깐 대기라고 답해도 작업이 도는 동안은 작업이 보인다. 정지·알람 상태는 그대로 우선한다."""
        if cur and key in ("STANDBY", "MOVING", "PAUSED"):
            main, sub = self._job_lines(cur)                          # 맨 위에는 어떤 과정의 어느 단계인지를 크게 (대시보드 카드는 같은 글자를 안 쓴다)
            if key == "PAUSED":
                main += " (일시정지)"
            sub = sub or "실행 중"
        else:
            main, sub = state_style(key)[0], self.lbl_sub.text() if not cur else STATE_HINT.get(key, "M0609")
            if cur and key not in ("STANDBY", "MOVING", "PAUSED") and not self._collision:
                title, detail = self._job_lines(cur)
                sub = f"{title}: {detail}"                       # 정지 중에도 어느 작업이 멈췄는지 알려 준다
        if self.task.waiting(time.monotonic()) and key.startswith("SAFE_"):       # 도는 작업이 있으면 그쪽에서 복구한다
            sub = "작업이 멈춤 · 확인 후 대시보드의 ‘복구하고 이어서’를 누르세요"
        if self.lbl_state.text() != main:
            self.lbl_state.setText(main)
        if self.lbl_sub.text() != sub:
            self.lbl_sub.setText(sub)

    def _set_led(self, led, txt, good, good_text, bad_text):
        led.set_color(GREEN if good else RED)
        txt.setText(good_text if good else bad_text)
        txt.setStyleSheet(f"color: {GREEN if good else RED}; font-weight: 700;")

    def _update_speed_mode(self, mode):
        """속도 제한 칸. mode = "NORMAL" / "REDUCED" / None(아직 모름). 바뀌는 순간만 로그에 남긴다."""
        if mode is None:
            self.led_limit.set_color(OFF); self.t_limit.setText("--"); self.t_limit.setStyleSheet("")
            return
        reduced = mode == "REDUCED"
        self._set_led(self.led_limit, self.t_limit, not reduced, "일반 속도", "감속 중")
        if mode != self._speed_mode:
            if reduced:
                self.add_log("WARN", "속도 제한: 로봇이 감속 모드입니다")
            elif self._speed_mode == "REDUCED":
                self.add_log("INFO", "속도 제한 해제: 일반 속도")
            self._speed_mode = mode

    def _on_data(self, d):
        now = time.monotonic()
        self._last, self._last_rx = d, now
        key = "PAUSED" if d.get("paused") and d["state"] == "MOVING" else d["state"]
        if self._soft_estop:
            if key in ("STANDBY", "MOVING", "PAUSED"):
                key = "EMERGENCY_STOP"       # 정지 요청 뒤에도 컨트롤러는 STANDBY 라고 답한다 -> 해제할 때까지 정지로 보인다
            else:
                self._soft_estop = False     # 안전 정지·서보 꺼짐 등 실제 상태가 있으면 그것을 따른다
        if key != self._state:
            self._apply_state(key)
        if key == "MOVING":
            self._seen_moving = True
        self._auto_fill()

        mode = d.get("mode", "MANUAL")
        if mode != self._mode:
            self._mode = mode
            (self.btn_auto if mode == "AUTO" else self.btn_manual).setChecked(True)
            self._update_controls()
        self.lbl_mode.setText("자동" if mode == "AUTO" else "수동")

        # 충돌 감지: 새로 감지되는 순간 한 번만 알람으로 남긴다
        coll = bool(d.get("collision"))
        if coll and not self._collision:
            self.add_log("ERROR", "충돌 감지")
        self._collision = coll
        self._update_dot()
        self.lbl_sub.setText("충돌 감지 · 잠금을 풀고 ‘서보 켜기’로 복구하세요" if coll and key.startswith("SAFE_STOP")
                             else STATE_HINT.get(key, "M0609"))

        self._refresh_band(key, (d.get("runs") or {}).get("cur"))

        # 대시보드
        for lbl, v in zip(self.lbl_tcp, d["tcp"]):
            lbl.setText(f"{v:+.1f}")
        self.lbl_speed.setText("--" if d["tcp_speed"] is None else f"{d['tcp_speed']:.0f} mm/s")
        self.lbl_ang.setText("--" if d["ang_speed"] is None else f"{d['ang_speed']:.1f} °/s")
        prog = d.get("progress")
        runs = d.get("runs")
        self._update_job(runs)
        if not (runs or {}).get("cur") and prog is not None:      # 돌고 있는 작업은 없지만 HMI 에서 보낸 이동이 있을 때
            self.bar_progress.setValue(int(prog))
            self.lbl_job_phase.setText("이동 완료" if prog >= 100 else f"HMI 이동 중 {prog:.0f}%")
        f3 = d.get("force")
        self.lbl_force.setText("--" if not f3 else f"{(f3[0] ** 2 + f3[1] ** 2 + f3[2] ** 2) ** 0.5:.1f} N")
        ctrl = (d.get("link") or {}).get("controller")
        self.lbl_d_conn.setText("연결됨" if ctrl else "끊김")
        self.lbl_d_conn.setStyleSheet(f"color: {GREEN if ctrl else RED}; font-weight: 700;")
        self.led_d_conn.set_color(GREEN if ctrl else RED)
        self.lbl_d_coll.setText("감지" if coll else "정상")
        self.lbl_d_coll.setStyleSheet(f"color: {RED if coll else GREEN}; font-weight: 700;")
        self.led_d_coll.set_color(RED if coll else GREEN)

        # 제어 페이지의 현재값
        for lbl, v in zip(self.jog_vals, d["joints"]):
            lbl.setText(f"{v:+.1f}°")
        for lbl, v in zip(self.task_vals, d["tcp"][:3]):
            lbl.setText(f"{v:+.0f}")

        # 통신: 모두 컨트롤러와 실제로 주고받은 값이다 (상태 조회 왕복 시간, 조회 시간 초과 비율, 토픽 수신 횟수)
        lat, loss, hz = d.get("latency_ms"), d.get("loss_pct"), d.get("topic_hz")
        link = d.get("link", {})
        self._set_led(self.led_ros, self.t_ros, link.get("ros2"), "연결됨", "끊김")
        self._set_led(self.led_ctrl, self.t_ctrl, link.get("controller"), "연결됨", "끊김")
        self.t_lat.setText("--" if lat is None else f"{lat:.1f} ms")
        self.t_loss.setText("--" if loss is None else f"{loss:.1f} %")
        hz_txt = "-- Hz" if hz is None else f"{hz:.0f} Hz"
        self.lbl_rate.setText(hz_txt); self.t_hz.setText(hz_txt)

        self._update_flow(d.get("sources"))

        # 안전
        self._set_led(self.led_estop, self.t_estop, key != "EMERGENCY_STOP", "정상", "발동")
        self._set_led(self.led_coll, self.t_coll, not coll, "정상", "감지")
        self._update_speed_mode(d.get("speed_mode"))

        # 그래프: 값이 있을 때만 그린다
        if d["force"] is not None:
            self.plot_force.push((sum(v * v for v in d["force"])) ** 0.5)
        if d.get("ext_torque") is not None:
            for i, v in enumerate(d["ext_torque"]):
                self.plot_ext.push(v, i)
        if d.get("motor_torque") is not None:
            for i, v in enumerate(d["motor_torque"]):
                self.plot_motor.push(v, i)
        if d["tcp_speed"] is not None:
            self.plot_speed.push(d["tcp_speed"])
        if lat is not None:
            self.plot_lat.push(lat)

    def _on_tick(self):
        for line in self.collapser.flush(time.monotonic()):
            self._write_log("WARN", line, "event")
        self.clock.setText(datetime.now().strftime("%H:%M:%S"))
        self.lbl_rate.setVisible(self._state != "NO_DATA")          # 데이터가 없을 때 "-- Hz" 는 보이지 않는다
        self._refresh_banner()
        self._update_task()                                      # 실행 노드 상태가 끊기면 버튼을 끈다
        if self.logfile.error != self._log_error_shown:
            self._log_error_shown = self.logfile.error
            if self._log_error_shown:
                self.add_log("WARN", self._log_error_shown)
        if (self._last_rx is not None and self._state != "NO_DATA"
                and time.monotonic() - self._last_rx > RX_TIMEOUT):
            self._apply_state("NO_DATA")

    def closeEvent(self, e):
        # 워커 스레드의 이벤트 루프가 살아 있을 때 정리 슬롯을 실행해 끝날 때까지 기다린다
        # (동작 정지 -> 노드 정리). 스레드를 먼저 끝내면 정지 명령이 나가지 않는다.
        if self.worker_thread.isRunning():
            QMetaObject.invokeMethod(self.worker, "shutdown", Qt.BlockingQueuedConnection)
        self.worker_thread.quit()
        if not self.worker_thread.wait(2000):
            self.worker_thread.terminate()
            self.worker_thread.wait(500)
        for line in self.collapser.flush_all():
            self._write_log("WARN", line, "event")
        self.logfile.upload(self._store(), timeout=8)          # 마지막 줄까지 올리고 닫는다 (실패해도 파일은 남음)
        super().closeEvent(e)


if __name__ == "__main__":
    app = QApplication(sys.argv)
    win = MainWindow()
    win.show()
    # 터미널의 Ctrl+C / kill(SIGTERM) 도 창 닫기와 같은 정리 절차를 거치게 한다
    signal.signal(signal.SIGINT, lambda *_: win.close())
    signal.signal(signal.SIGTERM, lambda *_: win.close())
    _sig_timer = QTimer(); _sig_timer.start(200); _sig_timer.timeout.connect(lambda: None)  # 파이썬이 시그널을 처리할 틈
    sys.exit(app.exec_())
