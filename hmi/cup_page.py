"""'컵 붓기' 화면: 컵으로 붓기(cup_pour)를 한 실행들과 단계별 기록을 본다. 읽기 전용이다.
데이터: cup_store.py (PostgreSQL 이 되면 모든 PC 의 기록, 아니면 이 PC 의 CSV). 읽는 일은 느릴 수 있어 별도 스레드에서 한다."""
from PyQt5.QtCore import Qt
from PyQt5.QtGui import QColor
from PyQt5.QtWidgets import (QAbstractItemView, QFrame, QHBoxLayout, QHeaderView, QLabel, QPushButton, QTableWidget,
                             QTableWidgetItem, QVBoxLayout)

import cup_store
from runs_page import Job
from theme import INK, MUTED, RED

RUN_COLS = ["실행", "PC", "목표(g)", "붓기 횟수", "나온 양 합(g)", "저울 마지막(g)", "가장 깊은 각도", "안전장치·미끄러짐"]
STEP_COLS = ["단계", "컵 붓기 전(g)", "추천(deg)", "예상 양(g)", "실제 각도", "저울 총(g)", "나온 양(g)", "미끄러짐", "안전장치", "판단", "잡는 힘(N)"]


def _fmt(v, nd=1):
    return "" if v is None else (f"{v:.{nd}f}" if isinstance(v, float) else str(v))


def _table(cols):
    t = QTableWidget(0, len(cols)); t.setHorizontalHeaderLabels(cols)
    t.setEditTriggers(QAbstractItemView.NoEditTriggers); t.verticalHeader().setVisible(False)
    t.setSelectionBehavior(QAbstractItemView.SelectRows); t.setSelectionMode(QAbstractItemView.SingleSelection)
    t.horizontalHeader().setSectionResizeMode(QHeaderView.ResizeToContents); t.horizontalHeader().setStretchLastSection(True)
    return t


def _cell(text, color=None, right=True):
    it = QTableWidgetItem(text)
    it.setTextAlignment((Qt.AlignRight if right else Qt.AlignLeft) | Qt.AlignVCenter)
    if color:
        it.setForeground(QColor(color))
    return it


class CupPage(QFrame):
    def __init__(self):
        super().__init__()
        self.setObjectName("paper")
        self.jobs, self.loaded, self.runs = [], False, []
        root = QVBoxLayout(self); root.setContentsMargins(20, 16, 20, 16); root.setSpacing(10)
        head = QHBoxLayout()
        t = QLabel("컵 붓기"); t.setObjectName("pageTitle"); head.addWidget(t); head.addStretch()
        btn = QPushButton("새로 읽기"); btn.clicked.connect(self.refresh); head.addWidget(btn)
        root.addLayout(head)
        self.status = QLabel(""); self.status.setStyleSheet(f"color:{MUTED}"); root.addWidget(self.status)
        root.addWidget(QLabel("컵으로 붓기를 한 실행 (최근 것부터). 한 줄을 누르면 아래에 단계별 기록이 보입니다"))
        self.runs_t = _table(RUN_COLS); self.runs_t.setMinimumHeight(240)
        self.runs_t.itemSelectionChanged.connect(self._show_steps); root.addWidget(self.runs_t)
        self.step_title = QLabel(""); self.step_title.setStyleSheet(f"color:{INK};font-weight:700"); root.addWidget(self.step_title)
        self.steps_t = _table(STEP_COLS); self.steps_t.setMinimumHeight(240); root.addWidget(self.steps_t)

    def showEvent(self, e):
        super().showEvent(e)
        if not self.loaded and not self.jobs:
            self.refresh()

    def refresh(self):
        self.status.setText("읽는 중..."); self.status.setStyleSheet(f"color:{MUTED}")
        job = Job(self._work, self)
        job.done.connect(self._done); job.failed.connect(self._failed)
        job.finished.connect(lambda j=job: self.jobs.remove(j) if j in self.jobs else None)
        self.jobs.append(job); job.start()

    @staticmethod
    def _work():
        steps, src = cup_store.load_steps()
        return cup_store.group_runs(steps), src

    def _failed(self, msg):
        self.status.setText(msg); self.status.setStyleSheet(f"color:{RED}")

    def _done(self, result):
        self.runs, src = result
        self.loaded = True
        self.status.setText(f"출처: {src} · 실행 {len(self.runs)}번, 단계 {sum(r['n'] for r in self.runs)}줄" if self.runs
                            else f"컵 붓기 기록이 없습니다 (출처: {src})")
        self.status.setStyleSheet(f"color:{MUTED}")
        self.runs_t.setRowCount(len(self.runs))
        for i, r in enumerate(self.runs):
            warn = "안전장치" if r["safety"] else ("미끄러짐" if r["slip"] else "")
            vals = [r["run_id"], r["pc"], _fmt(r["goal"], 0), str(r["n"]), _fmt(r["poured_total"]), _fmt(r["scale_last"], 0),
                    _fmt(r["deg_max"]), warn]
            for c, v in enumerate(vals):
                self.runs_t.setItem(i, c, _cell(v, RED if (c == 7 and v) else None, right=c not in (0, 1, 7)))
        if self.runs:
            self.runs_t.selectRow(0)
        else:
            self.steps_t.setRowCount(0); self.step_title.setText("")

    def _show_steps(self):
        rows = self.runs_t.selectionModel().selectedRows() if self.runs_t.selectionModel() else []
        if not rows or rows[0].row() >= len(self.runs):
            return
        r = self.runs[rows[0].row()]
        self.step_title.setText(f"{r['run_id']} · 목표 {_fmt(r['goal'], 0)} g · 붓기 {r['n']}번")
        self.steps_t.setRowCount(len(r["steps"]))
        for i, s in enumerate(r["steps"]):
            vals = [_fmt(s["n"], 0), _fmt(s["cup_before"]), _fmt(s["rec_deg"]), _fmt(s["est"]), _fmt(s["deg"]), _fmt(s["scale_g"], 0),
                    _fmt(s["poured"]), s["slip"] or "", s["safety"] or "", s["judge"] or "", _fmt(s["force"], 0)]
            for c, v in enumerate(vals):
                self.steps_t.setItem(i, c, _cell(v, RED if (c in (7, 8) and v == "예") else None, right=c not in (7, 8, 9)))


class _CupErrorPage(QFrame):
    """컵 기록으로 추정이 저울과 맞는지 보는 화면의 공통 부분 (표 + 오차 요약). 읽기 전용."""
    TITLE, NOTE, COLS, MAKE = "", "", [], None

    def __init__(self):
        super().__init__()
        self.setObjectName("paper")
        self.jobs, self.loaded = [], False
        root = QVBoxLayout(self); root.setContentsMargins(20, 16, 20, 16); root.setSpacing(10)
        head = QHBoxLayout()
        t = QLabel(self.TITLE); t.setObjectName("pageTitle"); head.addWidget(t); head.addStretch()
        btn = QPushButton("새로 읽기"); btn.clicked.connect(self.refresh); head.addWidget(btn)
        root.addLayout(head)
        self.status = QLabel(""); self.status.setStyleSheet(f"color:{MUTED}"); root.addWidget(self.status)
        note = QLabel(self.NOTE); note.setWordWrap(True); root.addWidget(note)
        self.summary = QLabel(""); self.summary.setStyleSheet(f"color:{INK};font-weight:700"); root.addWidget(self.summary)
        self.table = _table(self.COLS); self.table.setMinimumHeight(420); root.addWidget(self.table)

    def showEvent(self, e):
        super().showEvent(e)
        if not self.loaded and not self.jobs:
            self.refresh()

    def refresh(self):
        self.status.setText("읽는 중..."); self.status.setStyleSheet(f"color:{MUTED}")
        job = Job(self._work, self)
        job.done.connect(self._done); job.failed.connect(self._failed)
        job.finished.connect(lambda j=job: self.jobs.remove(j) if j in self.jobs else None)
        self.jobs.append(job); job.start()

    @classmethod
    def _work(cls):
        steps, src = cup_store.load_steps()
        rows, stat = cls.MAKE(steps)
        return rows, stat, src

    def _failed(self, msg):
        self.status.setText(msg); self.status.setStyleSheet(f"color:{RED}")

    def _done(self, result):
        rows, stat, src = result
        self.loaded = True
        self.status.setText(f"출처: {src} · {len(rows)}줄" if rows else f"컵 붓기 기록이 없습니다 (출처: {src})")
        self.status.setStyleSheet(f"color:{MUTED}")
        self.summary.setText(f"오차 평균 {stat['bias']:+.1f} g · RMS ±{stat['rms']:.1f} g ({stat['n']}건)" if stat else "")
        self.table.setRowCount(len(rows))
        for i, r in enumerate(rows):
            for c, v in enumerate(self.cells(r)):
                self.table.setItem(i, c, _cell(v, right=c not in (0, 1)))


class CupWeightPage(_CupErrorPage):
    TITLE = "무게 추정 (컵)"
    NOTE = "컵으로 붓는 동안 로봇이 J4·J5 손목 토크로 잰 받는 병 무게(누적 + 빈 병 80 g)가 저울 총 무게와 얼마나 맞는지 봅니다. 오차 = 로봇 − 저울."
    COLS = ["실행", "단계", "로봇이 잰 무게(g)", "저울 총(g)", "오차(g)"]
    MAKE = staticmethod(cup_store.weight_rows)

    @staticmethod
    def cells(r):
        return [r["run_id"], _fmt(r["n"], 0), _fmt(r["robot_total"]), _fmt(r["scale_g"], 0), f"{r['err']:+.1f}"]


class CupPourPage(_CupErrorPage):
    TITLE = "붓는 양 추정 (컵)"
    NOTE = "붓기 전에 예상한 양이 저울로 잰 실제 나온 양과 얼마나 맞는지 봅니다. 오차 = 예상 − 실제."
    COLS = ["실행", "단계", "실제 각도", "예상 양(g)", "나온 양(g)", "오차(g)"]
    MAKE = staticmethod(cup_store.pour_rows)

    @staticmethod
    def cells(r):
        return [r["run_id"], _fmt(r["n"], 0), _fmt(r["deg"]), _fmt(r["est"]), _fmt(r["poured"]), f"{r['err']:+.1f}"]
