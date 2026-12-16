"""'컵 붓기' 화면: 컵으로 붓기(cup_pour)를 한 실행들과 단계별 기록을 본다. 읽기 전용이다.
데이터: cup_store.py (PostgreSQL 이 되면 모든 PC 의 기록, 아니면 이 PC 의 CSV). 읽는 일은 느릴 수 있어 별도 스레드에서 한다."""
from PyQt5.QtCore import Qt
from PyQt5.QtGui import QColor
from PyQt5.QtWidgets import (QAbstractItemView, QFrame, QHBoxLayout, QHeaderView, QLabel, QPushButton, QTableWidget,
                             QTableWidgetItem, QVBoxLayout)

import cup_store
from runs_page import Job
from theme import INK, MUTED, RED



def _fmt(v, nd=1):
    return "" if v is None else (f"{v:.{nd}f}" if isinstance(v, float) else str(v))


def _table(cols):
    t = QTableWidget(0, len(cols)); t.setHorizontalHeaderLabels(cols)
    t.setEditTriggers(QAbstractItemView.NoEditTriggers); t.verticalHeader().setVisible(False)
    t.setSelectionBehavior(QAbstractItemView.SelectRows); t.setSelectionMode(QAbstractItemView.SingleSelection)
    t.horizontalHeader().setSectionResizeMode(QHeaderView.Stretch)      # 칸을 같은 폭으로 펼쳐 한쪽 칸만 길어지지 않게
    return t


def _cell(text, color=None, right=True):
    it = QTableWidgetItem(text)
    it.setTextAlignment((Qt.AlignRight if right else Qt.AlignLeft) | Qt.AlignVCenter)
    if color:
        it.setForeground(QColor(color))
    return it


class _CupErrorPage(QFrame):
    """컵 기록으로 추정이 저울과 맞는지 보는 화면의 공통 부분 (표 + 오차 요약). 읽기 전용."""
    TITLE, COLS, MAKE = "", [], None

    def __init__(self):
        super().__init__()
        self.setObjectName("paper")
        self.jobs, self.loaded = [], False
        root = QVBoxLayout(self); root.setContentsMargins(20, 16, 20, 16); root.setSpacing(10)
        head = QHBoxLayout()
        t = QLabel(self.TITLE); t.setObjectName("pageTitle"); head.addWidget(t); head.addStretch()
        btn = QPushButton("새로 읽기"); btn.clicked.connect(self.refresh); head.addWidget(btn)
        root.addLayout(head)
        self.status = QLabel(""); self.status.setStyleSheet(f"color:{MUTED}"); self.status.setVisible(False); root.addWidget(self.status)
        self.summary = QLabel(""); self.summary.setStyleSheet(f"color:{INK};font-weight:700"); root.addWidget(self.summary)
        self.table = _table(self.COLS); self.table.setMinimumHeight(420); root.addWidget(self.table)

    def showEvent(self, e):
        super().showEvent(e)
        if not self.loaded and not self.jobs:
            self.refresh()

    def refresh(self):
        self.status.setText("읽는 중..."); self.status.setStyleSheet(f"color:{MUTED}"); self.status.setVisible(True)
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
        self.status.setText(msg); self.status.setStyleSheet(f"color:{RED}"); self.status.setVisible(True)

    def _done(self, result):
        rows, stat, src = result
        self.loaded = True
        self.status.setText("" if rows else "컵 붓기 기록이 없습니다")
        self.status.setVisible(not rows)
        self.status.setStyleSheet(f"color:{MUTED}")
        self.summary.setText(f"오차 평균 {stat['bias']:+.1f} g · RMS ±{stat['rms']:.1f} g ({stat['n']}건)" if stat else "")
        self.table.setRowCount(len(rows))
        for i, r in enumerate(rows):
            for c, v in enumerate(self.cells(r)):
                self.table.setItem(i, c, _cell(v, right=c not in (0, 1)))


class CupWeightPage(_CupErrorPage):
    TITLE = "무게 추정 (컵)"
    COLS = ["실행", "단계", "로봇이 잰 무게(g)", "저울 총(g)", "오차(g)"]
    MAKE = staticmethod(cup_store.weight_rows)

    @staticmethod
    def cells(r):
        return [r["run_id"], _fmt(r["n"], 0), _fmt(r["robot_total"]), _fmt(r["scale_g"], 0), f"{r['err']:+.1f}"]


class CupPourPage(_CupErrorPage):
    TITLE = "붓는 양 추정 (컵)"
    COLS = ["실행", "단계", "실제 각도", "예상 양(g)", "나온 양(g)", "오차(g)"]
    MAKE = staticmethod(cup_store.pour_rows)

    @staticmethod
    def cells(r):
        return [r["run_id"], _fmt(r["n"], 0), _fmt(r["deg"]), _fmt(r["est"]), _fmt(r["poured"]), f"{r['err']:+.1f}"]
