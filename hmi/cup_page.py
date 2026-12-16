"""'컵 붓기' 화면: 컵으로 붓기(cup_pour)를 한 실행들과 단계별 기록을 본다. 읽기 전용이다.
데이터: cup_store.py (PostgreSQL 이 되면 모든 PC 의 기록, 아니면 이 PC 의 CSV). 읽는 일은 느릴 수 있어 별도 스레드에서 한다."""
from PyQt5.QtCore import Qt
from PyQt5.QtCore import QPointF, QRectF
from PyQt5.QtGui import QColor, QFont, QPainter, QPen
from PyQt5.QtWidgets import (QAbstractItemView, QFrame, QHBoxLayout, QHeaderView, QLabel, QPushButton, QTableWidget,
                             QTableWidgetItem, QVBoxLayout, QWidget)

import cup_store
from runs_page import Job
from theme import AMBER, GREEN, INK, MUTED, RED

GOOD_G, WARN_G = 3.0, 6.0          # 오차 크기에 따른 색: 3 g 이하 초록, 6 g 이하 주황, 그보다 크면 빨강



def _fmt(v, nd=1):
    return "" if v is None else (f"{v:.{nd}f}" if isinstance(v, float) else str(v))


def _table(cols):
    t = QTableWidget(0, len(cols)); t.setHorizontalHeaderLabels(cols)
    t.setEditTriggers(QAbstractItemView.NoEditTriggers); t.verticalHeader().setVisible(False)
    t.setSelectionBehavior(QAbstractItemView.SelectRows); t.setSelectionMode(QAbstractItemView.SingleSelection)
    t.setStyleSheet("QTableWidget { background: white; gridline-color: #E3E9F5; }")
    t.horizontalHeader().setSectionResizeMode(QHeaderView.Stretch)      # 칸을 같은 폭으로 펼쳐 한쪽 칸만 길어지지 않게
    return t


def run_label(run_id):
    """20261216_120015 -> 12/16 12:00 (읽기 쉽게). 모양이 다르면 그대로."""
    r = str(run_id)
    if len(r) >= 13 and r[8] == "_" and r[:8].isdigit() and r[9:13].isdigit():
        return f"{r[4:6]}/{r[6:8]} {r[9:11]}:{r[11:13]}"
    return r


def err_color(err):
    a = abs(err)
    return GREEN if a <= GOOD_G else ("#B8780A" if a <= WARN_G else RED)


class ScatterPlot(QWidget):
    """추정(세로)과 실제(가로)를 점으로 찍는다. 점이 대각선(추정=실제) 위에 있을수록 맞는 것이고,
    연한 띠는 오차 GOOD_G 이내다. 점 색은 오차 크기(초록·주황·빨강)."""

    def __init__(self, xlabel, ylabel):
        super().__init__()
        self.xlabel, self.ylabel, self.pts = xlabel, ylabel, []          # pts: [(실제, 추정, 오차)]
        self.setMinimumSize(300, 250)

    def set_points(self, pts):
        self.pts = list(pts); self.update()

    def paintEvent(self, _e):
        p = QPainter(self); p.setRenderHint(QPainter.Antialiasing)
        w, h = self.width(), self.height()
        L, R, T, B = 52, 14, 14, 46
        box = QRectF(L, T, w - L - R, h - T - B)
        p.fillRect(self.rect(), QColor("white"))
        if not self.pts:
            return
        vals = [v for x, y, _ in self.pts for v in (x, y)]
        lo, hi = min(vals), max(vals)
        pad = max((hi - lo) * 0.08, 3.0); lo, hi = lo - pad, hi + pad       # 가로·세로 같은 눈금: 대각선이 정확히 45도
        mx = lambda v: box.left() + (v - lo) / (hi - lo) * box.width()
        my = lambda v: box.bottom() - (v - lo) / (hi - lo) * box.height()
        f = QFont(self.font()); f.setPixelSize(12); p.setFont(f)
        p.setPen(QPen(QColor("#E3E9F5"), 1))
        for i in range(5):                                            # 눈금선과 숫자
            v = lo + (hi - lo) * i / 4
            p.drawLine(QPointF(box.left(), my(v)), QPointF(box.right(), my(v)))
            p.drawLine(QPointF(mx(v), box.top()), QPointF(mx(v), box.bottom()))
            p.setPen(QColor(MUTED))
            p.drawText(QRectF(0, my(v) - 8, L - 6, 16), Qt.AlignRight | Qt.AlignVCenter, f"{v:.0f}")
            p.drawText(QRectF(mx(v) - 24, box.bottom() + 4, 48, 16), Qt.AlignCenter, f"{v:.0f}")
            p.setPen(QPen(QColor("#E3E9F5"), 1))
        band = QColor(GREEN); band.setAlpha(36)                       # 오차 GOOD_G 이내 띠
        from PyQt5.QtGui import QPolygonF
        p.setPen(Qt.NoPen); p.setBrush(band)
        p.drawPolygon(QPolygonF([QPointF(mx(lo), my(lo + GOOD_G)), QPointF(mx(hi), my(hi + GOOD_G)),
                                 QPointF(mx(hi), my(hi - GOOD_G)), QPointF(mx(lo), my(lo - GOOD_G))]).intersected(QPolygonF(box)))
        p.setPen(QPen(QColor(INK), 1.5, Qt.DashLine)); p.drawLine(QPointF(mx(lo), my(lo)), QPointF(mx(hi), my(hi)))
        p.setPen(QPen(QColor("white"), 1.5))
        for x, y, err in self.pts:
            p.setBrush(QColor(err_color(err))); p.drawEllipse(QPointF(mx(x), my(y)), 5, 5)
        p.setPen(QColor(INK))
        p.drawText(QRectF(box.left(), h - 20, box.width(), 18), Qt.AlignCenter, self.xlabel)
        p.save(); p.translate(14, box.center().y()); p.rotate(-90)
        p.drawText(QRectF(-box.height() / 2, -8, box.height(), 16), Qt.AlignCenter, self.ylabel); p.restore()


def _card(title):
    f = QFrame(); f.setStyleSheet("QFrame { background: #EEF2F9; border-radius: 12px; }")
    lay = QVBoxLayout(f); lay.setContentsMargins(16, 6, 16, 6); lay.setSpacing(0)
    cap = QLabel(title); cap.setStyleSheet(f"color:{MUTED}; font-size:13px; background: transparent;")
    val = QLabel("--"); val.setStyleSheet(f"color:{INK}; font-size:22px; font-weight:800; background: transparent;")
    lay.addWidget(cap); lay.addWidget(val)
    return f, val


def _cell(text, color=None, right=True):
    it = QTableWidgetItem(text)
    it.setTextAlignment((Qt.AlignRight if right else Qt.AlignLeft) | Qt.AlignVCenter)
    if color:
        it.setForeground(QColor(color))
    return it


class _CupErrorPage(QFrame):
    """컵 기록으로 추정이 저울과 맞는지 보는 화면의 공통 부분 (표 + 오차 요약). 읽기 전용."""
    TITLE, COLS, MAKE = "", [], None
    XLABEL, YLABEL = "", ""

    def __init__(self):
        super().__init__()
        self.setObjectName("paper")
        self.jobs, self.loaded = [], False
        root = QVBoxLayout(self); root.setContentsMargins(20, 12, 20, 12); root.setSpacing(8)
        head = QHBoxLayout()
        t = QLabel(self.TITLE); t.setObjectName("pageTitle"); head.addWidget(t); head.addStretch()
        btn = QPushButton("새로고침"); btn.setProperty("kind", "outline"); btn.clicked.connect(self.refresh); head.addWidget(btn)
        root.addLayout(head)
        self.status = QLabel(""); self.status.setStyleSheet(f"color:{MUTED}"); self.status.setVisible(False); root.addWidget(self.status)
        cards = QHBoxLayout(); cards.setSpacing(10)               # 요약 세 칸: 평균 오차(치우침) · 흩어짐(RMS) · 건수
        self.card_bias, self.v_bias = _card("평균 오차 (치우침)")
        self.card_rms, self.v_rms = _card("흩어짐 (RMS)")
        self.card_n, self.v_n = _card("비교한 건수")
        for c in (self.card_bias, self.card_rms, self.card_n):
            cards.addWidget(c)
        cards.addStretch(1)
        self.cards_row = QWidget(); self.cards_row.setLayout(cards); root.addWidget(self.cards_row); self.cards_row.setVisible(False)
        self.plot = ScatterPlot(self.XLABEL, self.YLABEL)
        self.table = _table(self.COLS); self.table.setMinimumHeight(250)
        mid = QHBoxLayout(); mid.setSpacing(14)                       # 왼쪽 그래프(점이 대각선에 붙을수록 맞음), 오른쪽 표
        mid.addWidget(self.plot, 4); mid.addWidget(self.table, 6)
        self.mid = QWidget(); self.mid.setLayout(mid); root.addWidget(self.mid)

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
        self.status.setText("읽지 못했습니다 · 새로고침을 눌러 주세요"); self.status.setToolTip(str(msg))       # 자세한 이유는 마우스를 올리면 보인다
        self.status.setStyleSheet(f"color:{RED}"); self.status.setVisible(True)

    def _done(self, result):
        rows, stat, src = result
        self.loaded = True
        self.status.setText("" if rows else "비교할 기록이 없습니다 · 컵 붓기를 저울과 함께 한 번 하면 쌓입니다")
        self.status.setVisible(not rows); self.status.setToolTip("")
        self.status.setStyleSheet(f"color:{MUTED}")
        self.cards_row.setVisible(bool(stat))
        if stat:
            self.v_bias.setText(f"{stat['bias']:+.1f} g"); self.v_rms.setText(f"±{stat['rms']:.1f} g"); self.v_n.setText(f"{stat['n']}건")
            self.v_bias.setStyleSheet(f"color:{err_color(stat['bias'])}; font-size:22px; font-weight:800; background: transparent;")
            self.v_rms.setStyleSheet(f"color:{err_color(stat['rms'])}; font-size:22px; font-weight:800; background: transparent;")
        self.mid.setVisible(bool(rows))
        self.plot.set_points(self.points(r) for r in rows)
        self.table.setRowCount(len(rows))
        for i, r in enumerate(rows):
            for c, v in enumerate(self.cells(r)):
                last = c == len(self.COLS) - 1                      # 마지막 칸은 오차: 크기에 따라 색을 입힌다
                self.table.setItem(i, c, _cell(v, color=err_color(r["err"]) if last else None, right=c not in (0, 1)))
            self.table.setRowHeight(i, 34)


class CupWeightPage(_CupErrorPage):
    TITLE = "무게 추정 (컵)"
    COLS = ["실행", "단계", "로봇 추정(g)", "저울 총(g)", "오차(g)"]
    MAKE = staticmethod(cup_store.weight_rows)
    XLABEL, YLABEL = "저울 총 (g)", "로봇 추정 (g)"

    @staticmethod
    def points(r):
        return r["scale_g"], r["robot_total"], r["err"]

    @staticmethod
    def cells(r):
        return [run_label(r["run_id"]), _fmt(r["n"], 0), _fmt(r["robot_total"]), _fmt(r["scale_g"], 0), f"{r['err']:+.1f}"]


class CupPourPage(_CupErrorPage):
    TITLE = "붓는 양 추정 (컵)"
    COLS = ["실행", "단계", "실제 각도", "예상 양(g)", "나온 양(g)", "오차(g)"]
    MAKE = staticmethod(cup_store.pour_rows)
    XLABEL, YLABEL = "나온 양 (g)", "예상 양 (g)"

    @staticmethod
    def points(r):
        return r["poured"], r["est"], r["err"]

    @staticmethod
    def cells(r):
        return [run_label(r["run_id"]), _fmt(r["n"], 0), _fmt(r["deg"]), _fmt(r["est"]), _fmt(r["poured"]), f"{r['err']:+.1f}"]
