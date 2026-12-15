"""'붓는 양 추정' 화면: 붓기에서 몇 번째 시도에 얼마나 기울였을 때 얼마나 나왔는지, 그리고 J5 손목 토크로 잰 양이 저울과 맞는지 본다.
읽기 전용. 데이터는 pour.db 의 단계별 기록 (계산은 j5_store.py)."""
from PyQt5.QtCore import QPointF, QRectF, Qt
from PyQt5.QtGui import QColor, QFont, QPainter, QPen
from PyQt5.QtWidgets import (QAbstractItemView, QFrame, QHBoxLayout, QHeaderView, QLabel, QPushButton, QTableWidget,
                             QTableWidgetItem, QVBoxLayout, QWidget)

import j5_store as js
from runs_page import Job
from theme import BLUE, INK, MUTED, RED
from weight_page import GRAY, _box, _card, _font

STEP_COLORS = ["#1F56E0", "#E08A00", "#1E9E62", "#C8382F", "#7A4FD0", "#0B8FA8", "#A0522D", "#D0408C"]   # 시도 번호마다


def _steps(lo, hi, n):
    """lo~hi 안에서 1·2·5·10 배수 눈금 (n 개 안팎)"""
    span = max(hi - lo, 1e-9)
    step = next(m * 10 ** e for e in range(-1, 5) for m in (1, 2, 5) if span / (m * 10 ** e) <= n)
    t = int(lo // step) * step
    out = []
    while t <= hi + 1e-9:
        if t >= lo - 1e-9:
            out.append(t)
        t += step
    return out


def _axes(p, w, h, x0, x1, y0, y1, xl, yl):
    left, right, top, bot = 64, w - 24, 46, h - 38
    X = lambda v: left + (v - x0) / (x1 - x0) * (right - left)
    Y = lambda v: bot - (v - y0) / (y1 - y0) * (bot - top)
    p.setFont(QFont("DejaVu Sans Mono", 8))
    for t in _steps(x0, x1, 8):
        p.setPen(QPen(QColor("#E6ECF7"), 1)); p.drawLine(QPointF(X(t), top), QPointF(X(t), bot))
        p.setPen(QColor(MUTED)); p.drawText(QRectF(X(t) - 30, bot + 4, 60, 14), Qt.AlignCenter, f"{t:.0f}")
    for t in _steps(y0, y1, 6):
        p.setPen(QPen(QColor("#E6ECF7"), 1)); p.drawLine(QPointF(left, Y(t)), QPointF(right, Y(t)))
        p.setPen(QColor(MUTED)); p.drawText(QRectF(4, Y(t) - 8, left - 10, 16), Qt.AlignRight | Qt.AlignVCenter, f"{t:.0f}")
    p.setPen(QColor(MUTED)); p.setFont(_font(9))
    p.drawText(QRectF(left, h - 18, right - left, 14), Qt.AlignCenter, xl)
    p.save(); p.translate(14, (top + bot) / 2); p.rotate(-90); p.drawText(QRectF(-70, -4, 140, 14), Qt.AlignCenter, yl); p.restore()
    return X, Y


def _empty(p, w, h):
    p.setPen(QColor(MUTED)); p.setFont(_font(10)); p.drawText(QRectF(0, 0, w, h), Qt.AlignCenter, "값이 없습니다")


class AnglePlot(QWidget):
    """가로 = 기울인 각도, 세로 = 그 시도에서 나온 양(g). 점 색 = 몇 번째 시도."""

    def __init__(self):
        super().__init__()
        self.pts = []
        self.setMinimumHeight(280)

    def set_data(self, rows):
        self.pts = [(r["angle"], r["gain"], r["step"]) for r in rows if r["angle"] is not None and r["gain"] is not None]
        self.update()

    def paintEvent(self, e):
        p = QPainter(self); p.setRenderHint(QPainter.Antialiasing)
        w, h = self.width(), self.height()
        _box(p, w, h, "기울인 각도와 나온 양", "점 = 시도 1번 · 나온 양 = 로봇이 잰 누적의 차이")
        if not self.pts:
            _empty(p, w, h); return
        xs, ys = [q[0] for q in self.pts], [q[1] for q in self.pts]
        x0, x1 = min(xs) - 1, max(xs) + 1
        y0, y1 = min(ys + [0]) - 10, max(ys) + 10
        X, Y = _axes(p, w, h, x0, x1, y0, y1, "기울인 각도 (도)", "나온 양 (g)")
        p.setPen(QPen(QColor(GRAY), 1.2, Qt.DashLine)); p.drawLine(QPointF(X(x0), Y(0)), QPointF(X(x1), Y(0)))
        for x, y, step in self.pts:
            p.setPen(QPen(QColor(INK), 0.8)); p.setBrush(QColor(STEP_COLORS[(step - 1) % len(STEP_COLORS)])); p.drawEllipse(QPointF(X(x), Y(y)), 4.2, 4.2)
        p.setFont(_font(9)); x = w - 24
        for k in range(min(len(STEP_COLORS), max(s for _, _, s in self.pts)), 0, -1):    # 색 안내 (8번째부터는 색이 되풀이됨)
            p.setPen(QColor(STEP_COLORS[k - 1])); p.drawText(QRectF(x - 42, 30, 42, 18), Qt.AlignRight, f"{k}번 ●"); x -= 44


class FitPlot(QWidget):
    """가로 = J5 토크 변화(mNm), 세로 = 저울로 잰 누적 부은 양(g). 점선 = 지금 계수, 파랑 선 = 이 점들에 맞춘 계수."""

    def __init__(self):
        super().__init__()
        self.pts, self.now, self.fit = [], None, None
        self.setMinimumHeight(280)

    def set_data(self, rows, now, fit):
        self.pts = [(r["j5_mnm"], r["scale"]) for r in rows if r["scale"] is not None and r["j5_mnm"] is not None]
        self.now, self.fit = now, fit
        self.update()

    def paintEvent(self, e):
        p = QPainter(self); p.setRenderHint(QPainter.Antialiasing)
        w, h = self.width(), self.height()
        _box(p, w, h, "J5 토크와 저울", "점 = 저울 값을 넣은 시도 · 점선 = 지금 계수 · 파랑 = 점에 맞춘 계수")
        if not self.pts:
            _empty(p, w, h); return
        xs, ys = [q[0] for q in self.pts], [q[1] for q in self.pts]
        x0, x1 = min(xs + [0]) - 10, max(xs) + 10
        y0, y1 = min(ys + [0]) - 10, max(ys + [self.now * x1 if self.now else 0]) + 10
        X, Y = _axes(p, w, h, x0, x1, y0, y1, "J5 토크 변화 (mNm)", "저울로 잰 부은 양 (g)")
        for k, col, style in ((self.now, GRAY, Qt.DashLine), (self.fit, BLUE, Qt.SolidLine)):
            if k:
                p.setPen(QPen(QColor(col), 1.6, style)); p.drawLine(QPointF(X(0), Y(0)), QPointF(X(x1), Y(k * x1)))
        for x, y in self.pts:
            p.setPen(QPen(QColor(INK), 0.8)); p.setBrush(QColor(BLUE)); p.drawEllipse(QPointF(X(x), Y(y)), 4.2, 4.2)


class J5Page(QFrame):
    def __init__(self):
        super().__init__()
        self.setObjectName("paper")
        self.jobs, self.loaded = [], False
        root = QVBoxLayout(self); root.setContentsMargins(20, 16, 20, 16); root.setSpacing(10)
        head = QHBoxLayout()
        t = QLabel("붓는 양 추정"); t.setObjectName("pageTitle"); head.addWidget(t); head.addStretch()
        btn = QPushButton("새로 읽기"); btn.clicked.connect(self.refresh); head.addWidget(btn)
        root.addLayout(head)
        self.status = QLabel(""); self.status.setStyleSheet(f"color:{MUTED}"); root.addWidget(self.status)
        cards = QHBoxLayout(); cards.setSpacing(10)
        self.cards = {}
        for key, title in (("n", "저울 값이 있는 시도"), ("coef", "J5 계수 (g / mNm)"), ("j5", "J5 추정 오차 (RMS)"), ("fz", "비교: Fz 추정 오차 (RMS)")):
            f, v, s = _card(title); self.cards[key] = (v, s); cards.addWidget(f)
        root.addLayout(cards)
        mid = QHBoxLayout(); mid.setSpacing(10)
        self.angle = AnglePlot(); self.fit = FitPlot()
        mid.addWidget(self.angle, 1); mid.addWidget(self.fit, 1)
        root.addLayout(mid, 3)
        root.addWidget(QLabel("시도별 기록 (최근 것부터) · 나온 양은 그 시도에서 늘어난 양, 누적은 그때까지의 합"))
        self.table = QTableWidget(0, 10)
        self.table.setHorizontalHeaderLabels(["시각", "실행", "몇 번째", "기울인 각도", "J5 변화", "나온 양(추정)", "나온 양(저울)",
                                              "누적(J5 추정)", "누적(Fz 추정)", "누적(저울)"])
        self.table.setEditTriggers(QAbstractItemView.NoEditTriggers); self.table.verticalHeader().setVisible(False)
        self.table.horizontalHeader().setSectionResizeMode(QHeaderView.ResizeToContents); self.table.horizontalHeader().setStretchLastSection(True)
        self.table.setMinimumHeight(360); root.addWidget(self.table)

    def showEvent(self, e):
        super().showEvent(e)
        if not self.loaded and not self.jobs:
            self.refresh()

    def refresh(self):
        self.status.setText("읽는 중..."); self.status.setStyleSheet(f"color:{MUTED}")
        job = Job(lambda: js.load_steps(), self)
        job.done.connect(self._done); job.failed.connect(self._failed)
        job.finished.connect(lambda j=job: self.jobs.remove(j) if j in self.jobs else None)
        self.jobs.append(job); job.start()

    def _done(self, steps):
        self.loaded = True
        rows = js.with_increments(steps)
        sm = js.summary(steps)
        self.status.setText(f"붓기 시도 {sm['total']}건 · 그중 저울 값이 있는 것 {sm['n']}건 (저울 값은 사람이 입력한 것만)")
        self.angle.set_data(rows)
        self.fit.set_data(rows, sm["coef_now"], sm["coef_fit"])
        (v, s) = self.cards["n"]; v.setText(str(sm["n"])); s.setText("오차 계산에 쓴 시도")
        (v, s) = self.cards["coef"]
        v.setText(f"{sm['coef_now']:.3f}"); s.setText(f"저울에 맞추면 {sm['coef_fit']:.3f}" if sm["coef_fit"] else "맞출 값 없음")
        for key in ("j5", "fz"):
            (v, s) = self.cards[key]; st = sm[key]
            v.setText(f"±{st['rms']:.0f} g" if st else "-"); s.setText(f"치우침 {st['bias']:+.0f} g" if st else "")
        num = lambda x, fmt: "-" if x is None else fmt.format(x)
        gain = lambda x: "-" if x is None else f"{int(round(x)):+d} g"          # -0.3 이 "-0 g" 로 보이지 않게
        self.table.setRowCount(len(rows))
        for i, r in enumerate(reversed(rows)):
            j5 = None if r["j5_mnm"] is None else r["j5_mnm"] * r["coef"]
            cells = (r["when"][5:16], r["run"][-6:], str(r["step"]), num(r["angle"], "{:.1f}°"), num(r["j5_mnm"], "{:.0f} mNm"),
                     gain(r["gain"]), gain(r["scale_gain"]), num(j5, "{:.0f} g"), num(r["est_fz"], "{:.0f} g"),
                     num(r["scale"], "{:.0f} g"))
            for j, txt in enumerate(cells):
                it = QTableWidgetItem(txt); it.setTextAlignment(Qt.AlignCenter); self.table.setItem(i, j, it)

    def _failed(self, msg):
        self.status.setText(msg); self.status.setStyleSheet(f"color:{RED}")
