"""'무게 추정' 화면: 지금 쓰는 추정 식(Z 힘 + 손목 토크)이 저울 무게와 얼마나 맞는지 본다. 읽기 전용이다.
데이터: 이 PC 의 모든 들기 기록 (backend/data/runs + pour.db, docs/lift_weights_csv.py 가 모음). 읽는 일은 느려서 별도 스레드(Job)에서 한다.
계산은 weight_store.py. 이 화면은 보여 주기만 한다."""
from PyQt5.QtCore import QPointF, QRectF, Qt
from PyQt5.QtGui import QColor, QFont, QPainter, QPen
from PyQt5.QtWidgets import (QAbstractItemView, QFrame, QHBoxLayout, QHeaderView, QLabel, QPushButton, QTableWidget,
                             QTableWidgetItem, QVBoxLayout, QWidget)

import weight_store as ws
from runs_page import Job
from theme import BLUE, INK, MUTED, PAPER, RED, RULE

NEW_COLOR = "#E08A00"
HOW_TEXT = {
    "A": ("빈손을 병을 드는 자세에서 한 번, 병을 들어 올려 한 번 관절 토크를 재서, J2+J3 토크 변화로 무게를 냅니다 (무게 = −(J2+J3 변화 mNm) ÷ 13.39, 12-15 12:18 부터 로봇 pour_move 와 같은 식). "
          "Z 힘은 A 자리에서 도착 방향에 따라 약 +200 g 흔들려서 쓰지 않습니다. "
          "예전 기록은 Z 힘에 관절 토크 J4~J6 차이를 더한 식 (0.2278·Z − 318.8·dJ4 − 138.6·dJ5 − 71.5·dJ6 + 213.7)이나 Z 보정식 ((Z − 174) ÷ 1.126)을 썼습니다."),
    "B": "빈손을 병을 드는 자세에서 재고, 병을 들어 올려 Z 힘을 다시 재서 차이를 Z 힘 그대로 무게로 씁니다. 토크는 쓰지 않습니다 (토크 식은 A 자리의 잡는 자세에만 맞춘 것).",
}
GRAY = "#9AA6C0"


def _font(size, bold=False):
    f = QFont("Noto Sans CJK KR", size); f.setBold(bold); return f


def _box(p, w, h, title, sub=""):
    p.setPen(QPen(QColor(RULE), 1)); p.setBrush(QColor(PAPER)); p.drawRoundedRect(QRectF(0.5, 0.5, w - 1, h - 1), 3, 3)
    p.setFont(_font(11, True)); p.setPen(QColor(INK)); p.drawText(18, 28, title)
    if sub:
        x = 18 + p.fontMetrics().horizontalAdvance(title) + 16
        p.setFont(_font(9)); p.setPen(QColor(MUTED)); p.drawText(QPointF(x, 28), sub)


def _ticks(lo, hi, n=5):
    """보기 좋은 눈금 값."""
    span = (hi - lo) or 1.0
    step = 10 ** int(len(str(int(span))) - 1) if span >= 1 else 1
    for m in (1, 2, 5, 10):
        if span / (step * m) <= n:
            step *= m; break
    t = int(lo // step) * step
    out = []
    while t <= hi + 1e-9:
        if t >= lo - 1e-9:
            out.append(t)
        t += step
    return out


class ScatterPlot(QWidget):
    """저울 무게(가로) 대 추정 무게(세로). 파랑 = 식을 맞춘 데이터, 주황 = 그 뒤에 새로 잰 것."""

    def __init__(self):
        super().__init__()
        self.pts = []
        self.setMinimumHeight(260)

    def set_data(self, rows):
        self.pts = [(r["scale_g"], r["est"], not r["fit"]) for r in rows if r["est"] is not None]
        self.update()

    def paintEvent(self, e):
        p = QPainter(self); p.setRenderHint(QPainter.Antialiasing)
        w, h = self.width(), self.height()
        _box(p, w, h, "저울 무게와 추정 무게", "점 = 실행 1번 · 파랑 = 식을 맞춘 데이터 · 주황 = 새로 잰 것 · 선 = 저울과 같음")
        if not self.pts:
            p.setPen(QColor(MUTED)); p.setFont(_font(10)); p.drawText(QRectF(0, 0, w, h), Qt.AlignCenter, "값이 없습니다"); return
        left, right, top, bot = 64, w - 24, 46, h - 38
        xs = [q[0] for q in self.pts]; ys = [q[1] for q in self.pts]
        x0, x1 = min(xs) - 20, max(xs) + 20; y0, y1 = min(ys + xs) - 20, max(ys + xs) + 20
        X = lambda v: left + (v - x0) / (x1 - x0) * (right - left)
        Y = lambda v: bot - (v - y0) / (y1 - y0) * (bot - top)
        p.setFont(QFont("DejaVu Sans Mono", 8))
        for t in _ticks(x0, x1, 7):
            p.setPen(QPen(QColor("#E6ECF7"), 1)); p.drawLine(QPointF(X(t), top), QPointF(X(t), bot))
            p.setPen(QColor(MUTED)); p.drawText(QRectF(X(t) - 30, bot + 4, 60, 14), Qt.AlignCenter, f"{t:.0f}")
        for t in _ticks(y0, y1, 5):
            p.setPen(QPen(QColor("#E6ECF7"), 1)); p.drawLine(QPointF(left, Y(t)), QPointF(right, Y(t)))
            p.setPen(QColor(MUTED)); p.drawText(QRectF(4, Y(t) - 8, left - 10, 16), Qt.AlignRight | Qt.AlignVCenter, f"{t:.0f}")
        p.setPen(QColor(MUTED)); p.setFont(_font(9))
        p.drawText(QRectF(left, h - 18, right - left, 14), Qt.AlignCenter, "저울 무게 (g)")
        p.save(); p.translate(14, (top + bot) / 2); p.rotate(-90); p.drawText(QRectF(-60, -4, 120, 14), Qt.AlignCenter, "추정 (g)"); p.restore()
        p.setPen(QPen(QColor(GRAY), 1.4, Qt.DashLine)); p.drawLine(QPointF(X(x0), Y(x0)), QPointF(X(x1), Y(x1)))
        for x, y, new in self.pts:
            p.setPen(QPen(QColor(INK), 0.8)); p.setBrush(QColor(NEW_COLOR if new else BLUE)); p.drawEllipse(QPointF(X(x), Y(y)), 4.2, 4.2)


def _card(title):
    f = QFrame(); f.setObjectName("card"); f.setStyleSheet(f"QFrame#card{{background:{PAPER};border:1px solid {RULE};border-radius:4px;}}")
    lay = QVBoxLayout(f); lay.setContentsMargins(14, 8, 14, 8); lay.setSpacing(0)
    t = QLabel(title); t.setStyleSheet(f"color:{MUTED};border:none;font-size:11px")
    v = QLabel("-"); v.setStyleSheet(f"color:{INK};border:none;font-size:22px;font-weight:700")
    s = QLabel(""); s.setStyleSheet(f"color:{MUTED};border:none;font-size:10px")
    for x in (t, v, s):
        lay.addWidget(x)
    return f, v, s


class WeightPage(QFrame):
    def __init__(self):
        super().__init__()
        self.setObjectName("paper")
        self.jobs, self.loaded = [], False
        root = QVBoxLayout(self); root.setContentsMargins(20, 16, 20, 16); root.setSpacing(10)
        head = QHBoxLayout()
        t = QLabel("무게 추정"); t.setObjectName("pageTitle"); head.addWidget(t); head.addStretch()
        btn = QPushButton("새로 계산"); btn.clicked.connect(self.refresh); head.addWidget(btn)
        root.addLayout(head)
        self.status = QLabel(""); self.status.setStyleSheet(f"color:{MUTED}"); root.addWidget(self.status)
        self.sections = {}
        for bottle in ("A", "B"):
            sec = self._section(bottle); root.addWidget(sec["box"]); self.sections[bottle] = sec
        root.addWidget(QLabel("모든 들기 기록 (최근 것부터) · 저울 값이 없으면 추정 값만 보입니다"))
        self.lifts = QTableWidget(0, 8); self.lifts.setHorizontalHeaderLabels(["시각", "프로그램", "병", "추정 방법", "추정", "저울", "추정−저울", "비고"])
        self.lifts.setEditTriggers(QAbstractItemView.NoEditTriggers); self.lifts.verticalHeader().setVisible(False)
        hh = self.lifts.horizontalHeader(); hh.setSectionResizeMode(QHeaderView.ResizeToContents); hh.setSectionResizeMode(7, QHeaderView.Stretch)
        self.lifts.setMinimumHeight(320); root.addWidget(self.lifts)
        self.warn = QLabel(""); self.warn.setWordWrap(True)
        self.warn.setStyleSheet("background:#FFF4D6;border:1px solid #E8C86A;border-radius:4px;padding:8px 12px;color:#5A4300")
        root.addWidget(self.warn)

    def _section(self, bottle):
        """병 하나의 칸: 어떻게 추정했는지(방법 글), 전체 오차 3칸, 저울 대 추정 그림, 방법별 오차 표."""
        box = QFrame(); box.setObjectName("sec"); box.setStyleSheet(f"QFrame#sec{{background:{PAPER};border:1px solid {RULE};border-radius:4px;}}")
        lay = QVBoxLayout(box); lay.setContentsMargins(14, 10, 14, 10); lay.setSpacing(8)
        title = QLabel(f"{bottle} 병"); title.setStyleSheet(f"color:{INK};border:none;font-size:16px;font-weight:700"); lay.addWidget(title)
        how = QLabel(HOW_TEXT[bottle]); how.setWordWrap(True); how.setStyleSheet(f"color:{MUTED};border:none"); lay.addWidget(how)
        row = QHBoxLayout(); row.setSpacing(10)
        cards = {}
        for key, name in (("n", "오차를 계산한 들기"), ("bias", "치우침 (추정−저울)"), ("rms", "오차 (RMS)")):
            f, v, sub = _card(name); cards[key] = (v, sub); row.addWidget(f)
        lay.addLayout(row)
        mid = QHBoxLayout(); mid.setSpacing(10)
        plot = ScatterPlot(); mid.addWidget(plot, 3)
        table = QTableWidget(0, 4); table.setHorizontalHeaderLabels(["추정 방법", "건수", "치우침", "오차 (RMS)"])
        table.setEditTriggers(QAbstractItemView.NoEditTriggers); table.setSelectionMode(QAbstractItemView.NoSelection)
        table.verticalHeader().setVisible(False); table.horizontalHeader().setSectionResizeMode(QHeaderView.ResizeToContents)
        table.horizontalHeader().setSectionResizeMode(0, QHeaderView.Stretch); table.setMinimumWidth(380); mid.addWidget(table, 2)
        lay.addLayout(mid)
        return {"box": box, "cards": cards, "plot": plot, "table": table}

    def showEvent(self, e):
        super().showEvent(e)
        if not self.loaded and not self.jobs:
            self.refresh()

    def refresh(self):
        self.status.setText("계산하는 중..."); self.status.setStyleSheet(f"color:{MUTED}")
        job = Job(self._work, self)
        job.done.connect(self._done); job.failed.connect(self._failed)
        job.finished.connect(lambda j=job: self.jobs.remove(j) if j in self.jobs else None)
        self.jobs.append(job); job.start()

    def _work(self):
        return ws.load_lifts()

    def _done(self, result):
        items = result
        self.loaded = True
        a = ws.compare(items)
        used = [r for r in a["rows"] if r["used"]]                    # 오차에는 저울 값이 있고 의심 표시가 없는 것만
        self.status.setText(f"들기 기록 {len(items)}건 · 그중 오차를 계산한 것 {len(used)}건")
        num = lambda v, fmt: "-" if v is None else fmt.format(v)
        sg = lambda v: "-" if v is None else f"{int(round(v)):+d} g"          # -0.3 이 "-0 g" 로 보이지 않게
        for bottle, g in ws.by_bottle(a["rows"]).items():
            sec, st = self.sections[bottle], g["all"]
            (v, s_) = sec["cards"]["n"]; v.setText(str(len(g["rows"]))); s_.setText("저울 값이 있는 것")
            (v, s_) = sec["cards"]["bias"]; v.setText(sg(st and st["bias"])); s_.setText("+ 면 저울보다 크게 추정")
            (v, s_) = sec["cards"]["rms"]; v.setText(num(st and st["rms"], "±{:.0f} g")); s_.setText(f"15 g 안 {st['within']:.0f}%" if st else "")
            sec["plot"].set_data(g["rows"])
            sec["table"].setRowCount(len(g["groups"]))
            for i, grp in enumerate(g["groups"]):
                for j, txt in enumerate((grp["how"], str(grp["n"]), f"{int(round(grp['bias'])):+d} g", f"±{grp['rms']:.0f} g")):
                    it = QTableWidgetItem(txt); it.setTextAlignment(Qt.AlignCenter if j else Qt.AlignLeft | Qt.AlignVCenter)
                    sec["table"].setItem(i, j, it)
        self.lifts.setRowCount(len(a["rows"]))
        for i, r in enumerate(reversed(a["rows"])):
            diff = r["est"] - r["scale_g"] if r["used"] else None
            cells = (r["started_at"][5:16], r["program"], r["bottle"], ws.how(r) if r["est"] is not None else "-", num(r["est"], "{:.0f} g"),
                     num(r["scale_g"], "{:.0f} g"), sg(diff), r["note"])
            for j, txt in enumerate(cells):
                it = QTableWidgetItem(txt); it.setTextAlignment(Qt.AlignCenter if j < 7 else Qt.AlignLeft | Qt.AlignVCenter)
                self.lifts.setItem(i, j, it)
        self.warn.setText("<b>알아 둘 것</b><br>" + "<br>".join("· " + w for w in a["warnings"]))

    def _failed(self, msg):
        self.status.setText(msg); self.status.setStyleSheet(f"color:{RED}")
