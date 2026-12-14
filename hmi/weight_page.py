"""'무게 추정' 화면: 지금 쓰는 추정 식(Z 힘 + 손목 토크)이 저울 무게와 얼마나 맞는지 본다. 읽기 전용이다.
데이터: pour.db(저울 무게) + 실행 기록(로컬 backend/data/runs, 없으면 MinIO). 읽는 일은 느려서 별도 스레드(Job)에서 한다.
계산은 weight_store.py. 이 화면은 보여 주기만 한다."""
from PyQt5.QtCore import QPointF, QRectF, Qt
from PyQt5.QtGui import QColor, QFont, QPainter, QPen
from PyQt5.QtWidgets import (QAbstractItemView, QFrame, QHBoxLayout, QHeaderView, QLabel, QPushButton, QTableWidget,
                             QTableWidgetItem, QVBoxLayout, QWidget)

import weight_store as ws
from runs_page import Job
from runs_store import RunStore, RunStoreError, parse_rows
from theme import AMBER, BLUE, GREEN, INK, MUTED, PAPER, RED, RULE

NEW_COLOR = "#E08A00"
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


class ResidualPlot(QWidget):
    """실행 순서(가로) 대 추정 - 저울(세로). 한쪽으로 기울면 시간에 따라 값이 밀린다는 뜻."""

    def __init__(self):
        super().__init__()
        self.res, self.cols = [], []
        self.setMinimumHeight(190)

    def set_data(self, rows):
        rows = [r for r in rows if r["est"] is not None]
        self.res = [r["est"] - r["scale_g"] for r in rows]
        self.cols = [BLUE if r["fit"] else NEW_COLOR for r in rows]
        self.weights = [r["scale_g"] for r in rows]
        self.update()

    def paintEvent(self, e):
        p = QPainter(self); p.setRenderHint(QPainter.Antialiasing)
        w, h = self.width(), self.height()
        _box(p, w, h, "실행 순서에 따른 변화", "세로 = 추정 − 저울 (g). 0 에서 한쪽으로 쏠리면 시간에 따라 값이 밀린 것")
        if not self.res:
            p.setPen(QColor(MUTED)); p.setFont(_font(10)); p.drawText(QRectF(0, 0, w, h), Qt.AlignCenter, "값이 없습니다"); return
        left, right, top, bot = 64, w - 24, 46, h - 30
        lim = max(15.0, max(abs(r) for r in self.res) * 1.15)
        X = lambda i: left + (i + 0.5) / len(self.res) * (right - left)
        Y = lambda v: (top + bot) / 2 - v / lim * (bot - top) / 2
        p.setFont(QFont("DejaVu Sans Mono", 8))
        for t in (-lim * 0.9, 0, lim * 0.9):
            p.setPen(QPen(QColor("#E6ECF7" if t else "#B6C3DD"), 1)); p.drawLine(QPointF(left, Y(t)), QPointF(right, Y(t)))
            p.setPen(QColor(MUTED)); p.drawText(QRectF(4, Y(t) - 8, left - 10, 16), Qt.AlignRight | Qt.AlignVCenter, f"{t:+.0f}")
        last_text = -100.0                                                          # 마지막으로 적은 글자의 x (겹치면 건너뜀)
        for i, (r, c) in enumerate(zip(self.res, self.cols)):                      # 같은 무게가 이어지는 구간 이름
            if i == 0 or self.weights[i] != self.weights[i - 1]:
                p.setPen(QPen(QColor(RULE), 1, Qt.DotLine)); p.drawLine(QPointF(X(i) - (right - left) / len(self.res) / 2, top), QPointF(X(i) - (right - left) / len(self.res) / 2, bot))
                if X(i) - last_text >= 36:
                    last_text = X(i)
                    p.setPen(QColor(MUTED)); p.setFont(QFont("DejaVu Sans Mono", 8)); p.drawText(QPointF(X(i) - 2, bot + 14), f"{self.weights[i]:.0f}g")
        for i, (r, c) in enumerate(zip(self.res, self.cols)):
            p.setPen(QPen(QColor(INK), 0.8)); p.setBrush(QColor(c)); p.drawEllipse(QPointF(X(i), Y(r)), 3.6, 3.6)


class JointBars(QWidget):
    """관절 1~6 토크 차이와 저울 무게의 상관(절댓값). 클수록 그 관절이 무게를 잘 반영한다."""

    def __init__(self):
        super().__init__()
        self.vals = [None] * 6
        self.setMinimumHeight(190)

    def set_data(self, vals):
        self.vals = list(vals) if vals else [None] * 6
        self.update()

    def paintEvent(self, e):
        p = QPainter(self); p.setRenderHint(QPainter.Antialiasing)
        w, h = self.width(), self.height()
        _box(p, w, h, "관절별로 무게가 보이는 정도", "관절 토크 변화와 저울 무게의 상관 (1 에 가까울수록 잘 보임)")
        left, right, top, bot = 64, w - 60, 46, h - 14
        rowh = (bot - top) / 6
        p.setFont(_font(9))
        for j, v in enumerate(self.vals):
            y = top + rowh * j
            p.setPen(QColor(INK)); p.drawText(QRectF(14, y, left - 20, rowh), Qt.AlignRight | Qt.AlignVCenter, f"관절 {j + 1}")
            p.setPen(QPen(QColor("#E6ECF7"), 1)); p.setBrush(QColor("#F3F6FC")); p.drawRect(QRectF(left, y + 4, right - left, rowh - 8))
            if v is None:
                continue
            a = abs(v); col = GREEN if a >= 0.9 else AMBER if a >= 0.5 else GRAY
            p.setPen(Qt.NoPen); p.setBrush(QColor(col)); p.drawRect(QRectF(left, y + 4, (right - left) * a, rowh - 8))
            p.setPen(QColor(INK)); p.setFont(QFont("DejaVu Sans Mono", 9, QFont.Bold))
            p.drawText(QRectF(right + 6, y, 52, rowh), Qt.AlignLeft | Qt.AlignVCenter, f"{v:+.2f}"); p.setFont(_font(9))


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
    def __init__(self, store=None):
        super().__init__()
        self.setObjectName("paper")
        self.store = store or RunStore()
        self.jobs, self.cache, self.loaded = [], {}, False
        root = QVBoxLayout(self); root.setContentsMargins(20, 16, 20, 16); root.setSpacing(10)
        head = QHBoxLayout()
        t = QLabel("무게 추정"); t.setObjectName("pageTitle"); head.addWidget(t); head.addStretch()
        btn = QPushButton("새로 계산"); btn.clicked.connect(self.refresh); head.addWidget(btn)
        root.addLayout(head)
        self.status = QLabel(""); self.status.setStyleSheet(f"color:{MUTED}"); root.addWidget(self.status)
        cards = QHBoxLayout(); cards.setSpacing(10)
        self.cards = {}
        for key, title in (("n", "분석한 실행"), ("err", "추정 오차 (RMS)"), ("new", "새로 잰 것만의 오차"), ("z", "비교: Z 힘만 쓸 때")):
            f, v, s = _card(title); self.cards[key] = (v, s); cards.addWidget(f)
        root.addLayout(cards)
        mid = QHBoxLayout(); mid.setSpacing(10)
        self.scatter = ScatterPlot(); mid.addWidget(self.scatter, 3)
        self.table = QTableWidget(0, 6); self.table.setHorizontalHeaderLabels(["저울 무게", "건수", "추정 평균", "흔들림", "추정−저울", "Z만−저울"])
        self.table.setEditTriggers(QAbstractItemView.NoEditTriggers); self.table.setSelectionMode(QAbstractItemView.NoSelection)
        self.table.verticalHeader().setVisible(False); self.table.horizontalHeader().setSectionResizeMode(QHeaderView.Stretch)
        self.table.setMinimumWidth(330); mid.addWidget(self.table, 2)
        root.addLayout(mid, 3)
        low = QHBoxLayout(); low.setSpacing(10)
        self.joints = JointBars(); self.resid = ResidualPlot()
        low.addWidget(self.joints, 2); low.addWidget(self.resid, 3)
        root.addLayout(low, 2)
        self.warn = QLabel(""); self.warn.setWordWrap(True)
        self.warn.setStyleSheet("background:#FFF4D6;border:1px solid #E8C86A;border-radius:4px;padding:8px 12px;color:#5A4300")
        root.addWidget(self.warn)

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

    def _text_of(self, file_id):
        """실행 기록 본문: 로컬 파일 먼저, 없으면 MinIO."""
        path = ws.local_file(file_id)
        if path:
            with open(path, encoding="utf-8") as f:
                return f.read()
        if not self.store.enabled:
            return None
        if not hasattr(self, "_remote"):
            self._remote = {}
            for r in self.store.list_runs():
                if "_pour_unit_" in r["stem"] + "_" and r["result"] == "완료":
                    self._remote[r["stem"][:15]] = r
        r = self._remote.get(file_id)
        return self.store.fetch_text(r) if r else None

    def _work(self):
        items, skipped = [], 0
        if hasattr(self, "_remote"):
            del self._remote
        for r in ws.load_weighed():
            if r["file_id"] not in self.cache:
                text = self._text_of(r["file_id"])
                self.cache[r["file_id"]] = ws.features(parse_rows(text)) if text else None
            ft = self.cache[r["file_id"]]
            if ft is None:                                   # 수집기가 추정에 쓰는 것과 같은 값(실행 기록)으로만 비교한다
                skipped += 1; continue
            items.append({"scale_g": r["scale_g"], "z": ft["z"], "jt": ft["jt"], "started_at": r["started_at"]})
        return items, skipped

    def _done(self, result):
        items, skipped = result
        self.loaded = True
        a = ws.compare(items)
        self.status.setText(f"붓기 반복(pour_unit) 완료 {len(items)}건" + (f" · 실행 기록을 못 찾은 {skipped}건 뺌" if skipped else ""))
        all_, new = a["all"], a["new"]
        scales = [r["scale_g"] for r in a["rows"] if r["est"] is not None]

        def card(key, stats, field, note):
            (v, s) = self.cards[key]
            v.setText(f"±{stats[field]:.0f} g" if stats else "-")
            v.setStyleSheet(f"color:{INK if stats and stats[field] <= 15 else '#B36B00'};border:none;font-size:22px;font-weight:700")
            s.setText(note)
        (v, s) = self.cards["n"]; v.setText(str(len(scales))); s.setText(f"저울 무게 {min(scales):.0f}~{max(scales):.0f} g" if scales else "-")
        card("err", all_, "rms", f"15 g 안 {all_['within']:.0f}% · 치우침 {all_['bias']:+.0f} g" if all_ else "")
        card("new", new, "rms", f"{new['n']}건 · 15 g 안 {new['within']:.0f}%" if new else "아직 없음")
        card("z", all_, "rms_z", "예전 방식, 같은 실행")
        self.scatter.set_data(a["rows"])
        self.resid.set_data(a["rows"])
        self.joints.set_data(a["joint_corr"])
        self.table.setRowCount(len(a["groups"]))
        num = lambda v, fmt: "-" if v is None else fmt.format(v)
        for i, g in enumerate(a["groups"]):
            empty = g["scale_g"] <= ws.EMPTY_MAX_G
            for j, txt in enumerate((f"{g['scale_g']:.0f} g" + (" (빈 병)" if empty else ""), str(g["n"]), num(g["mean"], "{:.0f} g"),
                                     num(g["sd"], "±{:.1f}"), num(g["gap"], "{:+.0f} g"), num(g["gap_z"], "{:+.0f} g"))):
                it = QTableWidgetItem(txt); it.setTextAlignment(Qt.AlignCenter)
                if empty:
                    it.setBackground(QColor("#FFE9A8"))
                self.table.setItem(i, j, it)
        self.warn.setText("<b>알아 둘 것</b><br>" + "<br>".join("· " + w for w in a["warnings"]))

    def _failed(self, msg):
        self.status.setText(msg); self.status.setStyleSheet(f"color:{RED}")
