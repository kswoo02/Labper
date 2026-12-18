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


BAND_COLORS = (("#2E6BE6", "100 미만", 0.0), ("#1F9D6B", "100~150", 100.0), ("#E0A100", "150~200", 150.0), ("#D64545", "200 이상", 200.0))   # 붓기 전 컵 자갈 (g)


class AnglePlot(QWidget):
    """기울인 각도(가로)와 나온 양(세로)을 점으로 찍는다. 붓기 번째(1번째, 2번째, 3번째 이상)마다 칸을 따로 그려 몇 번째에서 어땠는지 보인다.
    가로 눈금은 칸마다 같고, 세로 눈금은 칸마다 다르다 (첫 붓기는 많이, 뒤는 조금 나오므로). 점 색은 붓기 전 컵에 있던 자갈 양."""
    PANELS = ((1, "1번째 붓기"), (2, "2번째 붓기"), (3, "3번째 이상"))

    def __init__(self, xlabel="기울인 각도 (°) · 점 색 = 붓기 전 컵 자갈 (g)", ylabel="나온 양 (g)"):
        super().__init__()
        self.xlabel, self.ylabel, self.pts = xlabel, ylabel, []          # pts: [(각도, 나온 양, 컵 자갈, 번째)]
        self.setMinimumSize(300, 520)

    def set_points(self, pts):
        self.pts = [p for p in pts if None not in p]; self.update()

    @staticmethod
    def color_of(cup):
        c = BAND_COLORS[0][0]
        for col, _name, lo in BAND_COLORS:
            if cup >= lo:
                c = col
        return c

    def paintEvent(self, _e):
        p = QPainter(self); p.setRenderHint(QPainter.Antialiasing)
        w, h = self.width(), self.height()
        L, R, T, B, GAP = 52, 14, 28, 40, 10
        p.fillRect(self.rect(), QColor("white"))
        f = QFont(self.font()); f.setPixelSize(12); p.setFont(f)
        lx = L                                                          # 맨 위 한 줄 범례
        for col, name, _lo in BAND_COLORS:
            p.setPen(Qt.NoPen); p.setBrush(QColor(col)); p.drawEllipse(QPointF(lx + 5, 12), 5, 5)
            p.setPen(QColor(INK)); p.drawText(QRectF(lx + 14, 4, 70, 16), Qt.AlignLeft | Qt.AlignVCenter, name)
            lx += (w - L - R) / len(BAND_COLORS)
        if not self.pts:
            return
        n_pan = len(self.PANELS)
        ph = (h - T - B - GAP * (n_pan - 1)) / n_pan
        xs = [x for x, _, _, _ in self.pts]
        x0, x1 = min(xs) - 0.5, max(xs) + 0.5
        for k, (num, title) in enumerate(self.PANELS):
            pts = [q for q in self.pts if (q[3] == num if num < 3 else q[3] >= 3)]
            box = QRectF(L, T + k * (ph + GAP), w - L - R, ph)
            p.setPen(QPen(QColor("#E3E9F5"), 1)); p.setBrush(Qt.NoBrush); p.drawRect(box)
            ys = [q[1] for q in pts]
            y0, y1 = min(0.0, min(ys, default=0.0)), max(max(ys, default=0.0) * 1.1 + 1.0, 10.0)
            mx = lambda v, b=box: b.left() + (v - x0) / (x1 - x0) * b.width()
            my = lambda v, b=box, a=y0, z=y1: b.bottom() - (v - a) / (z - a) * b.height()
            for i in range(5):
                vx = x0 + (x1 - x0) * i / 4
                p.setPen(QPen(QColor("#E3E9F5"), 1)); p.drawLine(QPointF(mx(vx), box.top()), QPointF(mx(vx), box.bottom()))
                if k == n_pan - 1:
                    p.setPen(QColor(MUTED)); p.drawText(QRectF(mx(vx) - 24, box.bottom() + 3, 48, 16), Qt.AlignCenter, f"{vx:.0f}")
            for i in range(3):
                vy = y0 + (y1 - y0) * i / 2
                p.setPen(QPen(QColor("#E3E9F5"), 1)); p.drawLine(QPointF(box.left(), my(vy)), QPointF(box.right(), my(vy)))
                p.setPen(QColor(MUTED)); p.drawText(QRectF(0, my(vy) - 8, L - 6, 16), Qt.AlignRight | Qt.AlignVCenter, f"{vy:.0f}")
            p.setPen(QPen(QColor("white"), 1.2))
            for x, y, cup, _n in pts:
                col = QColor(self.color_of(cup)); col.setAlpha(190)
                p.setBrush(col); p.drawEllipse(QPointF(mx(x), my(y)), 4.5, 4.5)
            p.setPen(QColor(INK)); fb = QFont(f); fb.setBold(True); p.setFont(fb)
            p.drawText(QRectF(box.left() + 6, box.top() + 3, 200, 16), Qt.AlignLeft | Qt.AlignVCenter, f"{title} · {len(pts)}건")
            p.setFont(f)
        p.setPen(QColor(INK))
        p.drawText(QRectF(L, h - 20, w - L - R, 18), Qt.AlignCenter, self.xlabel)
        p.save(); p.translate(14, T + (h - T - B) / 2); p.rotate(-90)
        p.drawText(QRectF(-(h - T - B) / 2, -8, h - T - B, 16), Qt.AlignCenter, self.ylabel); p.restore()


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
    COLOR_LAST = True                  # 마지막 칸(오차)을 크기에 따라 색칠할지
    STAGE_TABLE = True                 # 개선 구간별 오차 표를 보일지 (줄에 err 가 있을 때만). 마지막 줄이 지금 쓰는 방법

    def make_plot(self):
        return ScatterPlot(self.XLABEL, self.YLABEL)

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
        self.stage_table = _table(["개선 구간", "건수", "평균 오차(g)", "흩어짐 RMS(g)"])         # 개선하면서 시험했으니 구간마다 어떻게 달라졌는지
        self.stage_table.setFixedHeight(34 * (len(cup_store.STAGES) + 1) + 4); self.stage_table.setVisible(False)
        root.addWidget(self.stage_table)
        self.plot = self.make_plot()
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
        self.stage_table.setVisible(bool(rows) and self.STAGE_TABLE)
        if rows and self.STAGE_TABLE:
            stages = cup_store.stage_stats(rows)
            self.stage_table.setRowCount(len(stages))
            for i, g in enumerate(stages):
                cells = [g["label"], f"{g['n']}건", "" if g["bias"] is None else f"{g['bias']:+.1f}", "" if g["rms"] is None else f"±{g['rms']:.1f}"]
                for c, v in enumerate(cells):
                    self.stage_table.setItem(i, c, _cell(v, color=err_color(g["rms"]) if c == 3 and g["rms"] is not None else None, right=c != 0))
                self.stage_table.setRowHeight(i, 34)
        self.plot.set_points(self.points(r) for r in rows)
        self.table.setRowCount(len(rows))
        for i, r in enumerate(rows):
            for c, v in enumerate(self.cells(r)):
                last = c == len(self.COLS) - 1                      # 마지막 칸은 오차: 크기에 따라 색을 입힌다
                self.table.setItem(i, c, _cell(v, color=err_color(r["err"]) if last and self.COLOR_LAST else None, right=c not in (0, 1)))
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


class CupAnglePage(_CupErrorPage):
    """로봇이 각도를 정할 때 보는 표를 그대로 보여 준다: 몇 번째 붓기에서 컵에 자갈이 몇 g 일 때 몇 도로 기울였더니 몇 g 나왔나."""
    TITLE = "붓는 각도 표 (컵)"
    COLS = ["번째", "컵 자갈(g)", "각도(°)", "나온 양(g)", "실행"]
    MAKE = staticmethod(cup_store.angle_rows)
    COLOR_LAST = False
    STAGE_TABLE = False                                    # 이 표의 줄에는 오차가 없다

    def make_plot(self):
        return AnglePlot()

    @staticmethod
    def points(r):
        return r["deg"], r["poured"], r["cup_before"], r["n"]

    @staticmethod
    def cells(r):
        return [_fmt(r["n"], 0), _fmt(r["cup_before"], 0), _fmt(r["deg"]), _fmt(r["poured"]), run_label(r["run_id"])]
