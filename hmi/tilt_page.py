"""'기울기 힘' 화면: 시험 프로그램 tilt_probe 가 병을 기울이며 읽은 손끝 힘을 그래프로 본다. 읽기 전용이다.
데이터: 로컬 녹화(backend/data/runs, 녹화 중인 파일도 2초마다 다시 읽음) + 로컬에 없는 것은 MinIO. 계산은 tilt_store.py."""
import math
import os

from PyQt5.QtCore import QPointF, QRectF, Qt, QTimer
from PyQt5.QtGui import QColor, QFont, QPainter, QPen, QPolygonF
from PyQt5.QtWidgets import (QAbstractItemView, QComboBox, QFrame, QHBoxLayout, QHeaderView, QLabel, QPushButton,
                             QTableWidget, QTableWidgetItem, QVBoxLayout, QWidget)

import tilt_store as ts
from runs_page import Job
from runs_store import RunStore, describe
from theme import MUTED, RED
from weight_page import _box, _font

REP_COLORS = ["#1F56E0", "#E08A00", "#1E9E62", "#C8382F", "#7A4FD0", "#0B8FA8", "#A0522D", "#D0408C", "#5E6B85", "#8A9A00"]
VALUES = (("Fz 변화 (g)", lambda s: s["dz_g"]), ("Fx (N)", lambda s: s["f"][0]), ("Fy (N)", lambda s: s["f"][1]),
          ("Fz (N)", lambda s: s["f"][2]), ("J6 각도 (도)", lambda s: s["j6"]), ("기울기 (도)", lambda s: s["tilt"]))


def _ticks(lo, hi, n=5):
    """1·2·5 배수 눈금 (값 폭이 수백~수천이어도 n 개 안팎이 되게)."""
    raw = ((hi - lo) or 1.0) / n
    base = 10.0 ** math.floor(math.log10(raw))
    step = next(base * m for m in (1, 2, 5, 10) if base * m >= raw)
    return [k * step for k in range(math.ceil(lo / step - 1e-9), math.floor(hi / step + 1e-9) + 1)]


class LinePlot(QWidget):
    """선 여러 개. series: [(색, 점선 여부, [(x, y)])]. 색 = 반복."""

    def __init__(self, title, sub):
        super().__init__()
        self.title, self.sub, self.series, self.xlabel = title, sub, [], ""
        self.setMinimumHeight(250)

    def set_data(self, series, xlabel, title=None):
        self.series, self.xlabel, self.title = series, xlabel, title or self.title
        self.update()

    def paintEvent(self, e):
        p = QPainter(self); p.setRenderHint(QPainter.Antialiasing)
        w, h = self.width(), self.height()
        _box(p, w, h, self.title, self.sub)
        pts = [q for _, _, line in self.series for q in line]
        if not pts:
            p.setPen(QColor(MUTED)); p.setFont(_font(10)); p.drawText(QRectF(0, 0, w, h), Qt.AlignCenter, "값이 없습니다"); return
        left, right, top, bot = 64, w - 24, 46, h - 38
        x0, x1 = min(q[0] for q in pts), max(q[0] for q in pts)
        y0, y1 = min(q[1] for q in pts), max(q[1] for q in pts)
        x1 = x1 if x1 > x0 else x0 + 1
        pad = (y1 - y0) * 0.08 or 1.0
        y0, y1 = y0 - pad, y1 + pad
        X = lambda v: left + (v - x0) / (x1 - x0) * (right - left)
        Y = lambda v: bot - (v - y0) / (y1 - y0) * (bot - top)
        p.setFont(QFont("DejaVu Sans Mono", 8))
        for t in _ticks(x0, x1, 8):
            p.setPen(QPen(QColor("#E6ECF7"), 1)); p.drawLine(QPointF(X(t), top), QPointF(X(t), bot))
            p.setPen(QColor(MUTED)); p.drawText(QRectF(X(t) - 30, bot + 4, 60, 14), Qt.AlignCenter, f"{t:g}")
        for t in _ticks(y0, y1, 5):
            p.setPen(QPen(QColor("#E6ECF7"), 1)); p.drawLine(QPointF(left, Y(t)), QPointF(right, Y(t)))
            p.setPen(QColor(MUTED)); p.drawText(QRectF(4, Y(t) - 8, left - 10, 16), Qt.AlignRight | Qt.AlignVCenter, f"{t:g}")
        p.setPen(QColor(MUTED)); p.setFont(_font(9)); p.drawText(QRectF(left, h - 18, right - left, 14), Qt.AlignCenter, self.xlabel)
        p.setBrush(Qt.NoBrush)
        for color, dashed, line in self.series:
            p.setPen(QPen(QColor(color), 1.5, Qt.DashLine if dashed else Qt.SolidLine))
            p.drawPolyline(QPolygonF([QPointF(X(x), Y(y)) for x, y in line]))


class TiltPage(QFrame):
    def __init__(self, store=None, runs_dir=None):
        super().__init__()
        self.setObjectName("paper")
        self.store = store or RunStore()
        self.runs_dir = runs_dir
        self.runs, self.remote, self.jobs = [], {}, []        # remote: stem -> MinIO 실행 (로컬에 없는 것)
        self.cache = {}                                       # stem -> (파일 크기, 값 목록)
        self.samples = []
        root = QVBoxLayout(self); root.setContentsMargins(20, 16, 20, 16); root.setSpacing(10)
        head = QHBoxLayout()
        t = QLabel("기울기 힘 시험"); t.setObjectName("pageTitle"); head.addWidget(t); head.addStretch()
        self.run_box = QComboBox(); self.run_box.setMinimumWidth(300); self.run_box.currentIndexChanged.connect(lambda _: self.show_run()); head.addWidget(self.run_box)
        btn = QPushButton("새로 읽기"); btn.clicked.connect(self.refresh); head.addWidget(btn)
        root.addLayout(head)
        self.status = QLabel(""); self.status.setStyleSheet(f"color:{MUTED}"); root.addWidget(self.status)
        self.legend = QLabel(""); root.addWidget(self.legend)
        self.angle = LinePlot("기울기 각도에 따른 Fz 변화 (g)", "실선 = 기울이기·유지, 점선 = 세우기 · 0 = 그 반복의 세운 자세")
        root.addWidget(self.angle, 3)
        pick = QHBoxLayout(); pick.addWidget(QLabel("시간 그래프에 볼 값")); self.value_box = QComboBox()
        self.value_box.addItems([v[0] for v in VALUES]); self.value_box.currentIndexChanged.connect(lambda _: self._draw_time()); pick.addWidget(self.value_box); pick.addStretch()
        root.addLayout(pick)
        self.time = LinePlot("시간에 따른 값", "반복끼리 겹쳐 그림 · 선이 끊긴 곳은 읽은 값이 없는 구간")
        root.addWidget(self.time, 3)
        self.table = QTableWidget(0, 5); self.table.setHorizontalHeaderLabels(["반복", "읽은 수", "최대 기울기 Fz 변화", "유지 중 흔들림", "전체 최소 ~ 최대"])
        self.table.setEditTriggers(QAbstractItemView.NoEditTriggers); self.table.setSelectionMode(QAbstractItemView.NoSelection)
        self.table.verticalHeader().setVisible(False); self.table.horizontalHeader().setSectionResizeMode(QHeaderView.Stretch)
        self.table.setMinimumHeight(190); root.addWidget(self.table, 1)
        self.timer = QTimer(self); self.timer.setInterval(2000); self.timer.timeout.connect(self._tick)

    def showEvent(self, e):
        super().showEvent(e)
        self.timer.start()
        if not self.runs:
            self.refresh()

    def hideEvent(self, e):
        super().hideEvent(e)
        self.timer.stop()

    def refresh(self):
        """로컬 목록을 바로 보여 주고, MinIO 목록은 뒤에서 받아 로컬에 없는 것을 더한다."""
        self.cache.clear()
        self._fill(ts.local_runs(self.runs_dir))
        if self.store.enabled and not self.jobs:
            self._job(lambda: [r for r in self.store.list_runs() if ts.NAME + "_" in r["stem"] + "_"], self._got_remote)

    def _job(self, fn, done):
        job = Job(fn, self)
        job.done.connect(done); job.failed.connect(self._failed)
        job.finished.connect(lambda j=job: self.jobs.remove(j) if j in self.jobs else None)
        self.jobs.append(job); job.start()

    def _got_remote(self, runs):
        self.remote = {r["stem"]: r for r in runs}
        self._fill(ts.local_runs(self.runs_dir))

    def _fill(self, local):
        have = {r["stem"][:15] for r in local}
        runs = local + [{"stem": r["stem"], "path": None, "result": r["result"]} for r in self.remote.values() if r["stem"][:15] not in have]
        runs.sort(key=lambda r: r["stem"], reverse=True)
        old = self.run_box.currentData()
        newest_changed = bool(self.runs and runs and runs[0]["stem"][:15] != self.runs[0]["stem"][:15])
        self.runs = runs
        self.run_box.blockSignals(True); self.run_box.clear()
        for r in runs:
            d = describe(r)
            self.run_box.addItem(f"{d['full'] or r['stem']} · {r['result']}" + ("" if r["path"] else " (MinIO)"), r["stem"][:15])
        i = self.run_box.findData(old)
        self.run_box.setCurrentIndex(0 if newest_changed or i < 0 else i)        # 새 실행이 시작되면 그쪽으로
        self.run_box.blockSignals(False)
        self.show_run()

    def _tick(self):
        local = ts.local_runs(self.runs_dir)
        if [r["stem"] for r in local] != [r["stem"] for r in self.runs if r["path"]]:
            self._fill(local)
        else:
            self.show_run(only_if_grown=True)

    def _current(self):
        i = self.run_box.currentIndex()
        return self.runs[i] if 0 <= i < len(self.runs) else None

    def show_run(self, only_if_grown=False):
        r = self._current()
        if not r:
            self._set([], "tilt_probe 녹화가 없습니다"); return
        stem = r["stem"]
        if r["path"]:
            try:
                size = os.path.getsize(r["path"])
                if self.cache.get(stem, (None,))[0] == size:
                    if only_if_grown:
                        return
                else:
                    with open(r["path"], encoding="utf-8", errors="replace") as f:
                        self.cache[stem] = (size, ts.read_probe(f.read()))
            except OSError:
                return                                        # 이름이 바뀌는 순간: 다음 tick 에 다시
        elif stem not in self.cache:
            if only_if_grown:
                return
            run = self.remote[stem]
            self._set([], "MinIO 에서 읽는 중...")
            self._job(lambda: (stem, ts.read_probe(self.store.fetch_text(run))), self._got_text)
            return
        self._set(self.cache[stem][1], None if self.cache[stem][1] else "이 녹화에는 기울기 시험 값(probe)이 없습니다")

    def _got_text(self, result):
        stem, samples = result
        self.cache[stem] = (None, samples)
        r = self._current()
        if r and r["stem"] == stem:
            self.show_run()

    def _reps(self):
        return sorted({s["rep"] for s in self.samples})

    def _draw_time(self):
        name, get = VALUES[self.value_box.currentIndex()]
        by_time = any(s["t"] > 0 for s in self.samples)       # 계단 방식은 시간을 안 남김 -> 읽은 순서로
        series = [(REP_COLORS[i % len(REP_COLORS)], False, [(s["t"] if by_time else s["k"], get(s)) for s in part])
                  for i, rep in enumerate(self._reps()) for part in ts.split_gaps([s for s in self.samples if s["rep"] == rep])]
        self.time.set_data(series, "반복 시작부터 시간 (초)" if by_time else "읽은 순서", f"시간에 따른 {name}")

    def _set(self, samples, message):
        self.samples = samples
        reps = self._reps()
        angle = []
        for i, rep in enumerate(reps):
            mine = [s for s in samples if s["rep"] == rep]
            color = REP_COLORS[i % len(REP_COLORS)]
            for part in ts.split_gaps(mine):
                angle.append((color, False, [(s["tilt"], s["dz_g"]) for s in part if s["way"] != "back"]))
                angle.append((color, True, [(s["tilt"], s["dz_g"]) for s in part if s["way"] == "back"]))
        self.angle.set_data(angle, "기울기 (도)")
        self._draw_time()
        self.legend.setText("&nbsp;&nbsp;".join(f"<span style='color:{REP_COLORS[i % len(REP_COLORS)]}'>━━ {rep}회</span>" for i, rep in enumerate(reps)))
        rows = ts.stats(samples)
        self.table.setRowCount(len(rows))
        for i, g in enumerate(rows):
            texts = (f"{g['rep']}회", str(g["n"]), "-" if g["hold"] is None else f"{g['hold']:+.0f} g",
                     "-" if g["hold_sd"] is None else f"±{g['hold_sd']:.1f} g", f"{g['min']:+.0f} ~ {g['max']:+.0f} g")
            for j, txt in enumerate(texts):
                it = QTableWidgetItem(txt); it.setTextAlignment(Qt.AlignCenter); self.table.setItem(i, j, it)
        if message is None:
            bottle = samples[0]["bottle_g"]
            spread = ts.hold_spread(rows)
            message = f"읽은 값 {len(samples)}개" + (f" · 입력한 병 무게 {bottle:g} g" if bottle else "") + \
                      (f" · 최대 기울기에서 반복끼리 차이 {spread:.0f} g" if spread is not None else "")
        self.status.setText(message); self.status.setStyleSheet(f"color:{MUTED}")

    def _failed(self, msg):
        self.status.setText(msg); self.status.setStyleSheet(f"color:{RED}")
