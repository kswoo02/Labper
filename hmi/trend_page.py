"""'추이' 화면: 프로그램 하나의 최근 실행들을 회차 순서로 늘어놓고 걸린 시간과 결과가 어떻게 변하는지 본다. 읽기 전용이다.
데이터는 MinIO 의 실행 기록(최근 20건). 읽는 일은 느릴 수 있어 별도 스레드(Job)에서 한다."""
from PyQt5.QtCore import Qt
from PyQt5.QtGui import QColor
from PyQt5.QtWidgets import (QAbstractItemView, QFrame, QHBoxLayout, QHeaderView, QLabel, QPushButton, QTableWidget, QTableWidgetItem,
                             QVBoxLayout, QWidget)

from runs_page import RESULT_COLOR, Job
from runs_store import PROGRAM_NAMES, TREND_MAX, RunStore, describe, full_process_only, program_key, trend_items
from theme import INK, MUTED, PAPER, RED, RULE
from widgets import BarChart

OPEN_COLOR = "#9AA6C0"


def _card(title):
    f = QFrame(); f.setObjectName("card"); f.setStyleSheet(f"QFrame#card{{background:{PAPER};border:1px solid {RULE};border-radius:4px;}}")
    lay = QVBoxLayout(f); lay.setContentsMargins(14, 8, 14, 8); lay.setSpacing(0)
    t = QLabel(title); t.setStyleSheet(f"color:{MUTED};border:none;font-size:11px")
    v = QLabel("-"); v.setStyleSheet(f"color:{INK};border:none;font-size:22px;font-weight:700")
    s = QLabel(""); s.setStyleSheet(f"color:{MUTED};border:none;font-size:10px")
    for x in (t, v, s):
        lay.addWidget(x)
    return f, v, s


class TrendPage(QFrame):
    def __init__(self, store=None):
        super().__init__()
        self.setObjectName("paper")
        self.store = store or RunStore()
        self.runs, self.cache, self.jobs = [], {}, []
        root = QVBoxLayout(self); root.setContentsMargins(20, 16, 20, 16); root.setSpacing(10)
        head = QHBoxLayout()
        t = QLabel("추이"); t.setObjectName("pageTitle"); head.addWidget(t); head.addStretch()
        btn = QPushButton("새로고침"); btn.clicked.connect(self.refresh); head.addWidget(btn)
        root.addLayout(head)
        self.status = QLabel(""); self.status.setStyleSheet(f"color:{MUTED}"); root.addWidget(self.status)
        self.body = QVBoxLayout(); self.body.setSpacing(12); root.addLayout(self.body, 1)
        self.names, self.checked, self.blocks = [], set(), {}

    def showEvent(self, e):
        super().showEvent(e)
        if not self.runs and not self.jobs:
            self.refresh()

    def _start(self, fn, ok, fail):
        job = Job(fn, self)
        job.done.connect(ok); job.failed.connect(fail)
        job.finished.connect(lambda j=job: self.jobs.remove(j) if j in self.jobs else None)
        self.jobs.append(job); job.start()

    def refresh(self):
        if not self.store.enabled:
            self.status.setText("MinIO 접속 정보가 없습니다 (.env 의 RD2_S3_* 를 확인하세요)"); self.status.setStyleSheet(f"color:{RED}")
            return
        self.status.setText("불러오는 중..."); self.status.setStyleSheet(f"color:{MUTED}")
        self.cache = {}
        self._start(self.store.list_runs, self._listed, self._failed)

    def _listed(self, runs):
        self.runs = runs = full_process_only(runs)          # 전체 과정만 본다 (사용자 요청)
        names = []
        for r in runs:
            k = program_key(r)
            if k not in names:
                names.append(k)
        self.names = names
        self.checked = set(names)
        self.status.setText("" if names else "아직 저장된 실행이 없습니다")
        self._load_programs()

    def _load_programs(self):
        sel = [r for k in self.names if k in self.checked for r in [x for x in self.runs if program_key(x) == k][:TREND_MAX]]
        need = [r for r in sel if r["key"] not in self.cache]
        self.status.setText("불러오는 중..." if need else "")

        def work():
            return {r["key"]: self.store.fetch(r) for r in need}
        self._start(work, self._loaded, self._failed)

    def _block(self, key):
        """프로그램 하나의 요약 칸·막대 그래프·실행 목록 묶음 (없으면 만든다)."""
        if key not in self.blocks:
            w = QWidget(); lay = QVBoxLayout(w); lay.setContentsMargins(0, 0, 0, 0); lay.setSpacing(8)
            row = QHBoxLayout(); row.setSpacing(10)
            cards = {}
            for k, title in (("n", "지금까지 실행"), ("ok", "완료"), ("stop", "중단"), ("bad", "오류·끊김"), ("avg", "완료 평균 시간")):
                f, v, sub = _card(title); cards[k] = (v, sub); row.addWidget(f)
            lay.addLayout(row)
            chart = BarChart(); chart.setMinimumHeight(230)
            lay.addWidget(chart, 3)
            table = QTableWidget(0, 4); table.setHorizontalHeaderLabels(["시작 시각", "결과", "걸린 시간", "끝난 단계 (멈췄다면 어디서 멈췄는지)"])
            table.setEditTriggers(QAbstractItemView.NoEditTriggers); table.setSelectionMode(QAbstractItemView.NoSelection)
            table.verticalHeader().setVisible(False); table.setMinimumHeight(220)
            hh = table.horizontalHeader(); hh.setSectionResizeMode(QHeaderView.ResizeToContents); hh.setSectionResizeMode(3, QHeaderView.Stretch)
            lay.addWidget(table, 2)
            self.blocks[key] = (w, cards, chart, table)
        return self.blocks[key]

    def _loaded(self, got):
        self.cache.update(got)
        self.status.setText("")
        while self.body.count():
            self.body.takeAt(0)
        for k, (w, *_) in self.blocks.items():
            w.setVisible(False)
        for k in [n for n in self.names if n in self.checked]:
            w, cards, chart, table = self._block(k)
            self.body.addWidget(w, 1); w.setVisible(True)
            self._fill(k, cards, chart, table)
        if not self.checked:
            self.status.setText("아직 저장된 실행이 없습니다")

    def _fill(self, prog, cards, chart, table):
        name = PROGRAM_NAMES.get(prog, prog)
        items = trend_items(self.runs, self.cache, prog)
        labels, vals, cols = [], [], []
        whens = [describe(it["run"])["when"].split(" ") for it in items]       # ["12월", "12일", "13:56"]
        days = {tuple(w[:2]) for w in whens}
        for it, when in zip(items, whens):
            labels.append(("" if len(days) == 1 else when[0][:-1] + "/" + when[1][:-1] + "\n") + when[2] if len(when) == 3 else it["run"]["stem"][:8])
            vals.append(it["seconds"])
            cols.append(RESULT_COLOR.get(it["result"], OPEN_COLOR))
        chart.set_data(labels, vals, cols, f"{name} 걸린 시간", "초",
                       [(n, c) for n, c in (("완료", RESULT_COLOR["완료"]), ("중단", RESULT_COLOR["중단"]), ("오류·끊김", RESULT_COLOR["오류"]))])
        n = len(items); ok = [i for i in items if i["result"] == "완료"]
        bad = sum(1 for i in items if i["result"] in ("오류", "끊김"))
        stop = sum(1 for i in items if i["result"] == "중단")
        secs = [i["seconds"] for i in ok if i["seconds"] is not None]
        pct = lambda k: f"{100 * k // n}%" if n else ""
        for key, text, note in (("n", str(n), ""), ("ok", str(len(ok)), pct(len(ok))), ("stop", str(stop), pct(stop)), ("bad", str(bad), pct(bad)),
                                ("avg", f"{sum(secs) / len(secs):.0f}초" if secs else "-",
                                 f"가장 빠름 {min(secs):.0f} · 가장 느림 {max(secs):.0f}" if secs else "")):
            v, s_ = cards[key]; v.setText(text); s_.setText(note)
        table.setRowCount(n)
        for i, (it, when) in enumerate(zip(reversed(items), reversed(whens))):          # 최근 것이 위
            res = it["result"]
            cells = (" ".join(when), res, "-" if it["seconds"] is None else f"{it['seconds']:.0f}초", it["phase"] or "-")
            for j, txt in enumerate(cells):
                cell = QTableWidgetItem(txt); cell.setTextAlignment(Qt.AlignCenter if j < 3 else Qt.AlignLeft | Qt.AlignVCenter)
                if j == 1:
                    cell.setForeground(QColor(RESULT_COLOR.get(res, OPEN_COLOR)))
                table.setItem(i, j, cell)

    def _failed(self, msg):
        self.status.setText(msg); self.status.setStyleSheet(f"color:{RED}")
