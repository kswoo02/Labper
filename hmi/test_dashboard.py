"""대시보드 글자 정리 (화면 없이): 같은 글자를 여러 곳에 두지 않고, 진행 목록은 통 확인 ~ 완료까지."""
import os
import sys
import time

os.environ.setdefault("QT_QPA_PLATFORM", "offscreen")
sys.path.insert(0, os.path.dirname(__file__))
from PyQt5.QtWidgets import QApplication  # noqa: E402

app = QApplication.instance() or QApplication(sys.argv)
import main  # noqa: E402

CUR = {"name": "full_process", "label": "전체 과정", "phase": "shake_12 손목 돌려 섞기", "num": 212, "total": 0,
       "text": "손목 돌려 섞기", "part": "섞기", "step": 12, "elapsed": 412.0, "phase_elapsed": 3.0}


def window():
    w = main.MainWindow(); w.show(); app.processEvents()
    return w


def test_band_names_the_process_and_card_does_not_repeat_it():
    w = window()
    w._apply_state("STANDBY"); w._update_job({"cur": CUR, "last": None}); w._refresh_band("STANDBY", CUR)
    assert w.lbl_state.text() == "전체 과정 · 섞기"               # 맨 위 띠: 어떤 과정인지
    assert w.lbl_sub.text() == "12단계  손목 돌려 섞기"            # 그리고 어느 단계인지
    assert w.lbl_job.text() == "전체 과정"
    assert "섞기" not in w.lbl_job_phase.text() and w.lbl_job_phase.text().startswith("경과")      # 카드는 단계 글자 대신 시간
    w._on_conn(True)
    assert "로봇 연결됨" in w.conn.text() and main.BAND_GREEN in w.conn.styleSheet()                # 연결 표시는 맨 위 띠에 초록
    w.close()


def test_strip_runs_from_check_to_done():
    w = window()
    assert list(w.step_chips) == ["check", "open", "pour", "lid", "shake", "hand", "done"]   # 닦기는 따로 (웹과 같게)
    w._update_job({"cur": None, "last": {"name": "full_process", "result": "완료", "at": time.time()}})
    assert w.step_strip.isVisible() and all(c.text().startswith("✓") for c in w.step_chips.values())
    w._update_job({"cur": None, "last": {"name": "slot_move", "result": "완료", "at": time.time()}})
    assert not w.step_strip.isVisible()                          # 통합 실행이 아니면 목록을 숨김
    w.close()


def test_cup_row_folds_while_running_and_alarm_badge_is_a_number():
    w = window()
    for k in ("a", "b"):
        w.pick_btn[k].setChecked(True)
    w.task.status = {"state": "running"}; w.task.at = time.monotonic(); w._update_task()
    assert not w.pick_row.isVisible() and w.lbl_pick_sum.isVisible() and "A 50 g" in w.lbl_pick_sum.text()
    w._alarm_unseen = 3; w._update_nav_badge()
    assert w.menu.item(main.PAGE_ALARM).data(main.Qt.UserRole) == 3 and w.menu.item(main.PAGE_ALARM).text() == "알람"
    w.close()


def test_alarm_banner_has_no_context_tail():
    w = window()
    w.add_log("ERROR", "충돌 감지")
    assert "[작업" not in w.lbl_banner.text() and "충돌 감지" in w.lbl_banner.text()
    w.close()


def test_comm_summary_says_ok_or_which_are_down():
    from config import SOURCES
    w = window()
    ok = [{"key": k[0], "age": 0.3, "hz": 10.0, "fail": 0} for k in SOURCES]
    w._update_flow(ok)
    assert "통신 정상" in w.lbl_flow_sum.text() and "통신 정상" in w.lbl_comm_chip.text()
    bad = [dict(x) for x in ok]; bad[6]["age"] = None                 # system/get_robot_state 가 끊김
    w._update_flow(bad)
    assert "통신 이상 · 1개 끊김" in w.lbl_flow_sum.text() and "로봇 상태" in w.lbl_flow_sum.text()
    assert "통신 이상" in w.lbl_comm_chip.text()
    event = [dict(x) for x in ok]; event[3]["age"] = None; event[4]["age"] = None      # 일 생길 때만 오는 /error, /robot_disconnection 은 안 와도 정상
    w._update_flow(event)
    assert "통신 정상" in w.lbl_flow_sum.text()
    unused = [dict(x) for x in ok]; unused[2]["age"] = None           # 화면에서 안 쓰는 확인용 항목은 이상으로 세지 않음
    w._update_flow(unused)
    assert "통신 정상" in w.lbl_flow_sum.text()
    w.close()


def test_cup_page_labels_and_colors():
    import cup_page
    assert cup_page.run_label("20261216_120015") == "12/16 12:00" and cup_page.run_label("abc") == "abc"
    assert cup_page.err_color(1.0) == cup_page.GREEN and cup_page.err_color(-9.0) == cup_page.RED
    page = cup_page.CupWeightPage()
    rows = [{"run_id": "20261216_120015", "n": 1, "robot_total": 123.0, "scale_g": 123.0, "err": 0.0},
            {"run_id": "20261216_113900", "n": 2, "robot_total": 170.0, "scale_g": 160.0, "err": 10.0}]
    page._done((rows, {"bias": 5.0, "rms": 7.0, "n": 2}, "x"))
    assert page.v_n.text() == "2건" and page.table.item(0, 0).text() == "12/16 12:00"
    assert page.table.item(1, 4).foreground().color().name().lower() == cup_page.RED.lower()
    assert page.plot.pts == [(123.0, 123.0, 0.0), (160.0, 170.0, 10.0)]          # (저울, 로봇 추정, 오차)
    page._done(([], None, "x"))
    assert "기록이 없습니다" in page.status.text() and not page.mid.isVisible() and page.plot.pts == []


def test_band_dot_is_green_normally_and_red_when_dangerous():
    w = window()
    for key in ("STANDBY", "MOVING", "PAUSED"):
        w._apply_state(key)
        assert "#22C55E" in w.lbl_dot.styleSheet(), key
    for key in ("EMERGENCY_STOP", "SAFE_STOP", "NO_DATA"):
        w._apply_state(key)
        assert "#9E0F16" in w.lbl_dot.styleSheet(), key
    w._apply_state("MOVING")
    w._collision = True; w._update_dot()                  # 충돌이 감지되면 상태가 정상이어도 빨강
    assert "#9E0F16" in w.lbl_dot.styleSheet()
    w._collision = False; w._update_dot()
    assert "#22C55E" in w.lbl_dot.styleSheet()
    w.close()
