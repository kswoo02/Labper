"""맨 위 에러 알람 줄이 원인이 풀리면 사라지는지 (화면 없이)."""
import os
import sys
import time

os.environ.setdefault("QT_QPA_PLATFORM", "offscreen")
sys.path.insert(0, os.path.dirname(__file__))
from PyQt5.QtWidgets import QApplication  # noqa: E402

app = QApplication.instance() or QApplication(sys.argv)
import main  # noqa: E402


def window():
    w = main.MainWindow(); w.show(); app.processEvents()
    return w


def test_collision_banner_goes_away_when_collision_clears():
    w = window()
    w._collision = True
    w.add_log("ERROR", "충돌 감지")
    assert w.alarm_banner.isVisible()
    w._refresh_banner(); assert w.alarm_banner.isVisible()         # 아직 충돌 중
    w._collision = False
    w._refresh_banner(); assert not w.alarm_banner.isVisible()
    w.close()


def test_state_banner_goes_away_when_state_recovers():
    w = window()
    w._state = "SAFE_STOP"
    w.add_log("ERROR", "상태: 보호 정지")
    assert w.alarm_banner.isVisible()
    w._state = "STANDBY"
    w._refresh_banner(); assert not w.alarm_banner.isVisible()
    w.close()


def test_one_shot_error_banner_times_out():
    w = window()
    w.add_log("ERROR", "작업 오류: 어떤 일")
    w._refresh_banner(); assert w.alarm_banner.isVisible()
    w._banner_still = lambda: False                                # 10초가 지난 것으로 본다
    w._refresh_banner(); assert not w.alarm_banner.isVisible()
    w.close()


def test_banner_shows_short_text_for_long_task_error():
    long = ("작업 오류: 오류로 멈춤: 그리퍼가 무언가를 잡고 있음: 이대로 시작하면 벌리면서 떨어뜨림 / "
            "!! 정지를 확인하지 못함: 비상정지 버튼을 누르세요 !! / 기록: full_runs.csv (멈춘 단계: hand_x)")
    assert main.MainWindow._banner_text(long) == "작업 오류 · 비상정지를 누르세요"
    assert main.MainWindow._banner_text("작업 오류: 오류로 멈춤: 길다 길다 길다") == "작업 오류"
    assert main.MainWindow._banner_text("충돌 감지") == "충돌 감지"
