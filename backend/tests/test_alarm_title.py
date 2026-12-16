import os
import sys
from types import SimpleNamespace

sys.path.insert(0, os.path.join(os.path.dirname(__file__), "..", "app"))
from robot import DsrDriver  # noqa: E402


def msg(level, code, text):
    return SimpleNamespace(level=level, group=2, code=code, msg1=text, msg2="", msg3="")


def test_known_code_gets_korean_title_and_unknown_gets_generic():
    d = DsrDriver()
    d._on_alarm(msg(2, 9011, "Collision occurred at Joint Axis1 ..."))
    assert d.alarm()["title"] == "충돌이 감지되었습니다"
    d._on_alarm(msg(3, 7170, "0"))
    assert d.alarm()["title"] == "로봇 오류가 발생했습니다" and d.alarm()["code"] == 7170
    d._on_alarm(msg(1, 3205, "info"))                      # 정보는 알람이 아님
    assert d.alarm()["code"] == 7170
