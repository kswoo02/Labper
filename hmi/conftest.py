"""화면 시험은 진짜 ROS 워커를 띄우지 않는다 (창마다 ROS 노드·스레드를 만들면 서로 부딪쳐 가끔 비정상 종료한다).
창이 쓰는 신호와 슬롯만 가진 가짜 워커로 바꿔 끼운다."""
import os
import sys

os.environ.setdefault("QT_QPA_PLATFORM", "offscreen")
sys.path.insert(0, os.path.dirname(__file__))
from PyQt5.QtCore import QObject, pyqtSignal, pyqtSlot  # noqa: E402

import main  # noqa: E402

class FakeWorker(QObject):
    connection_changed = pyqtSignal(bool)
    data_received = pyqtSignal(dict)
    busy = pyqtSignal(bool)
    task_status = pyqtSignal(dict)
    gripper = pyqtSignal(dict)
    log = pyqtSignal(str, str, str)
    rx_reason = ""

    def __getattr__(self, name):                 # 창이 연결하는 슬롯(pause, stop, jog …)은 아무 일도 하지 않는다
        if name.startswith("_"):
            raise AttributeError(name)
        return lambda *a, **k: None

    @pyqtSlot()
    def shutdown(self):                           # closeEvent 가 QMetaObject.invokeMethod 로 부른다
        pass


main.RobotWorker = FakeWorker
