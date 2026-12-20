# -*- coding: utf-8 -*-
"""상주 실행기: 한 번 켜지면 계속 떠 있으면서 web_runner 가 보내는 작업(full_fast)을 하나씩 함 (12-19 사용자: 작업마다 새로 띄우지 않기).
web_runner 가 켜고 관리함. 사람이 직접 켜지 않음. 터미널에서 하는 ros2 run labper full_process 는 예전 그대로.

web_runner 와는 켤 때 물려받은 소켓으로 말함 (한 줄에 JSON 하나).
  받음  {"type": "run", "seq": 번호, "args": ["nonstop", "part=open", ..], "control": 이어서 하기 통로 또는 null}
        {"type": "stop", "seq": 번호}     시작하기 전에 온 중단을 놓치지 않으려고. 도는 중의 중단은 SIGINT
  보냄  {"event": "ready"}   {"event": "end", "seq": 번호, "code": 0 이면 완료, "tail": [마지막 화면 글]}
소켓이 끊기면(web_runner 가 꺼짐) 하던 작업을 중단해 로봇을 멈추고 끝남 (12-19 사용자. 멈춰 줄 쪽이 없는 채로 움직이지 않게).

작업이 끝날 때마다 바뀐 설정을 처음 값으로 되돌림 (State): 새로 띄운 것과 같은 상태에서 다음 작업을 시작하려는 것."""
import builtins
import collections
import copy
import json
import os
import select
import signal
import socket
import sys
import threading
import traceback

ENV_FD = "LABPER_JOB_FD"
LOST_S = 15.0                   # web_runner 가 꺼진 뒤 이만큼 지나도 작업이 안 멈추면 프로그램을 끔 (web_runner 의 STOP_S 와 같음)
TAIL = 6                        # 결과에 붙이는 마지막 화면 글 줄 수
PLAIN = (bool, int, float, str, bytes, type(None))
PARTS = ("collision", "cup_pour", "cup_shape", "full_fast", "full_process", "handback", "handover", "lid_close", "lid_common", "lid_open", "link",
         "pour_move", "robot_common", "shake_move", "slot_move", "speeds", "wipe_move")   # 작업 중 값이 바뀔 수 있는 모듈


def plain(v):
    """숫자·글자와 그것들의 묶음이면 True (객체·함수·모듈은 건드리지 않음)"""
    if isinstance(v, PLAIN):
        return True
    if isinstance(v, dict):
        return all(plain(k) and plain(x) for k, x in v.items())
    return isinstance(v, (list, tuple, set, frozenset)) and all(plain(x) for x in v)


class State:
    """모듈의 설정 값을 기억해 두었다가 그대로 되돌림"""

    def __init__(self, modules):
        self.saved = [(m, n, v, copy.deepcopy(v)) for m in modules for n, v in list(vars(m).items())
                      if not n.startswith("__") and plain(v)]

    def changed(self):
        return [f"{m.__name__}.{n}" for m, n, v, old in self.saved if vars(m).get(n, self) is not v or v != old]

    def restore(self):
        for m, n, v, old in self.saved:
            if v != old:                                 # 안의 값이 바뀐 묶음: 다른 모듈이 같은 것을 보고 있을 수 있어 그 자리에서 되돌림
                if isinstance(v, list):
                    v[:] = copy.deepcopy(old)
                elif isinstance(v, (dict, set)):
                    v.clear()
                    v.update(copy.deepcopy(old))
            if vars(m).get(n, self) is not v:
                setattr(m, n, v)


class NodeKeep:
    """작업 중에 노드에 새로 만든 통신(서비스·토픽)을 작업 뒤에 지움: 안 지우면 작업할 때마다 쌓임"""
    KINDS = (("clients", "destroy_client"), ("publishers", "destroy_publisher"), ("subscriptions", "destroy_subscription"),
             ("timers", "destroy_timer"))

    def __init__(self, node):
        self.node = node
        self.keep = {k: list(getattr(node, k)) for k, _ in self.KINDS}

    def restore(self):
        for kind, destroy in self.KINDS:
            for x in list(getattr(self.node, kind)):
                if not any(x is k for k in self.keep[kind]):
                    getattr(self.node, destroy)(x)


class Tail:
    """화면에 그대로 내보내면서 마지막 몇 줄을 기억함"""

    def __init__(self, screen):
        self.screen, self.lines, self._part = screen, collections.deque(maxlen=TAIL), ""

    def write(self, text):
        self._part += text
        *done, self._part = self._part.split("\n")
        self.lines.extend(x.strip() for x in done if x.strip())
        try:
            self.screen.write(text)
        except (OSError, ValueError):                    # 화면이 먼저 꺼져도 로봇 정지까지 감
            pass
        return len(text)

    def flush(self):
        try:
            self.screen.flush()
        except (OSError, ValueError):
            pass

    def __getattr__(self, name):
        return getattr(self.screen, name)


class Stopper:
    """중단(SIGINT)은 작업 중에 한 번만 KeyboardInterrupt 로 바꿈. 쉬는 동안과 정지 처리 중에는 무시함"""

    def __init__(self):
        self.active = False
        signal.signal(signal.SIGINT, self._on)

    def _on(self, *_):
        if self.active:
            self.active = False
            raise KeyboardInterrupt


class Link:
    """web_runner 와의 소켓. 한 줄씩 읽음"""

    def __init__(self, sock):
        self.sock, self._buf, self._lines = sock, b"", collections.deque()

    def send(self, **msg):
        try:
            self.sock.sendall((json.dumps(msg, ensure_ascii=False) + "\n").encode("utf-8"))
        except OSError as e:
            print(f"web_runner 와 통로 오류: {e}", flush=True)

    def read(self, wait):
        """다음 말. wait=False 면 온 것이 없을 때 None. 끊겼으면 EOFError"""
        while not self._lines:
            if not wait and not select.select([self.sock], [], [], 0)[0]:
                return None
            data = self.sock.recv(65536)
            if not data:
                raise EOFError
            *done, self._buf = (self._buf + data).split(b"\n")
            self._lines.extend(json.loads(x) for x in done if x.strip())
        return self._lines.popleft()

    def stopped(self, seq):
        """이 작업의 중단이 이미 와 있으면 True"""
        try:
            while (m := self.read(False)) is not None:
                if m.get("type") == "stop" and m.get("seq") == seq:
                    return True
        except (EOFError, OSError):
            return True                                  # 시작하기도 전에 web_runner 가 꺼졌으면 움직이지 않음
        return False


def watch(sock, done):
    """작업 중에 소켓이 끊기면 주 스레드에 중단(SIGINT)을 냄. done: 작업이 끝나면 켜지는 Event"""
    p = select.poll()
    p.register(sock, select.POLLRDHUP)                   # 글이 온 것으로는 깨지 않음
    while not done.is_set():
        if not p.poll(200):
            continue
        print("!! web_runner 가 꺼짐: 작업을 중단하고 로봇을 멈춤", flush=True)
        signal.pthread_kill(threading.main_thread().ident, signal.SIGINT)
        if not done.wait(LOST_S):
            print("!! 중단에 답이 없어 프로그램을 끔: 로봇이 멈췄는지 직접 볼 것", flush=True)
            os._exit(1)
        return


def run_job(job, args, stopper, stopped):
    """작업 하나. 반환: (끝난 값, 마지막 화면 글). 작업이 낸 어떤 오류에도 실행기는 살아 있음"""
    keep = sys.argv, sys.stdout, builtins.input
    sys.stdout = tail = Tail(sys.stdout)
    sys.argv = ["full_fast", *args]
    code = 1
    try:
        stopper.active = True
        if stopped():                                    # active 를 켠 뒤에 봄: 앞에 온 중단은 소켓에, 뒤에 온 중단은 SIGINT 로 잡힘
            print("시작하기 전에 중단함", flush=True)
        else:
            job()
            code = 0
    except SystemExit as e:
        code = e.code if isinstance(e.code, int) else 0 if e.code is None else 1
        if isinstance(e.code, str):
            print(e.code, flush=True)
    except KeyboardInterrupt:
        print("중단", flush=True)
    except BaseException:
        print(traceback.format_exc(), flush=True)
    finally:
        stopper.active = False
        sys.argv, sys.stdout, builtins.input = keep
    return code, list(tail.lines)


def serve(job, restore=lambda: None, healthy=lambda: True):
    """restore: 작업 뒤 되돌리기. healthy: False 면 이 실행기를 끝냄 (web_runner 가 새로 켬)"""
    stopper = Stopper()
    link = Link(socket.socket(fileno=int(os.environ.pop(ENV_FD))))
    link.send(event="ready")
    while True:
        try:
            msg = link.read(True)
        except (EOFError, OSError):
            return
        if msg.get("type") != "run":
            continue                                     # 이미 끝난 작업의 중단
        from labper import control
        os.environ.pop(control.ENV, None)
        if msg.get("control"):
            os.environ[control.ENV] = msg["control"]
        done = threading.Event()

        def stopped():                                   # 시작 직전에 불림: 이때부터 끊김을 지켜봄
            threading.Thread(target=watch, args=(link.sock, done), name="watch", daemon=True).start()
            return link.stopped(msg["seq"])
        try:
            code, tail = run_job(job, msg["args"], stopper, stopped)
        finally:
            done.set()
        os.environ.pop(control.ENV, None)
        ok = healthy()
        try:
            restore()
        except Exception:
            print("되돌리기 실패: 실행기를 새로 켬\n" + traceback.format_exc(), flush=True)
            ok = False
        link.send(event="end", seq=msg["seq"], code=code, tail=tail)
        if not ok:
            return


def plan_ahead():
    """닦는 길을 미리 계산해 저장해 둠 (코드가 바뀐 뒤 첫 닦기가 5 초 늦던 것, 12-20). 이미 있으면 바로 끝남.
    full_process 를 불러와야 피할 받침(C, 빈 통 자리)이 작업 때와 같아짐. 따로 켜서 작업 시작을 막지 않음. 안 되면 전처럼 작업할 때 계산함"""
    import subprocess
    try:
        return subprocess.Popen([sys.executable, "-c", "from labper import full_process, wipe_move as w; w.plan(w.parse_opts({}))"],
                                stdin=subprocess.DEVNULL, stdout=subprocess.DEVNULL, preexec_fn=lambda: os.nice(10))
    except OSError as e:
        print(f"닦는 길을 미리 계산하지 못함: {e}", flush=True)


def main():
    import importlib
    import time
    import rclpy
    from rclpy.signals import SignalHandlerOptions
    import DR_init
    from labper import full_fast, full_process, handover, pour_move

    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    node = rclpy.create_node("full_worker", namespace=pour_move.ROBOT_ID)
    node.labper_since = time.monotonic()                 # link.guard 가 봄: 오래 켜져 있었으면 다른 연결이 있는지 기다리지 않음
    DR_init.__dsr__node = node                           # DSR_ROBOT2 는 불러올 때 이 노드에 묶임: 실행기가 사는 동안 하나만 씀
    import DSR_ROBOT2 as dr
    full_process.resident_node = node
    state = State([importlib.import_module("labper." + n) for n in PARTS] + [dr])
    made = NodeKeep(node)

    def restore():
        state.restore()
        made.restore()
        handover.ENTER.clear()
        handover.KEYS_ON.clear()

    def healthy():                                       # 로봇 컨트롤러와 통신이 막혔던 실행기는 다시 쓰지 않음
        return not getattr(dr.rclpy, "lost", False)

    planning = plan_ahead()                              # noqa: F841  (끝날 때까지 들고 있음)
    try:
        serve(full_fast.logged, restore, healthy)
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
