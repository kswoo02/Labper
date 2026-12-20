# -*- coding: utf-8 -*-
"""여러 단계가 같이 쓰는 기능: 로봇 이름, 그리퍼, 로봇 정지, 힘 읽기, 컨트롤러 서비스 호출, CSV 기록. (2026-12-19 pour_move.py 에서 글자 그대로 옮김, 12-20 그리퍼와 Arm 추가)
붓기 설정(POUR_X 등)과 그것을 쓰는 RunLog 는 다른 프로그램이 값을 바꿔 쓰므로 pour_move.py 에 그대로 있음."""
import csv
import os
import socket
import struct
import time

import rclpy
import DR_init

ROBOT_ID, ROBOT_MODEL = "dsr01", "m0609"
DR_init.__dsr__id, DR_init.__dsr__model = ROBOT_ID, ROBOT_MODEL
RG_IP, RG_PORT, RG_UNIT = "192.168.1.1", 502, 65
LOG_DIR = os.path.expanduser("~/ws_cobot_pjt/R_D2/labper/logs")   # csv 기록 (12-14 rokey -> labper 로 합치며 한곳에, run_log 와 같은 방식)


def append_csv(name, row):
    """row(dict) 를 LOG_DIR/name 에 한 줄 추가. 새 파일이면 머리줄도 씀 (엑셀용 utf-8-sig)"""
    os.makedirs(LOG_DIR, exist_ok=True)
    path = os.path.join(LOG_DIR, name)
    new = not os.path.exists(path) or os.path.getsize(path) == 0
    with open(path, "a", newline="", encoding="utf-8-sig" if new else "utf-8") as fp:
        w = csv.DictWriter(fp, fieldnames=list(row))
        if new:
            w.writeheader()
        w.writerow(row)
    try:
        from labper import record_pub
        record_pub.publish("row", row, name)        # 수집기가 받아 PostgreSQL 에 씀 (실패해도 조용히)
    except Exception:
        pass


def r2(v):
    return "" if v is None else round(v, 2)


def call_srv(node, client, req, name, timeout=3.0, tries=3):
    """서비스를 부르고 timeout 초 안에 응답이 없으면 다시 보냄 (성공 0, 실패 -1).
    DSR_ROBOT2 의 set_tool 등은 응답을 끝없이 기다려서, 컨트롤러가 응답을 못 보내면
    (로그: failed to send response ... (timeout)) 그대로 멈추므로 이것으로 대신 부름.
    tries 번 모두 응답이 없으면 RuntimeError."""
    for i in range(tries):
        fut = client.call_async(req)
        rclpy.spin_until_future_complete(node, fut, timeout_sec=timeout)
        if fut.done():
            res = fut.result()
            return 0 if (res is not None and res.success) else -1
        client.remove_pending_request(fut)
        if i + 1 < tries:
            print(f"   !! {name} 응답 없음 ({timeout:g} 초) -> 다시 보냄 ({i + 1}/{tries - 1})", flush=True)
    raise RuntimeError(f"{name}: 컨트롤러 응답 없음 ({tries} 번 x {timeout:g} 초)")


# 툴/TCP/모드 설정: 응답이 사라지면 DSR_ROBOT2 함수는 끝없이 멈추므로 call_srv 로 부름 (성공 0, 실패 -1)
def dsr_set_mode(node, m):
    import DSR_ROBOT2 as dr
    from dsr_msgs2.srv import SetRobotMode
    return call_srv(node, dr._ros2_set_robot_mode, SetRobotMode.Request(robot_mode=m), f"모드 {m} 설정")


def dsr_set_tool(node, name):
    import DSR_ROBOT2 as dr
    from dsr_msgs2.srv import SetCurrentTool
    return call_srv(node, dr._ros2_set_current_tool, SetCurrentTool.Request(name=name), "툴 설정")


def dsr_set_tcp(node, name):
    import DSR_ROBOT2 as dr
    from dsr_msgs2.srv import SetCurrentTcp
    return call_srv(node, dr._ros2_set_current_tcp, SetCurrentTcp.Request(name=name), "TCP 설정")


def stop_robot(node):
    from dsr_msgs2.srv import MoveStop
    cli = node.create_client(MoveStop, "dsr_controller2/motion/move_stop")
    if cli.wait_for_service(timeout_sec=1.0):
        fut = cli.call_async(MoveStop.Request(stop_mode=1))   # 1 = 급정지
        rclpy.spin_until_future_complete(node, fut, timeout_sec=3.0)
        if fut.done() and fut.result().success:
            print("로봇 정지함", flush=True)
            return
    print("!! 정지를 확인하지 못함: 비상정지 버튼을 누르세요 !!", flush=True)


class Arm:
    """움직이는 중의 정지와 힘 읽기. 뚜껑 열기·닫기, 닦기, 건네기에 따로 있던 것을 합침 (2026-12-20, 동작은 그대로)
    poll: 멈췄는지 묻는 간격 (s), rest_gap: 힘 평균을 낼 때 읽는 사이에 쉬는 시간 (s). 단계마다 쓰던 값을 그대로 넘김"""
    STOP_LIMIT = 3.0       # 이만큼 지나도 안 멈추면 오류 (s)

    def __init__(self, node, dr, poll=0.05, rest_gap=0.0):
        self.node, self.dr, self.poll, self.rest_gap = node, dr, poll, rest_gap
        self._stop = None

    def ready(self, press=False):
        """정지 서비스가 있는지 봄. press: 순응·힘 제어와 힘 읽기 서비스도. 없으면 RuntimeError. halt 전에 한 번 부를 것"""
        from dsr_msgs2.srv import MoveStop
        dr = self.dr
        self._stop = self.node.create_client(MoveStop, "dsr_controller2/motion/move_stop")
        need = (dr._ros2_task_compliance_ctrl, dr._ros2_set_desired_force, dr._ros2_release_force,
                dr._ros2_release_compliance_ctrl, dr._ros2_get_tool_force) if press else ()
        for c in (self._stop, *need):
            if not c.wait_for_service(timeout_sec=2.0):
                raise RuntimeError(f"서비스가 없음: {c.srv_name}")

    def halt(self):
        """부드럽게 멈추고 (stop_mode 2) 멈출 때까지 기다림"""
        from dsr_msgs2.srv import MoveStop
        rclpy.spin_until_future_complete(self.node, self._stop.call_async(MoveStop.Request(stop_mode=2)), timeout_sec=2.0)
        t0 = time.monotonic()
        while self.dr.check_motion() != 0:
            if time.monotonic() - t0 > self.STOP_LIMIT:
                raise RuntimeError("로봇이 멈추지 않음: 비상정지")
            time.sleep(self.poll)

    def force(self):
        """베이스 기준 힘 3개(N)와 토크 3개(Nm)"""
        f = self.dr.get_tool_force(self.dr.DR_BASE)
        if not isinstance(f, (list, tuple)) or len(f) < 6:
            raise RuntimeError("힘 값을 읽지 못함")
        return [float(v) for v in f]

    def rest_force(self):
        """힘을 5 번 읽은 평균"""
        fs = []
        for _ in range(5):
            fs.append(self.force())
            if self.rest_gap:
                time.sleep(self.rest_gap)
        return [sum(v) / len(fs) for v in zip(*fs)]


class Gripper:
    BUSY, GRIPPED, LATCHED = 0x01, 0x02, 0x7C

    def ask(self, pdu):
        with socket.create_connection((RG_IP, RG_PORT), timeout=1.0) as s:
            s.settimeout(1.0)
            s.sendall(struct.pack(">HHHB", 1, 0, len(pdu) + 1, RG_UNIT) + pdu)
            head = self.recv(s, 8)
            if head[7] & 0x80:
                raise RuntimeError("그리퍼가 요청을 거부함")
            return self.recv(s, struct.unpack(">H", head[4:6])[0] - 2)

    @staticmethod
    def recv(s, n):
        data = b""
        while len(data) < n:
            part = s.recv(n - len(data))
            if not part:
                raise OSError("그리퍼 연결이 끊김")
            data += part
        return data

    def read(self, address):
        return struct.unpack(">H", self.ask(struct.pack(">BHH", 3, address, 1))[1:3])[0]

    def width(self):
        w = self.read(275)
        return (w - 65536 if w > 32767 else w) / 10.0       # 빈손으로 꽉 닫히면 -0.6 처럼 0 아래도 나옴 (12-17 17:27 에 6553.0 으로 잘못 읽음)

    def status(self):
        st = self.read(268)
        if st & self.LATCHED:
            raise RuntimeError("그리퍼 안전장치가 잠김: 그리퍼 전원을 껐다 켜야 함")
        return st

    def move(self, width, force):
        """폭(mm)까지 움직이고 멈출 때까지 기다림. 무언가를 잡았으면 True"""
        if self.status() & self.BUSY:
            raise RuntimeError("그리퍼가 이미 움직이는 중")
        self.ask(struct.pack(">BHHBHHH", 16, 0, 3, 6, int(round(force * 10)), int(round(width * 10)), 16))
        t0 = time.monotonic()
        try:
            while True:
                time.sleep(0.1)
                st = self.status()
                if not st & self.BUSY and time.monotonic() - t0 > 0.3:
                    return bool(st & self.GRIPPED)
                if time.monotonic() - t0 > 6.0:
                    raise RuntimeError("그리퍼가 멈추지 않음")
        except BaseException:
            self.ask(struct.pack(">BHH", 6, 2, 8))   # 정지
            raise
