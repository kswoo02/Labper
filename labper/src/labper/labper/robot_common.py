# -*- coding: utf-8 -*-
"""여러 단계가 같이 쓰는 기능: 로봇 이름, 그리퍼, 로봇 정지, 힘 읽기, 컨트롤러 서비스 호출, CSV 기록. (2026-12-19 pour_move.py 에서 글자 그대로 옮김, 12-20 그리퍼와 Arm 추가)
붓기 설정(POUR_X 등)과 그것을 쓰는 RunLog 는 다른 프로그램이 값을 바꿔 쓰므로 pour_move.py 에 그대로 있음."""
import contextlib
import csv
import os
import socket
import struct
import time

import rclpy
import DR_init

from labper import collision, settings

ROBOT_ID, ROBOT_MODEL = settings.ROBOT_ID, settings.ROBOT_MODEL
DR_init.__dsr__id, DR_init.__dsr__model = ROBOT_ID, ROBOT_MODEL
RG_IP, RG_PORT, RG_UNIT = settings.RG_IP, settings.RG_PORT, settings.RG_UNIT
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


def wait_ready(dr, names):
    """names 의 서비스(dr._ros2_이름)가 모두 켜지고 로봇이 대기 상태가 되기를 기다림. 대기가 아니면 RuntimeError. 실제 로봇이면 True"""
    for c in [getattr(dr, "_ros2_" + n) for n in names]:
        while not c.wait_for_service(timeout_sec=2.0):
            print(f"기다리는 중: {c.srv_name}", flush=True)
    # 서비스가 막 연결된 직후 첫 응답이 틀릴 때가 있어 3 초 동안 다시 확인
    for _ in range(15):
        state = dr.get_robot_state()
        if state == 1:
            break
        time.sleep(0.2)
    else:
        raise RuntimeError(f"로봇이 대기 상태가 아님 (상태 {state}): 펜던트 확인")
    system = dr.get_robot_system()
    if system not in (0, 1):
        raise RuntimeError("실제 로봇인지 가상 로봇인지 확인하지 못함")
    return system == 0


def set_tool_tcp(node, dr, real):
    """툴·TCP 를 정하고 자동 모드로. 쓴 TCP 이름을 돌려줌. 가상 로봇은 그리퍼 길이를 넣은 TCP 를 (다시) 등록해서 씀"""
    tcp = settings.TCP
    dsr_set_mode(node, 0)                    # 툴/TCP 는 수동 모드(0)에서만 설정됨
    if not real:
        tcp = settings.TCP_SIM
        for c in (dr._ros2_config_create_tcp, dr._ros2_config_delete_tcp):
            while not c.wait_for_service(timeout_sec=2.0):
                print(f"기다리는 중: {c.srv_name}", flush=True)
        dr.del_tcp(tcp)                      # 이전 실행에서 등록한 것 정리 (없으면 실패해도 무시)
        if dr.add_tcp(tcp, settings.TCP_SIM_POS) != 0:
            dsr_set_mode(node, 1)
            raise RuntimeError(f"가상 로봇 TCP {tcp} 등록 실패")
    # 컨트롤러가 막 켜진 직후에는 첫 설정이 실패할 때가 있어 최대 3번 시도
    for attempt in range(3):
        failed = [n for n, ok in (("툴", dsr_set_tool(node, settings.TOOL) == 0), ("TCP", dsr_set_tcp(node, tcp) == 0),
                                  ("자동 모드", dsr_set_mode(node, 1) == 0)) if not ok]
        if not failed:
            return tcp
        print(f"   !! {', '.join(failed)} 설정 실패 -> 다시 시도 ({attempt + 1}/2)", flush=True)
        time.sleep(1.0)
        dsr_set_mode(node, 0)
    raise RuntimeError(f"{', '.join(failed)} 설정 실패")


@contextlib.contextmanager
def override(module, **values):
    """with 안에서만 module 의 설정 값을 바꿈. 오류가 나도 끝나면 원래 값으로 되돌림"""
    keep = {n: getattr(module, n) for n in values}       # 없는 이름이면 여기서 오류 (잘못 적은 것)
    try:
        for n, v in values.items():
            setattr(module, n, v)
        yield
    finally:
        for n, v in keep.items():
            setattr(module, n, v)


class Arm:
    """움직이는 중의 정지, 힘 읽기, 이동 끝 기다리기, 순응제어. 단계마다 따로 있던 것을 합침 (2026-12-20, 동작은 그대로)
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

    def where(self):
        return [float(v) for v in self.dr.get_current_posx(self.dr.DR_BASE)[0]]

    def j6(self):
        return float(self.dr.get_current_posj()[5])

    def moving(self):
        """움직이는 중인지. 출발 직후에 움직이는데도 0(멈춤)으로 나온 적이 있어, 연달아 4번 0 이어야 멈춘 것으로 봄"""
        for i in range(4):
            if i:
                time.sleep(0.1)
            if self.dr.check_motion() != 0:
                return True
        return False

    def finish(self, what):
        """이동이 끝나기를 기다림. 멈췄다가 복구했으면 False (같은 목표를 다시 보낼 것)"""
        node, dr = self.node, self.dr
        # 비동기로 보내고 끝나기를 기다림: 그래야 Ctrl+C 의 정지 명령이 바로 먹음
        # 긴 이동 중에 check_motion 이 잠깐 0(끝남)을 줄 때가 있어서 3번 연속 0 이어야 끝난 것으로 봄
        # PC 가 바쁘면 명령 후 출발이 늦음: 출발 전의 0 을 끝남으로 보지 않게 먼저 출발을 기다림 (최대 2 초)
        t0 = time.monotonic()
        while dr.check_motion() == 0 and time.monotonic() - t0 < 2.0:
            time.sleep(0.02)
        done = 0
        while done < 3:
            done = done + 1 if dr.check_motion() == 0 else 0
            time.sleep(0.05)
        time.sleep(0.3)
        if collision.check(node, dr, what):
            return False   # 충돌 등으로 멈췄다가 복구함: 같은 목표를 다시 보내야 함
        if dr.get_robot_state() != 1:
            raise RuntimeError(f"{what} 중 로봇이 멈춤: 펜던트 알람 확인")
        return True

    def go(self, send, gap, tol, what, log=None, retry=True):
        """이동 명령(send)을 보내고 도착을 확인함. gap: 목표와의 차이를 재는 함수, tol: 허용. log.cur 가 있으면 다시 보낸 횟수를 적음
        이동이 알람 없이 목표 앞에서 끝나는 경우가 있음 (가상 로봇: A 뒤 -> B 뒤 관절 이동이 매번 8.5° 앞, 직선 이동도 가끔 몇 mm 앞).
        같은 목표를 다시 보내면 도착하므로, 정상 상태로 멈춰 있으면 최대 2번 다시 보냄 (retry=False 면 안 보냄)"""
        dr = self.dr
        for attempt in range(3):
            if attempt and log is not None and log.cur:
                log.cur["retry"] += 1
            collision.check(self.node, dr, what)
            if send() != 0:
                raise RuntimeError(f"{what} 실패")
            while not self.finish(what):         # 멈췄다가 복구했으면 같은 목표를 다시 보냄 (재시도 횟수에 안 셈)
                if send() != 0:
                    raise RuntimeError(f"{what} 실패")
            t0 = time.monotonic()
            while gap() > tol:
                if dr.check_motion() != 0:
                    t0 = time.monotonic()        # 아직 움직이는 중이면 계속 기다림 (다시 보내면 동작이 끊김)
                elif time.monotonic() - t0 > 3.0:
                    break
                time.sleep(0.1)
            else:
                return
            if attempt == 2 or not retry:
                raise RuntimeError(f"{what}: 목표에 도착하지 못함 (차이 {gap():.1f})")
            print(f"   !! 목표 {gap():.1f} 앞에서 멈춤 -> 같은 목표로 다시 보냄 ({attempt + 1}/2)", flush=True)

    def finish_lid(self, what):
        """finish 와 같은 일. 뚜껑 열기·닫기가 써 온 기다리는 방식 (출발을 따로 기다리지 않고, moving 이 끝날 때까지)"""
        node, dr = self.node, self.dr
        # 비동기로 보내고 끝나기를 기다림: 그래야 Ctrl+C 의 정지 명령이 바로 먹음
        time.sleep(0.2)
        while self.moving():
            time.sleep(0.05)
        time.sleep(0.3)
        if collision.check(node, dr, what):
            return False   # 충돌 등으로 멈췄다가 복구함: 같은 목표를 다시 보내야 함
        if dr.get_robot_state() != 1:
            raise RuntimeError(f"{what} 중 로봇이 멈춤: 펜던트 알람 확인")
        return True

    @contextlib.contextmanager
    def soft(self, stiff, press=0.0, settle=0.0, fail="순응제어를 끄지 못해 잡은 채 멈춤"):
        """with 안에서만 순응제어. press(N) 가 있으면 아래로 누름. 오류나 Ctrl+C 여도 나갈 때 반드시 끔
        settle: 누르는 힘을 건 뒤 쉬는 시간 (s)"""
        dr = self.dr
        pressed = released = False
        try:
            if dr.task_compliance_ctrl(stiff, 0.5) != 0:
                raise RuntimeError("순응제어를 켜지 못함")
            time.sleep(0.6)
            if press:
                # 힘 제어는 순응제어를 켠 뒤, 로봇이 멈춰 있을 때만 걸림. 좌표는 베이스 기준이라 -Z 가 아래
                pressed = True
                if dr.set_desired_force([0.0, 0.0, -press, 0.0, 0.0, 0.0], [0, 0, 1, 0, 0, 0], 0.5, dr.DR_FC_MOD_REL) != 0:
                    raise RuntimeError("누르는 힘을 걸지 못함")
                if settle:
                    time.sleep(settle)
            yield
        finally:
            if collision.stopped(dr):
                # 충돌 등으로 제어기가 로봇을 세운 상태 (12-18 12:05 걸레질 실제): 이때 정지·힘 풀기 명령을 보내면 제어기가 답하지 않고
                # 다른 명령까지 막힘 (move_stop 이 95 초 막혀 release_force 가 15 초 넘게 기다림 -> 통신 끊김으로 끝나 이어 하기 못 함).
                # 그래서 여기서는 아무것도 보내지 않고, 복구한 뒤 unsoft 가 끔
                print("   (로봇이 멈춘 상태라 누르는 힘·순응제어는 복구한 뒤에 끔)", flush=True)
                released = True
            else:
                try:
                    self.halt()         # 움직이는 중에는 안 꺼지므로 먼저 멈춤
                finally:
                    ok = not pressed or dr.release_force(0.3) == 0
                    time.sleep(0.4)
                    released = dr.release_compliance_ctrl() == 0 and ok
                    time.sleep(0.3)
                    if not released:
                        print("!! 순응제어를 끄지 못함: 펜던트 확인 !!", flush=True)
        if not released:
            raise RuntimeError(fail)

    def unsoft(self):
        # 힘 제어 단계 중에 멈췄다가 복구한 뒤: 남아 있을 수 있는 누르는 힘·순응제어를 끄고 단계를 다시 함
        self.dr.release_force(0.3)
        time.sleep(0.4)
        self.dr.release_compliance_ctrl()
        time.sleep(0.3)


def trim_mean(xs, cut=0.2):
    """위아래 cut 비율씩 버린 평균 (값이 5 개 미만이면 그냥 평균)"""
    xs = sorted(xs)
    k = int(len(xs) * cut) if len(xs) >= 5 else 0
    xs = xs[k:len(xs) - k] if k else xs
    return sum(xs) / len(xs)


class Gripper:
    """Compute Box 와 Modbus TCP 로 통신. 폭은 손가락 끝 보정이 포함된 값(mm)"""
    BUSY, GRIPPED, LATCHED = 0x01, 0x02, 0x7C
    TIMEOUT = 1.0          # 연결·응답을 기다리는 시간 (s). key_move 는 더 짧게 씀

    def ask(self, pdu):
        with socket.create_connection((RG_IP, RG_PORT), timeout=self.TIMEOUT) as s:
            s.settimeout(self.TIMEOUT)
            s.sendall(struct.pack(">HHHB", 1, 0, len(pdu) + 1, RG_UNIT) + pdu)
            head = self.recv(s, 8)
            if head[7] & 0x80:
                raise RuntimeError(f"그리퍼가 요청을 거부함 (코드 {self.recv(s, 1)[0]})")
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

    def send(self, width, force):
        """폭(mm)까지 움직이라고 보내기만 함 (기다리지 않음)"""
        self.ask(struct.pack(">BHHBHHH", 16, 0, 3, 6, int(round(force * 10)), int(round(width * 10)), 16))

    def stop(self):
        self.ask(struct.pack(">BHH", 6, 2, 8))

    def move(self, width, force):
        """폭(mm)까지 움직이고 멈출 때까지 기다림. 무언가를 잡았으면 True"""
        if self.status() & self.BUSY:
            raise RuntimeError("그리퍼가 이미 움직이는 중")
        self.send(width, force)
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
            self.stop()
            raise


def open_wide(rg, width, force):
    """잡으러 가기 전에 width (mm) 로 벌림. 최대 폭 근처에서 끝에 닿는 것은 정상, 훨씬 덜 벌어졌을 때만 오류"""
    if rg.move(width, force) and rg.width() < width - 20:
        raise RuntimeError("그리퍼가 벌어지다(오므라들다) 무언가에 닿음")
    print(f"   폭 {rg.width():.1f} mm", flush=True)
