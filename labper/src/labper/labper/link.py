# -*- coding: utf-8 -*-
# ============================================================
# link: 로봇 컨트롤러와의 통신이 막혔을 때 끝없이 멈춰 있지 않고 까닭을 알리고 끝냄 (2026-12-15 사용자)
#   guard(node, dr) 를 각 프로그램의 run() 이 로봇을 쓰기 전에 한 번 부름:
#     1) 로봇 연결(sodreal)이 있는지  2) 같은 이름의 로봇 연결이 둘 이상이 아닌지  3) 물으면 답하는지
#   그 뒤로 DSR_ROBOT2 의 모든 물음은 LIMIT_S 초까지만 기다림 (원래는 답이 올 때까지 끝없이 기다림).
#     잠깐 끊겼다 답이 오면 그대로 이어서 하고, 넘으면 LinkLost -> 부른 프로그램이 정지 명령을 보내고 '오류' 로 끝냄.
#   labper 는 움직임을 amovej·amovel(보내고 바로 답이 옴)로만 하므로 긴 동작이 이 시간에 걸리지 않음.
#     movej·movel 처럼 끝날 때까지 답이 없는 함수를 새로 쓰면 여기 걸림
# ============================================================
import os
import time

import rclpy

FIND_S = 15.0        # 로봇 연결을 찾는 시간
SETTLE_S = 2.0       # 찾은 뒤 같은 이름이 더 있는지 보는 시간
DOUBLE_S = 25.0      # 둘 이상이면 이만큼 기다려 보고 포기 (끈 프로그램이 목록에서 사라지는 데 걸리는 시간)
WARN_S, LIMIT_S = 4.0, 15.0     # 답이 늦으면 알리는 시간, 포기하는 시간
ASK_AGAIN_S = 2.0    # 읽기 물음(상태·위치·힘·계산)은 이만큼 답이 없으면 같은 것을 다시 물음. 움직임·설정 명령은 절대 다시 안 보냄
#   12-17 16:43 실제: 한 프로그램이 답을 기다리는 동안에도 컨트롤러는 다른 곳의 물음에 초당 5 번 답함 -> 그 답 하나만 사라진 것으로 봄 (확인 안 됨)
ASK_ONLY = ("get_robot_state", "get_robot_system", "get_robot_mode", "get_current_posj", "get_current_posx", "get_current_tcp",
            "get_current_tool", "get_current_solution_space", "get_solution_space", "get_tool_force", "get_joint_torque",
            "get_external_torque", "check_motion", "fkin", "ikin")
AFTER_S = 2.0        # 한 번 끊긴 뒤(정리하는 동안)에는 이만큼만 기다림
HELP = "sodreal 을 껐다 켠 뒤 다시 시작할 것 (웹은 초기화 -> 혼합 시작)"


class LinkLost(RuntimeError):
    pass


class _Rclpy:
    """DSR_ROBOT2 안의 rclpy 대신 들어감. spin_until_future_complete 에 시간 제한만 두고 나머지는 그대로"""
    lost = False

    def __getattr__(self, name):
        return getattr(rclpy, name)

    def spin_until_future_complete(self, node, future, executor=None, timeout_sec=None):
        if timeout_sec is not None:
            return rclpy.spin_until_future_complete(node, future, executor, timeout_sec)
        limit, t0, warned = AFTER_S if self.lost else LIMIT_S, time.monotonic(), False
        name, again = getattr(future, "labper_ask", ("", None))
        asked, more = t0, []
        while not future.done():
            try:
                rclpy.spin_until_future_complete(node, future, executor, 0.5)
            except KeyboardInterrupt:
                if time.monotonic() - t0 > 1.0:      # 답이 막힌 채 중단: 정리하는 동안의 물음도 짧게만 기다려야 정지까지 감 (12-17)
                    self.lost = True
                raise
            waited = time.monotonic() - t0
            late = next((f for f in more if f.done() and f.exception() is None), None)
            if late is not None and not future.done():
                future.set_result(late.result())
                print(f"   {name}: 다시 물어서 답을 받음 ({waited:.1f} 초)", flush=True)
            if future.done():
                break
            if again and time.monotonic() - asked >= ASK_AGAIN_S:
                asked = time.monotonic()
                more.append(again())
            if waited >= limit:
                self.lost = True
                raise LinkLost(f"로봇 컨트롤러가 {limit:g} 초 동안 답이 없음{f' ({name})' if name else ''}: {HELP}")
            if waited >= WARN_S and not warned:
                warned = True
                print(f"   !! 로봇 컨트롤러 답을 기다리는 중 (최대 {limit:g} 초){f' {name}' if name else ''}", flush=True)
        if warned:
            print("   답이 옴. 이어서 함", flush=True)
        self.lost = False


def remember(cli):
    """cli 로 보낸 물음에 이름을 붙이고, 읽기 물음이면 다시 물을 수 있게 함"""
    if getattr(cli, "labper_call", None) is not None:
        return
    send = cli.labper_call = cli.call_async
    name = cli.srv_name.rsplit("/", 1)[-1]

    def call(request):
        future = send(request)
        future.labper_ask = (name, (lambda: send(request)) if name in ASK_ONLY else None)
        return future
    cli.call_async = call


_checked = False


def connections(node, srv_name):
    """같은 이름으로 떠 있는 로봇 연결 수. 디스커버리 서버에서는 둘인데 서비스 수가 1 로 보여서(12-15 확인) 컨트롤러 노드 이름도 셈"""
    names = node.get_node_names_and_namespaces().count(("controller_manager", node.get_namespace()))
    return max(names, node.count_services(srv_name))


def frozen(proc="/proc"):
    """이 PC 에서 Ctrl+Z 로 얼어 있는 로봇 연결(bringup)의 프로세스 번호 (부모 launch 까지). 같은 ROS_DOMAIN_ID 만.
    12-17 18:40 실제: 얼어 있는 것이 로봇 연결을 잡은 채 답을 안 해, 새로 켠 것이 있어도 프로그램이 계속 기다림. 노드 목록에는 하나로 보였음"""
    out = []
    for pid in filter(str.isdigit, os.listdir(proc)):
        try:
            with open(os.path.join(proc, pid, "cmdline"), "rb") as f:
                if not os.path.basename(f.read().split(b"\0")[0]) == b"ros2_control_node":
                    continue
            with open(os.path.join(proc, pid, "stat")) as f:
                state, parent = f.read().rsplit(")", 1)[1].split()[:2]
            with open(os.path.join(proc, pid, "environ"), "rb") as f:
                env = dict(e.split(b"=", 1) for e in f.read().split(b"\0") if b"=" in e)
        except (OSError, ValueError, IndexError):
            continue                                  # 그 사이 꺼졌거나 다른 사람의 프로그램
        if state == "T" and env.get(b"ROS_DOMAIN_ID", b"0").decode() == os.environ.get("ROS_DOMAIN_ID", "0"):
            out += [int(pid)] + ([int(parent)] if int(parent) > 1 else [])
    return out


def guard(node, dr):
    global _checked
    ice = frozen()
    if ice:
        raise LinkLost(f"얼어 있는 로봇 연결(bringup)이 남아 있음 (Ctrl+Z 로 멈춘 것): kill -9 {' '.join(map(str, ice))} 로 끄고, "
                       "sodreal 을 껐다 하나만 다시 켤 것. 끌 때는 Ctrl+C")
    if not isinstance(dr.rclpy, _Rclpy):
        dr.rclpy = _Rclpy()
    for key, cli in list(vars(dr).items()):
        if key.startswith("_ros2_") and hasattr(cli, "call_async") and hasattr(cli, "srv_name"):
            remember(cli)
    cli = dr._ros2_get_robot_state
    t0, was_there = time.monotonic(), True
    while not cli.wait_for_service(timeout_sec=1.0):
        was_there = False
        if time.monotonic() - t0 > FIND_S:
            raise LinkLost(f"로봇 연결을 찾지 못함 ({FIND_S:g} 초): sodreal 이 켜져 있는지, 두 터미널 설정이 같은지 볼 것")
    # 같은 이름이 둘이면 명령이 어느 로봇 연결로 갈지 모름. 방금 끈 sodreal 이 잠깐 남아 보일 수 있어 DOUBLE_S 초는 기다려 봄
    t0, one_since, warned = time.monotonic(), None, False
    # 같은 실행의 다음 부분부터는 바로 봄. 상주 실행기(job_worker)의 노드처럼 SETTLE_S 넘게 켜져 있어 다른 연결을 이미 다 본 것도 바로 봄 (12-20)
    old = was_there and t0 - getattr(node, "labper_since", t0) >= SETTLE_S
    settle = 0.0 if _checked or old else SETTLE_S
    while True:
        rclpy.spin_once(node, timeout_sec=0.1)
        now, count = time.monotonic(), connections(node, cli.srv_name)
        if count <= 1:
            one_since = one_since or now
            if now - one_since >= settle:
                break
            continue
        one_since, settle = None, SETTLE_S       # 둘이 보였으면 하나가 된 뒤에도 잠깐 더 봄
        if not warned:
            warned = True
            print(f"   !! 같은 이름의 로봇 연결이 {count} 개 보임. 하나가 될 때까지 {DOUBLE_S:g} 초 기다림", flush=True)
        if now - t0 > DOUBLE_S:
            raise LinkLost(f"같은 이름의 로봇 연결이 {count} 개 켜져 있어 시작하지 않음 (명령이 다른 쪽으로 갈 수 있음). "
                           f"다른 PC 의 sodreal(bringup) 을 끄고, 이 PC 의 {HELP}")
    dr.get_robot_state()                     # 답이 없으면 여기서 LinkLost
    _checked = True
