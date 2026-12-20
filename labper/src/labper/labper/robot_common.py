# -*- coding: utf-8 -*-
"""여러 단계가 같이 쓰는 기능: 로봇 이름, 로봇 정지, 컨트롤러 서비스 호출, CSV 기록. (2026-12-19 pour_move.py 에서 글자 그대로 옮김)
붓기 설정(POUR_X 등)과 그것을 쓰는 RunLog 는 다른 프로그램이 값을 바꿔 쓰므로 pour_move.py 에 그대로 있음."""
import csv
import os

import rclpy
import DR_init

ROBOT_ID, ROBOT_MODEL = "dsr01", "m0609"
DR_init.__dsr__id, DR_init.__dsr__model = ROBOT_ID, ROBOT_MODEL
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
