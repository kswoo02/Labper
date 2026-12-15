# -*- coding: utf-8 -*-
# ============================================================
# labper.launch.py: web_runner 를 켬 (다른 PC 의 웹·HMI 에서 작업을 시작할 수 있게). 2026-12-15
#   로봇 연결은 따로: 터미널 1 에서 sodreal 을 먼저 켬 (12-15 사용자: real 따로, launch 따로)
#   관제 PC 가 보이게 디스커버리 서버로 띄움. 터미널에 LOCALHOST 나 SUPER_CLIENT 가 남아 있어도 여기서 바로잡음
# !! 켜 두면 웹·HMI 에서 로봇을 움직일 수 있음. 비상정지 버튼에 사람이 있을 때만 켤 것 !!
#
# [실행]  터미널 1: sod, sodreal   /   터미널 2: ss 뒤
#   ros2 launch labper labper.launch.py
# [끄기]  Ctrl+C. 도는 작업이 있으면 web_runner 가 먼저 멈춤. sodreal 은 그 뒤에 끌 것 (먼저 끄면 정지 명령이 못 감)
# ============================================================
import glob

from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, LogInfo, OpaqueFunction, SetEnvironmentVariable,
                            UnsetEnvironmentVariable)
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

DISCOVERY = ";;172.24.3.49:11811"     # 이 PC 의 디스커버리 서버 (id 2). IP 가 바뀌면 여기와 ~/.bashrc 를 고침


def running(suffix):
    """실행 파일(argv 0, 파이썬이면 argv 1)이 suffix 로 끝나는 프로세스들의 PID. 명령줄에 글자만 들어 있는 셸은 세지 않음"""
    found = []
    for path in glob.glob("/proc/[0-9]*/cmdline"):
        try:
            with open(path, "rb") as f:
                argv = f.read().decode(errors="replace").split("\0")
        except OSError:
            continue                                                # 그사이 끝난 프로세스
        if any(a.endswith(suffix) for a in argv[:2]):
            found.append(path.split("/")[2])
    return found


def check(context):
    """web_runner 가 이미 있으면 멈춤 (시작 명령을 둘이 받는 일 막기). 로봇 연결이 없으면 알려만 줌"""
    pids = running("/labper/web_runner")
    if pids:
        raise RuntimeError(f"web_runner 가 이미 켜져 있음 (PID {', '.join(pids)}). 먼저 끄고 다시 실행할 것")
    if not running("/controller_manager/ros2_control_node"):
        return [LogInfo(msg="!! 로봇 연결이 안 켜져 있음: 다른 터미널에서 sod, sodreal 을 켤 것")]
    return []


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument("discovery", default_value=DISCOVERY, description="ROS_DISCOVERY_SERVER 값"),
        SetEnvironmentVariable("ROS_DISCOVERY_SERVER", LaunchConfiguration("discovery")),
        UnsetEnvironmentVariable("ROS_SUPER_CLIENT"),               # 켜져 있으면 서비스 응답을 못 받음
        SetEnvironmentVariable("ROS_AUTOMATIC_DISCOVERY_RANGE", "SUBNET"),
        OpaqueFunction(function=check),
        Node(package="labper", executable="web_runner", output="screen", emulate_tty=True,
             sigterm_timeout="20"),                                 # 도는 작업을 멈추는 데 최대 13 초 걸림
    ])
