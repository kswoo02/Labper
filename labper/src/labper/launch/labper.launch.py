# -*- coding: utf-8 -*-
# ============================================================
# labper.launch.py: 로봇 연결(bringup, 예전 sodreal) + web_runner 를 한 번에 켬 (2026-12-15)
#   관제 PC(웹·HMI·수집기)가 보이게 모두 디스커버리 서버로 띄움. 터미널에 LOCALHOST 나 SUPER_CLIENT 가 남아 있어도 여기서 바로잡음
# !! 켜 두면 웹·HMI 에서 로봇을 움직일 수 있음. 비상정지 버튼에 사람이 있을 때만 켤 것 !!
#
# [실행]  ss 를 먼저 친 터미널에서
#   ros2 launch labper labper.launch.py                   실제 로봇 + web_runner
#   ros2 launch labper labper.launch.py runner:=false     로봇 연결만
#   ros2 launch labper labper.launch.py mode:=virtual     가상 로봇 (관제 PC 에도 보임)
# [끄기]  작업이 도는 중이면 먼저 웹·HMI 에서 중단하고 로봇이 선 것을 본 뒤 Ctrl+C
#   (Ctrl+C 는 로봇 연결도 같이 끄므로, 도는 중에 누르면 정지 명령이 로봇에 못 갈 수 있음)
# ============================================================
import glob
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, IncludeLaunchDescription, LogInfo, OpaqueFunction,
                            SetEnvironmentVariable, UnsetEnvironmentVariable)
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

HOST = {"real": "192.168.1.100", "virtual": "127.0.0.1"}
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


def check_not_running():
    """로봇 연결이나 web_runner 가 이미 켜져 있으면 멈춤 (두 개가 한 로봇에 붙는 일 막기)"""
    for suffix, name in (("/controller_manager/ros2_control_node", "로봇 연결(sodreal)"), ("/labper/web_runner", "web_runner")):
        pids = running(suffix)
        if pids:
            raise RuntimeError(f"{name} 이(가) 이미 켜져 있음 (PID {', '.join(pids)}). 먼저 끄고 다시 실행할 것")


def bringup(context):
    check_not_running()
    mode = LaunchConfiguration("mode").perform(context)
    host = LaunchConfiguration("host").perform(context) or HOST[mode]
    path = os.path.join(get_package_share_directory("m0609_rg2_bringup"), "launch", "bringup.launch.py")
    return [LogInfo(msg=f"로봇 {mode} {host} | 디스커버리 서버 {context.environment.get('ROS_DISCOVERY_SERVER')}"),
            IncludeLaunchDescription(PythonLaunchDescriptionSource(path), launch_arguments={
                "mode": mode, "host": host, "port": LaunchConfiguration("port")}.items())]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument("mode", default_value="real", choices=["real", "virtual"], description="실제 / 가상 로봇"),
        DeclareLaunchArgument("host", default_value="", description="로봇 IP. 비우면 real 192.168.1.100, virtual 127.0.0.1"),
        DeclareLaunchArgument("port", default_value="12345", description="로봇 포트"),
        DeclareLaunchArgument("runner", default_value="true", choices=["true", "false"], description="web_runner 도 켤지"),
        DeclareLaunchArgument("discovery", default_value=DISCOVERY, description="ROS_DISCOVERY_SERVER 값"),
        SetEnvironmentVariable("ROS_DISCOVERY_SERVER", LaunchConfiguration("discovery")),
        UnsetEnvironmentVariable("ROS_SUPER_CLIENT"),               # 켜져 있으면 서비스 응답을 못 받음
        SetEnvironmentVariable("ROS_AUTOMATIC_DISCOVERY_RANGE", "SUBNET"),
        OpaqueFunction(function=bringup),
        Node(package="labper", executable="web_runner", output="screen", emulate_tty=True,
             sigterm_timeout="15",                                  # 도는 작업을 멈추는 데 최대 10 초 걸림
             condition=IfCondition(LaunchConfiguration("runner"))),
    ])
