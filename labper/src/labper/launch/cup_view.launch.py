# -*- coding: utf-8 -*-
# ============================================================
# cup_view.launch.py: 컵(urdf/cup.urdf)과 자리를 RViz 로 봄 (2026-12-15). 로봇을 움직이지 않음, 로봇 연결 없이도 됨
#   ros2 launch labper cup_view.launch.py            rviz:=false 면 창 없이 그림만 보냄
# ============================================================
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    share = get_package_share_directory("labper")
    with open(os.path.join(share, "urdf", "cup.urdf"), encoding="utf-8") as f:
        urdf = f.read()
    return LaunchDescription([
        DeclareLaunchArgument("rviz", default_value="true"),
        # 이름공간 cup: 로봇의 robot_description 과 섞이지 않게
        Node(package="robot_state_publisher", executable="robot_state_publisher", namespace="cup",
             parameters=[{"robot_description": urdf}]),
        Node(package="labper", executable="cup_viz", output="screen", emulate_tty=True),
        Node(package="rviz2", executable="rviz2", arguments=["-d", os.path.join(share, "rviz", "cup.rviz")],
             condition=IfCondition(LaunchConfiguration("rviz"))),
    ])
