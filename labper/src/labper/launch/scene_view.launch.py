# -*- coding: utf-8 -*-
# ============================================================
# scene_view.launch.py: 로봇팔·컵·병을 합친 urdf/labper_scene.urdf 를 RViz 로 봄 (2026-12-16). 로봇을 움직이지 않음, 로봇 연결 없이도 됨
#   ros2 launch labper scene_view.launch.py          작은 창의 막대로 관절을 움직여 볼 수 있음 (그림만)
#   gui:=false 면 막대 창 없이 시작 자세 그대로, rviz:=false 면 RViz 없이
#   이름공간·좌표 이름에 scene 을 붙여서, 실제 로봇이 켜져 있어도 섞이지 않음
# ============================================================
import math
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition, UnlessCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

START = {"zeros.joint_3": math.pi / 2, "zeros.joint_5": math.pi / 2}     # 시작좌표 자세 (pour_move.START_J)


def generate_launch_description():
    share = get_package_share_directory("labper")
    with open(os.path.join(share, "urdf", "labper_scene.urdf"), encoding="utf-8") as f:
        urdf = f.read()
    gui = LaunchConfiguration("gui")
    joints = {"namespace": "scene", "parameters": [{"robot_description": urdf, **START}]}
    return LaunchDescription([
        DeclareLaunchArgument("gui", default_value="true"),
        DeclareLaunchArgument("rviz", default_value="true"),
        Node(package="robot_state_publisher", executable="robot_state_publisher", namespace="scene",
             parameters=[{"robot_description": urdf, "frame_prefix": "scene/"}]),
        Node(package="joint_state_publisher_gui", executable="joint_state_publisher_gui", condition=IfCondition(gui), **joints),
        Node(package="joint_state_publisher", executable="joint_state_publisher", condition=UnlessCondition(gui), **joints),
        Node(package="rviz2", executable="rviz2", name="scene_rviz", arguments=["-d", os.path.join(share, "rviz", "scene.rviz")],
             condition=IfCondition(LaunchConfiguration("rviz"))),
    ])
