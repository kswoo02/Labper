# -*- coding: utf-8 -*-
# ============================================================
# cup_viz: 컵과 자리를 RViz 에 그림 (2026-12-15). 로봇은 움직이지 않음
#   /labper/cup_scene (MarkerArray): 책상, 초록 받침 (반투명), A 자리 병, 받는 병 (깔때기는 안 씀, 12-15 사용자), 치수 글자
#   TF base_link -> cup_link : 컵을 B 자리 받침에 꽂은 자리에 둠. 컵 모양은 urdf/cup.urdf (/cup/robot_description)
# [실행]  ros2 launch labper cup_view.launch.py     (RViz 까지 같이 켜짐)
# ============================================================
import rclpy
import tf2_ros
from geometry_msgs.msg import TransformStamped
from rclpy.executors import ExternalShutdownException
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from visualization_msgs.msg import Marker, MarkerArray

from labper.cup_shape import (CUP_BOTTOM_Z, CUP_D0, CUP_D1, CUP_H, CUP_XY, SITE)
from labper.wipe_move import BOTTLE_H, BOTTLE_W, BOTTLES, HOLDER_H, HOLDER_W, TABLE_Z
from labper.wipe_viz import FRAME, M, TABLE, col, pt

BOTTLE_BOTTOM_Z = 41.0                        # 병 바닥 Z: 병 입구 230.95 - 병 높이 190
CUP_CELL, RECV_CELL = (0, 1), (1, 3)          # 컵 자리(B), 받는 병 자리


class CupScene:
    def __init__(self, node):
        self.node, self.n = node, 0
        qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL, reliability=ReliabilityPolicy.RELIABLE)
        self.pub = node.create_publisher(MarkerArray, "/labper/cup_scene", qos)
        self.tf = tf2_ros.StaticTransformBroadcaster(node)
        t = TransformStamped()
        t.header.stamp = node.get_clock().now().to_msg()
        t.header.frame_id, t.child_frame_id = FRAME, "cup_link"
        t.transform.translation.x, t.transform.translation.y = CUP_XY[0] * M, CUP_XY[1] * M
        t.transform.translation.z = CUP_BOTTOM_Z * M
        t.transform.rotation.w = 1.0
        self.tf.sendTransform(t)
        self.pub.publish(MarkerArray(markers=self.scene()))

    def mk(self, kind, x, y, z, size, color, text=""):
        self.n += 1
        m = Marker()
        m.header.frame_id = FRAME
        m.ns, m.id, m.type, m.action = "cup_scene", self.n, kind, Marker.ADD
        m.pose.position, m.pose.orientation.w = pt(x, y, z), 1.0
        m.scale.x, m.scale.y, m.scale.z = (float(v) * M for v in size)
        m.color, m.text = color, text
        return m

    def scene(self):
        x0, x1, y0, y1, th = TABLE
        out = [self.mk(Marker.CUBE, (x0 + x1) / 2, (y0 + y1) / 2, TABLE_Z - th / 2, (x1 - x0, y1 - y0, th), col(0.87, 0.78, 0.62))]
        for cell, (bx, by) in BOTTLES.items():
            out.append(self.mk(Marker.CUBE, bx, by, TABLE_Z + HOLDER_H / 2, (HOLDER_W, HOLDER_W, HOLDER_H), col(0.15, 0.65, 0.3, 0.4)))
            if cell != CUP_CELL:
                out.append(self.mk(Marker.CUBE, bx, by, BOTTLE_BOTTOM_Z + BOTTLE_H / 2, (BOTTLE_W, BOTTLE_W, BOTTLE_H),
                                   col(0.85, 0.9, 0.95, 0.4)))
        fx, fy = BOTTLES[RECV_CELL]
        big = (0, 0, 22)
        white = col(1, 1, 1)
        out.append(self.mk(Marker.TEXT_VIEW_FACING, *CUP_XY, CUP_BOTTOM_Z + CUP_H + 35, big, white,
                           f"CUP ({SITE})  H{CUP_H:g}  D{CUP_D0:g}/{CUP_D1:g}"))
        out.append(self.mk(Marker.TEXT_VIEW_FACING, fx, fy, BOTTLE_BOTTOM_Z + BOTTLE_H + 50, big, white, "RECEIVER"))
        return out


def main():
    rclpy.init()
    node = rclpy.create_node("cup_viz")
    CupScene(node)
    print(f"컵 그림: B 자리 {CUP_XY}, 바닥 Z {CUP_BOTTOM_Z:g}, 윗면 Z {CUP_BOTTOM_Z + CUP_H:g}", flush=True)
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
