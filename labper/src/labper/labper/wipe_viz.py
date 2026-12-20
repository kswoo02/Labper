# -*- coding: utf-8 -*-
# ============================================================
# wipe_viz: 걸레질(wipe_move) 을 RViz 에 실제처럼 보여 줌 (2026-12-15 사용자 요청)
#   /labper/wipe_scene (MarkerArray, 늦게 켠 RViz 도 받음) 에 그림:
#     책상(윗면 = 바닥 Z), 칸 격자와 이름, 초록 받침 75x75x40, 병 65x65x190 (반투명) + 뚜껑, 받침 둘레의 비켜 가는 거리(clear),
#     (2,0) 의 걸레, 지그재그 경로(파랑), 들어서 옮기는 길(점선 주황, Z LOW_Z), 로봇 바닥 표시
#   wipe_move 가 /labper/wipe 로 알리는 지금 목표·단계를 따라 빨간 공·글자와 지나온 자취(초록 선)를 그림
#   경로(debug 때만 그림)는 wipe_move 와 같은 계산 (make_plan) 이라 옵션도 같게 줌: pitch= clear= edge= tilt=
#   로봇 몸은 브링업의 robot_description / TF 로 RViz 가 그림 (가상 로봇이면 wipe_move 가 움직이는 대로 따라감)
# [실행]
#   ros2 run labper wipe_viz              RViz 창(labper/src/labper/rviz/wipe.rviz)도 같이 띄움
#   ros2 run labper wipe_viz debug        칸 격자·이름, 비켜 가는 거리, 계획 경로, 지금 목표·자취도 같이 그림 (기본은 책상·받침·병·걸레만)
#   ros2 run labper wipe_viz norviz       그림만 보냄 (이미 띄운 RViz 에 MarkerArray /labper/wipe_scene 를 더해서 봄)
#   -> 다른 터미널에서 가상 로봇으로 ros2 run labper wipe_move auto (가상은 그리퍼·힘 건너뜀)
# ============================================================
import json
import math
import os
import subprocess
import sys

import numpy as np
import rclpy
import tf2_ros
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from geometry_msgs.msg import Point
from std_msgs.msg import ColorRGBA, String
from visualization_msgs.msg import Marker, MarkerArray

from labper import names
from labper.wipe_move import (BOTTLE_H, BOTTLE_W, BOTTLES, CELL, COL_Y, COLLIDE_MARGIN, HOLDER_H, HOLDER_W, LOW_Z, RAG_CELL,
                             ROW_X, TABLE_Z, EXTRA_MARGIN, make_plan, obstacles)

FRAME = "base_link"
TABLE = (160.0, 860.0, -420.0, 420.0, 20.0)   # 책상 x0 x1 y0 y1 두께 (mm, 그림용 어림. 사진에 보이는 범위)
PEN_TOL = 1.0                                 # 손끝이 책상 면보다 이만큼(mm) 넘게 아래면 충돌로 봄
RAG_W = 250.0                                 # 걸레 크기 25 x 25 cm (사용자 알림)
RAG_HELD_W = 120.0                            # 집어서 끌고 갈 때 그리는 크기 (손끝에 모여 작아짐, 그림용)
FINGERS = ("rg2_left_inner_finger", "rg2_right_inner_finger")   # 손가락 링크 (TF). 손끝은 이 링크 메쉬의 가장 아래 점


def finger_points():
    """손가락 메쉬(inner_finger.stl, m) 의 꼭짓점 중 끝쪽(z 큰 쪽 1/5) 만 골라 둠 -> TF 로 옮겨 가장 낮은 점 = 손끝"""
    import struct
    from ament_index_python.packages import get_package_share_directory
    path = os.path.join(get_package_share_directory("onrobot_rg_description"), "meshes", "rg2", "visual", "inner_finger.stl")
    b = open(path, "rb").read()
    n = struct.unpack("<I", b[80:84])[0]
    v = np.frombuffer(b[84:84 + n * 50], dtype=np.dtype([("n", "<f4", 3), ("v", "<f4", 9), ("a", "<u2")]), count=n)["v"]
    v = np.unique(v.reshape(-1, 3), axis=0).astype(float)
    return v[v[:, 2] > v[:, 2].max() - (v[:, 2].max() - v[:, 2].min()) / 5]


RG2_LINKS = {"rg2_base_link": "base_link", "rg2_left_outer_knuckle": "outer_knuckle", "rg2_left_inner_knuckle": "inner_knuckle",
             "rg2_left_inner_finger": "inner_finger", "rg2_right_outer_knuckle": "outer_knuckle",
             "rg2_right_inner_knuckle": "inner_knuckle", "rg2_right_inner_finger": "inner_finger"}
ARM_LINKS = {"link_6": ["MF0609_6_0"], "link_5": ["MF0609_5_0"], "link_4": ["MF0609_4_0", "MF0609_4_1"]}


def stl_points(path):
    import struct
    b = open(path, "rb").read()
    n = struct.unpack("<I", b[80:84])[0]
    v = np.frombuffer(b[84:84 + n * 50], dtype=np.dtype([("n", "<f4", 3), ("v", "<f4", 9), ("a", "<u2")]), count=n)["v"]
    return np.unique(v.reshape(-1, 3), axis=0).astype(float)


def dae_points(path, scale=0.001):
    """collada 메쉬 꼭짓점 (노드 matrix 적용, URDF 의 scale 0.001 곱해 m)"""
    import xml.etree.ElementTree as ET
    ns = {"c": "http://www.collada.org/2005/11/COLLADASchema"}
    r = ET.parse(path).getroot()
    geo = {}
    for g in r.findall(".//c:library_geometries/c:geometry", ns):
        m = g.find("c:mesh", ns)
        src = m.find("c:vertices/c:input[@semantic='POSITION']", ns).get("source")[1:]
        geo[g.get("id")] = np.array(m.find(f"c:source[@id='{src}']/c:float_array", ns).text.split(), float).reshape(-1, 3)
    out = []

    def walk(node, T):
        mt = node.find("c:matrix", ns)
        if mt is not None:
            T = T @ np.array(mt.text.split(), float).reshape(4, 4)
        for ig in node.findall("c:instance_geometry", ns):
            out.append(geo[ig.get("url")[1:]] @ T[:3, :3].T + T[:3, 3])
        for ch in node.findall("c:node", ns):
            walk(ch, T)
    for n in r.findall(".//c:visual_scene/c:node", ns):
        walk(n, np.eye(4))
    return np.vstack(out) * float(r.find("c:asset/c:unit", ns).get("meter", 1)) * scale


def body_points():
    """그리퍼(rg2 STL) + 손목·팔뚝(link_4~6 collision dae) 꼭짓점: {TF 프레임: 점(m)}"""
    from ament_index_python.packages import get_package_share_directory
    rg = os.path.join(get_package_share_directory("onrobot_rg_description"), "meshes", "rg2", "visual")
    arm = os.path.join(get_package_share_directory("dsr_description2"), "meshes", "m0609_collision")
    out = {f: stl_points(os.path.join(rg, m + ".stl")) for f, m in RG2_LINKS.items()}
    for f, ms in ARM_LINKS.items():
        out[f] = np.vstack([dae_points(os.path.join(arm, m + ".dae")) for m in ms])
    return out


def quat_mat(q):
    x, y, z, w = q.x, q.y, q.z, q.w
    return np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
                     [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
                     [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]])
M = 0.001


def col(r, g, b, a=1.0):
    return ColorRGBA(r=float(r), g=float(g), b=float(b), a=float(a))


def pt(x, y, z):
    return Point(x=float(x) * M, y=float(y) * M, z=float(z) * M)


class Viz:
    def __init__(self, node, pitch, clear, edge, tilt, debug=False):
        self.node, self.clear, self.debug = node, clear, debug
        qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL, reliability=ReliabilityPolicy.RELIABLE)
        self.pub = node.create_publisher(MarkerArray, "/labper/wipe_scene", qos)
        self.groups, self.info = make_plan(pitch, clear, edge, tilt) if debug else ([], {"links": [], "back": []})
        self.trail, self.now, self.phase = [], None, "waiting for wipe_move"
        self.top = TABLE_Z                                   # 책상 윗면 Z (mm) = 바닥 Z. 가상 wipe_move 는 TCP 를 손가락 끝으로 씀
        self.hit, self.hit_max = False, 0.0                  # 손끝이 책상 아래로 들어갔는지, 가장 깊이 들어간 mm
        self.rag = [ROW_X[RAG_CELL[0]], COL_Y[RAG_CELL[1]], None]   # 걸레 x, y, 들린 높이(None 이면 책상 위)
        self.held = False
        self.tf = tf2_ros.Buffer()
        self.tfl = tf2_ros.TransformListener(self.tf, node)
        try:
            self.fpts = finger_points()
        except Exception as e:
            print(f"손가락 메쉬를 못 읽어 걸레가 따라가지 않음: {e}", flush=True)
            self.fpts = None
        try:
            self.body = body_points()
        except Exception as e:
            print(f"그리퍼·팔 메쉬를 못 읽어 병·받침 충돌은 안 봄: {e}", flush=True)
            self.body = None
        self.obs = obstacles()                               # 받침·병 상자 (mm)
        self.near = {o[0]: 1e9 for o in self.obs}            # 물체마다 가장 가까웠던 거리 (mm, 0 이하 = 겹침)
        self.bumped = set()                                  # 겹친 물체 (빨갛게)
        node.create_subscription(String, names.WIPE_TOPIC, self.on_wipe, 50)
        self.ids = 0
        self.static = self.scene()
        self.publish()
        node.create_timer(0.1, self.follow)
        node.create_timer(0.5, self.publish)

    def tips(self):
        """TF 로 두 손끝의 가장 낮은 점 (mm, base_link). 못 구하면 None"""
        if self.fpts is None:
            return None
        out = []
        for f in FINGERS:
            try:
                t = self.tf.lookup_transform(FRAME, f, rclpy.time.Time())
            except Exception:
                return None
            r, p = quat_mat(t.transform.rotation), t.transform.translation
            w = self.fpts @ r.T + np.array([p.x, p.y, p.z])
            out.append(w[np.argmin(w[:, 2])] * 1000.0)
        return out

    def check_body(self):
        """그리퍼·손목·팔뚝 메쉬 점과 받침·병 상자 사이 가장 가까운 거리. 겹치면 그 물체를 빨갛게, 여유(COLLIDE_MARGIN) 안이면 알림"""
        if self.body is None:
            return
        pts, who = [], []
        for f, v in self.body.items():
            try:
                t = self.tf.lookup_transform(FRAME, f, rclpy.time.Time())
            except Exception:
                return
            p = t.transform.translation
            pts.append(v @ quat_mat(t.transform.rotation).T + np.array([p.x, p.y, p.z]))
            who += [f] * len(v)
        P = np.vstack(pts) * 1000.0
        changed = False
        for name, c, h, ex in self.obs:
            d = np.abs(P - np.array(c)) - np.array(h)
            out = np.linalg.norm(np.maximum(d, 0.0), axis=1)
            all_d = np.where((d <= 0).all(axis=1), d.max(axis=1), out)       # 안에 들어가면 음수(파고든 깊이)
            i = int(np.argmin(all_d))
            dist = float(all_d[i])
            if dist < self.near[name] - 1.0 and dist < COLLIDE_MARGIN + ex:
                dh, dv = math.hypot(*np.maximum(d[i, :2], 0.0)), max(0.0, d[i, 2])
                print(f"{'!! 충돌' if dist <= 0 else '주의: 가까움'}: {name} 까지 {dist:.1f} mm (옆 {dh:.0f}, 위아래 {dv:.0f}, {who[i]}) "
                      f"({self.phase})", flush=True)
            self.near[name] = min(self.near[name], dist)
            if dist <= 0 and name not in self.bumped:
                self.bumped.add(name)
                changed = True
        if changed:
            self.ids = 0
            self.static = self.scene()
            self.publish()

    def report(self):
        txt = ", ".join(f"{k} {v:.0f}" for k, v in self.near.items() if v < 1e8)
        print(f"이번 실행에서 가장 가까웠던 거리 (mm): {txt} | 책상 아래로 가장 깊이 {self.hit_max:.1f} mm", flush=True)
        self.near = {o[0]: 1e9 for o in self.obs}            # 다음 실행은 새로 셈 (빨간 표시는 남김)
        self.hit_max = 0.0

    def follow(self):
        """손끝이 책상(충돌체)을 뚫는지 늘 보고, 걸레를 집은 동안 손끝을 따라 걸레를 옮김 (바닥에 대고 끌면 책상 위, 들면 매달림)"""
        self.check_body()
        tp = self.tips()
        if tp is None:
            return
        x, y = (tp[0][0] + tp[1][0]) / 2, (tp[0][1] + tp[1][1]) / 2
        z = min(tp[0][2], tp[1][2])
        x0, x1, y0, y1, _ = TABLE
        depth = self.top - z
        if depth > PEN_TOL and x0 <= x <= x1 and y0 <= y <= y1:
            if depth > self.hit_max + 1.0:
                print(f"!! 충돌: 손끝이 책상 아래 {depth:.1f} mm (x {x:.0f} y {y:.0f} z {z:.1f}, {self.phase})", flush=True)
            self.hit_max = max(self.hit_max, depth)
            if not self.hit:
                self.hit = True
                self.ids = 0
                self.static = self.scene()
                self.publish()
        if not self.held:
            return
        self.rag = [x, y, None if z <= self.top + 3.0 else z]
        self.publish()

    def mk(self, ns, kind, color, scale=(1.0, 1.0, 1.0)):
        self.ids += 1
        m = Marker()
        m.header.frame_id = FRAME
        m.ns, m.id, m.type, m.action = ns, self.ids, kind, Marker.ADD
        m.pose.orientation.w = 1.0
        m.scale.x, m.scale.y, m.scale.z = (float(v) for v in scale)
        m.color = color
        return m

    def box(self, ns, x, y, z, sx, sy, sz, color):
        m = self.mk(ns, Marker.CUBE, color, (sx * M, sy * M, sz * M))
        m.pose.position = pt(x, y, z)
        return m

    def text(self, ns, x, y, z, s, size=25.0, color=None):
        m = self.mk(ns, Marker.TEXT_VIEW_FACING, color or col(1, 1, 1), (0, 0, size * M))
        m.pose.position = pt(x, y, z)
        m.text = s
        return m

    def strip(self, ns, pts, z, color, width=4.0, kind=Marker.LINE_STRIP):
        m = self.mk(ns, kind, color, (width * M, 0, 0))
        m.points = [pt(p[0], p[1], z) for p in pts]
        return m

    def scene(self):
        out = []
        x0, x1, y0, y1, th = TABLE
        out.append(self.box("table", (x0 + x1) / 2, (y0 + y1) / 2, self.top - th / 2, x1 - x0, y1 - y0, th,
                            col(0.9, 0.25, 0.2) if self.hit else col(0.87, 0.78, 0.62)))   # 뚫리면 빨갛게
        out.append(self.mk("base", Marker.CYLINDER, col(0.3, 0.3, 0.35), (0.16, 0.16, 0.05)))
        out[-1].pose.position = pt(0, 0, 25)
        if self.debug:
            out += self.debug_scene()
        # 받침·병·뚜껑
        for (r, c), (bx, by) in BOTTLES.items():
            red = col(0.95, 0.15, 0.15)
            out.append(self.box("holders", bx, by, self.top + HOLDER_H / 2, HOLDER_W, HOLDER_W, HOLDER_H,
                                red if f"받침({r},{c})" in self.bumped else col(0.15, 0.65, 0.3)))
            out.append(self.box("bottles", bx, by, self.top + HOLDER_H + BOTTLE_H / 2, BOTTLE_W, BOTTLE_W, BOTTLE_H,
                                red if f"병({r},{c})" in self.bumped else col(0.85, 0.9, 0.95, 0.45)))
            cap = self.mk("bottles", Marker.CYLINDER, col(0.97, 0.97, 0.97), (0.05, 0.05, 0.02))
            cap.pose.position = pt(bx, by, self.top + HOLDER_H + BOTTLE_H + 10)
            out.append(cap)
        return out

    def debug_scene(self):
        """debug 일 때만: 로봇 바닥 글자, 칸 격자·이름, 받침 둘레 비켜 가는 거리, 계획 경로"""
        out = [self.text("base", 0, -150, 120, "robot base (0,0)", 30)]
        half = CELL / 2
        grid = []
        for r, x in ROW_X.items():
            for c, y in COL_Y.items():
                sq = [(x - half, y - half), (x - half, y + half), (x + half, y + half), (x + half, y - half)]
                for a, b in zip(sq, sq[1:] + sq[:1]):
                    grid += [a, b]
                bottle = (r, c) in BOTTLES
                out.append(self.text("cells", x, y, TABLE_Z + (HOLDER_H + BOTTLE_H + 40 if bottle else 8), f"({r},{c})", 28,
                                     col(1, 0.9, 0.4) if bottle else col(0.25, 0.25, 0.25)))
        out.append(self.strip("cells", grid, TABLE_Z + 0.5, col(0.55, 0.5, 0.45), 2.0, Marker.LINE_LIST))
        for (r, c), (bx, by) in BOTTLES.items():
            h, k, ring = HOLDER_W / 2, self.clear, []
            for i in range(49):                              # 받침 둘레 + clear (모서리는 둥글게)
                t = 2 * math.pi * i / 48
                cx, cy = math.cos(t), math.sin(t)
                ring.append((bx + math.copysign(h, cx) + k * cx, by + math.copysign(h, cy) + k * cy))
            out.append(self.strip("clearance", ring, TABLE_Z + 1, col(1, 0.3, 0.3, 0.8), 2.0))
        # 경로
        for g in self.groups:
            out.append(self.strip("plan", g, TABLE_Z + 2, col(0.2, 0.45, 1.0, 0.9), 3.0))
        for r in self.info["links"] + [self.info["back"]]:
            dash = []
            for a, b in zip(r, r[1:]):
                n = max(1, int(math.dist(a, b) / 20))
                for i in range(0, n, 2):
                    dash += [(a[0] + (b[0] - a[0]) * i / n, a[1] + (b[1] - a[1]) * i / n),
                             (a[0] + (b[0] - a[0]) * (i + 1) / n, a[1] + (b[1] - a[1]) * (i + 1) / n)]
            out.append(self.strip("plan_lift", dash, LOW_Z, col(1.0, 0.6, 0.1), 3.0, Marker.LINE_LIST))
        return out

    def on_wipe(self, msg):
        try:
            d = json.loads(msg.data)
        except ValueError:
            return
        if d.get("rag") == "held" and not self.held:
            tp = self.tips()
            if tp is not None:                               # 집는 순간 손끝 높이 (책상 면 = 바닥 Z 와 얼마나 맞는지)
                z = min(tp[0][2], tp[1][2])
                print(f"걸레 집음: 손끝 Z {z:.1f} (책상 면 {self.top:g} 보다 {z - self.top:+.1f} mm)", flush=True)
            self.held = True
        elif d.get("rag") == "down" and self.held:
            self.held = False
            self.rag[2] = None
            self.report()
        if "target" not in d:
            self.publish()
            return
        self.now = d.get("target")
        self.count = getattr(self, "count", 0) + 1
        if self.now:                                        # RViz 글꼴에 한글이 없어서 글자는 영문·숫자로
            self.phase = f"move {self.count}: x {self.now[0]:.0f}  y {self.now[1]:.0f}  z {self.now[2]:.0f}"
        if self.now:
            self.trail.append(tuple(self.now))
            self.trail = self.trail[-2000:]
        self.publish()

    def publish(self):
        arr = MarkerArray()
        arr.markers = list(self.static)
        self.ids = 10000
        rx, ry, rz = self.rag
        w = RAG_HELD_W if self.held else RAG_W
        arr.markers.append(self.box("rag", rx, ry, (self.top + 1.5) if rz is None else rz - 1.5, w, w, 3, col(1.0, 0.8, 0.1, 0.9)))
        if not self.debug:                                  # 좌표·경로·자취는 debug 에서만
            self.pub.publish(arr)
            return
        info = self.text("status", 600, 0, 520, self.phase, 32, col(1, 1, 1))     # (debug 에서만)
        arr.markers.append(info)
        if self.now:
            s = self.mk("target", Marker.SPHERE, col(1, 0.1, 0.1), (0.025, 0.025, 0.025))
            s.pose.position = pt(*self.now)
            arr.markers.append(s)
        if len(self.trail) > 1:
            m = self.mk("trail", Marker.LINE_STRIP, col(0.1, 0.9, 0.3), (0.004, 0, 0))
            m.points = [pt(*p) for p in self.trail]
            arr.markers.append(m)
        self.pub.publish(arr)


def main():
    args = sys.argv[1:]
    opts = dict(a.split("=", 1) for a in args if "=" in a)
    flags = {a for a in args if "=" not in a}
    if flags - {"norviz", "debug"} or set(opts) - {"pitch", "clear", "edge", "tilt", "m13"}:
        sys.exit("쓰는 법: wipe_viz [norviz] [debug] [pitch=60] [clear=45] [edge=15] [tilt=20] [m13=50]  (wipe_move 와 같은 값으로)")
    pitch, clear, edge = float(opts.get("pitch", 60)), float(opts.get("clear", 45)), float(opts.get("edge", 15))
    rclpy.init()
    node = rclpy.create_node("wipe_viz")
    if "m13" in opts:
        EXTRA_MARGIN[(1, 3)] = float(opts["m13"]) - COLLIDE_MARGIN
    Viz(node, pitch, clear, edge, float(opts.get("tilt", 20)), "debug" in flags)
    rv = None
    if "norviz" not in flags:
        try:                                                     # 설치된 패키지 share/labper/rviz, 없으면 소스 폴더
            from ament_index_python.packages import get_package_share_directory
            cfg = os.path.join(get_package_share_directory("labper"), "rviz", "wipe.rviz")
        except Exception:
            cfg = ""
        if not os.path.exists(cfg):
            cfg = os.path.join(os.path.dirname(os.path.dirname(os.path.realpath(__file__))), "rviz", "wipe.rviz")
        rv = subprocess.Popen(["rviz2", "-d", cfg])
        print(f"RViz: {cfg}", flush=True)
    print("그림 보내는 중: /labper/wipe_scene (Ctrl+C = 끝)", flush=True)
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        if rv and rv.poll() is None:
            rv.terminate()
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
