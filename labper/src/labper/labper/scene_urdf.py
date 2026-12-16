# -*- coding: utf-8 -*-
# ============================================================
# scene_urdf: 로봇팔·컵·병을 한 URDF 로 합침 (2026-12-16 사용자)
#   urdf/m0609_rg2.urdf  로봇팔 M0609 + 그리퍼 RG2 (ws_dsr 의 것을 보기용으로 옮김. 제어·gazebo 설정은 뺌)
#   urdf/cup.urdf, urdf/bottle.urdf  컵, 받는 병 (원점 = 바닥 가운데)
#   urdf/labper_scene.urdf  셋을 합친 것: A·B 자리 컵 2 개, 받는 병 1 개, 초록 받침, 책상. base_link = 로봇 좌표(DR_BASE)
#   컵 치수나 자리를 바꾸면 이 파일을 다시 돌린 뒤 빌드:  python3 -m labper.scene_urdf  (src/labper 폴더에서)
#   보기:  ros2 launch labper scene_view.launch.py   (로봇은 안 움직임)
# ============================================================
import copy
import os
import xml.etree.ElementTree as ET

from labper.cup_shape import CUP_BOTTOM_Z
from labper.pour_move import A_X, B_X
from labper.wipe_move import BOTTLES, HOLDER_H, HOLDER_W, TABLE_Z

URDF = os.path.join(os.path.dirname(os.path.realpath(__file__)), "..", "urdf")
BOTTLE_BOTTOM_Z = 41.0                        # 병 바닥 Z: 병 입구 230.95 - 병 높이 190
TABLE = (160.0, 860.0, -420.0, 420.0, 20.0)   # 책상 x0 x1 y0 y1 두께 (mm, 그림용 어림. wipe_viz 와 같음)


def box_link(name, size, rgba):
    link = ET.Element("link", name=name)
    for kind in ("visual", "collision"):
        e = ET.SubElement(link, kind)
        ET.SubElement(ET.SubElement(e, "geometry"), "box", size=" ".join(f"{v / 1000:g}" for v in size))
        if kind == "visual":
            ET.SubElement(ET.SubElement(e, "material", name=f"{name}_color"), "color", rgba=rgba)
    return link


def fixed(child, xyz):
    j = ET.Element("joint", name=f"base_link-{child}", type="fixed")
    ET.SubElement(j, "parent", link="base_link")
    ET.SubElement(j, "child", link=child)
    ET.SubElement(j, "origin", xyz=" ".join(f"{v / 1000:g}" for v in xyz), rpy="0 0 0")
    return j


def build():
    read = lambda name: ET.parse(os.path.join(URDF, name)).getroot()
    root = read("m0609_rg2.urdf")
    root.set("name", "labper_scene")
    x0, x1, y0, y1, th = TABLE
    root.append(box_link("table", (x1 - x0, y1 - y0, th), "0.87 0.78 0.62 1"))
    root.append(fixed("table", ((x0 + x1) / 2, (y0 + y1) / 2, TABLE_Z - th / 2)))
    for (row, col), (x, y) in BOTTLES.items():
        name = f"holder_{row}_{col}"
        root.append(box_link(name, (HOLDER_W, HOLDER_W, HOLDER_H), "0.15 0.65 0.3 0.4"))
        root.append(fixed(name, (x, y, TABLE_Z + HOLDER_H / 2)))
    for name, part, xyz in (("cup_a", "cup.urdf", (*A_X[:2], CUP_BOTTOM_Z)), ("cup_b", "cup.urdf", (*B_X[:2], CUP_BOTTOM_Z)),
                            ("bottle", "bottle.urdf", (*BOTTLES[(1, 3)], BOTTLE_BOTTOM_Z))):
        link = copy.deepcopy(read(part).find("link"))
        link.set("name", name)
        root.append(link)
        root.append(fixed(name, xyz))
    ET.indent(root)
    return root


if __name__ == "__main__":
    out = os.path.normpath(os.path.join(URDF, "labper_scene.urdf"))
    ET.ElementTree(build()).write(out, encoding="utf-8", xml_declaration=True)
    print("만듦:", out)
