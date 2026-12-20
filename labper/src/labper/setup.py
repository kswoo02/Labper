import os
import sys
from glob import glob

from setuptools import find_packages, setup

package_name = "labper"


def write_version():
    """빌드한 코드의 버전을 설치본에 적어 둠 (labper/code_version.py 가 읽음). 못 적어도 빌드는 계속함"""
    here = os.path.dirname(os.path.abspath(__file__))
    try:
        sys.path.insert(0, here)
        from labper.code_version import from_git
        with open(os.path.join(here, package_name, "_version.py"), "w", encoding="utf-8") as f:
            f.write(f'VERSION = "{from_git(here)}"      # 빌드할 때 자동으로 만듦. git 에 안 올림\n')
    except Exception as e:
        print(f"버전을 적지 못함: {e}", file=sys.stderr)


write_version()

setup(
    name=package_name,
    version="0.1.0",
    packages=find_packages(exclude=["test"]),
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/" + package_name]),
        ("share/" + package_name, ["package.xml"]),
        ("share/" + package_name + "/launch", glob("launch/*.launch.py")),
        ("share/" + package_name + "/rviz", glob("rviz/*.rviz")),
        ("share/" + package_name + "/urdf", glob("urdf/*.urdf")),
        ("share/" + package_name + "/meshes", glob("meshes/*.stl")),
        ("share/" + package_name + "/meshes/m0609", glob("meshes/m0609/*")),
        ("share/" + package_name + "/meshes/rg2", ["meshes/rg2/LICENSE"]),
        ("share/" + package_name + "/meshes/rg2/visual", glob("meshes/rg2/visual/*.stl")),
        ("share/" + package_name + "/meshes/rg2/collision", glob("meshes/rg2/collision/*.stl")),
    ],
    install_requires=["setuptools"],
    zip_safe=True,
    maintainer="labper",
    maintainer_email="tastestar91@gmail.com",
    description="랩퍼 로봇 제어 (Doosan M0609 + RG2)",
    license="Apache-2.0",
    entry_points={
        "console_scripts": [
            "key_move = labper.key_move:main",
            "pg_import = labper.pg_import:main",
            "slot_move = labper.slot_move:main",
            "lid_open = labper.lid_open:main",
            "pour_move = labper.pour_move:main",
            "lid_close = labper.lid_close:main",
            "shake_move = labper.shake_move:main",
            "full_process = labper.full_process:logged",
            "full_test = labper.full_process:logged",      # 옛 이름 (12-19)
            "full_fast = labper.full_fast:logged",
            "web_runner = labper.web_runner:main",
            "wipe_move = labper.wipe_move:main",
            "wipe_viz = labper.wipe_viz:main",
            "cup_viz = labper.cup_viz:main",
            "cup_grip = labper.cup_grip:main",
            "cup_pour = labper.cup_pour:main",
            "handover = labper.handover:main",
            "grip_view = labper.grip_view:main",
            "table_spot = labper.table_spot:main",
        ],
    },
)
