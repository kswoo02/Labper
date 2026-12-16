from glob import glob

from setuptools import find_packages, setup

package_name = "labper"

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
            "full_process = labper.full_process:main",
            "full_test = labper.full_test:logged",
            "full_abc = labper.full_abc:logged",
            "full_fast = labper.full_fast:main",
            "web_runner = labper.web_runner:main",
            "pour_unit = labper.pour_unit:main",
            "weigh_lift = labper.weigh_lift:main",
            "gripper_probe = labper.gripper_probe:main",
            "tilt_probe = labper.tilt_probe:main",
            "pour_target = labper.pour_target:main",
            "pour_test = labper.pour_test:main",
            "hyst_test = labper.hyst_test:main",
            "wipe_move = labper.wipe_move:main",
            "wipe_viz = labper.wipe_viz:main",
            "cup_viz = labper.cup_viz:main",
            "cup_grip = labper.cup_grip:main",
            "cup_pour = labper.cup_pour:main",
        ],
    },
)
