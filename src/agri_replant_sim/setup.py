from glob import glob
import os
from setuptools import find_packages, setup

package_name = "agri_replant_sim"


def collect_files(root_dir):
    data_files = []
    for dirpath, _, filenames in os.walk(root_dir):
        if not filenames:
            continue
        install_dir = os.path.join("share", package_name, dirpath)
        files = [os.path.join(dirpath, f) for f in sorted(filenames)]
        data_files.append((install_dir, files))
    return data_files


data_files = [
    ("share/ament_index/resource_index/packages", ["resource/" + package_name]),
    ("share/" + package_name, ["package.xml", "README.md"]),
    ("share/" + package_name + "/config", glob("config/*")),
    ("share/" + package_name + "/launch", glob("launch/*.launch.py")),
    ("share/" + package_name + "/scripts", glob("scripts/*")),
    ("share/" + package_name + "/world", glob("world/*.sdf")),
]
if os.path.isdir("models"):
    data_files.extend(collect_files("models"))

setup(
    name=package_name,
    version="0.1.0",
    packages=find_packages(exclude=["test"]),
    data_files=data_files,
    install_requires=["setuptools", "PyYAML", "numpy", "Pillow"],
    zip_safe=True,
    maintainer="bb88",
    maintainer_email="1852616424@qq.com",
    description="Gazebo Sim (gz) paddy field world generator and assets for agri-replant PX4 SITL.",
    license="Apache-2.0",
    entry_points={
        "console_scripts": [
            "generate_mission02_world = agri_replant_sim.generate_mission02_world:main",
            "px4_sim_launcher = agri_replant_sim.px4_sim_launcher:main",
            "qgc_video_bridge = agri_replant_sim.qgc_video_bridge:main",
        ],
    },
)
