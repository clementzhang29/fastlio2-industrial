from glob import glob
import os

from setuptools import find_packages, setup


package_name = "otis_cabinet_bridge"

setup(
    name=package_name,
    version="1.0.0",
    packages=find_packages(exclude=["test"]),
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/" + package_name]),
        ("share/" + package_name, ["package.xml"]),
        (os.path.join("share", package_name, "launch"), glob("launch/*.launch.py")),
        (os.path.join("share", package_name, "config"), glob("config/*.yaml")),
        (os.path.join("share", package_name, "web"), glob("web/*")),
        (os.path.join("share", package_name, "docs"), glob("docs/*")),
        (os.path.join("share", package_name, "scripts"), glob("scripts/*")),
        (os.path.join("share", package_name, "deploy"), glob("deploy/*")),
    ],
    install_requires=["setuptools"],
    zip_safe=False,
    maintainer="EIT OTIS project team",
    maintainer_email="devnull@example.com",
    description="ROS 2 Modbus TCP bridge for OTIS docking cabinet JBG-MODBUS-V2.0",
    license="Apache-2.0",
    entry_points={
        "console_scripts": [
            "cabinet_bridge = otis_cabinet_bridge.cabinet_node:main",
            "mock_cabinet = otis_cabinet_bridge.mock_node:main",
            "web_gateway = otis_cabinet_bridge.web_node:main",
            "delivery_mission = otis_cabinet_bridge.mission_node:main",
            "vision_pub_node = otis_cabinet_bridge.vision_pub_node:main",
        ],
    },
)
