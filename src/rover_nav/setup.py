from glob import glob
import os
from setuptools import find_packages, setup

package_name = "rover_nav"

setup(
    name=package_name,
    version="0.1.0",
    packages=find_packages(exclude=["test"]),
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/" + package_name]),
        ("share/" + package_name, ["package.xml"]),
        (os.path.join("share", package_name, "launch"), glob("launch/*.launch.py")),
        (os.path.join("share", package_name, "rviz"), glob("rviz/*.rviz")),
    ],
    install_requires=["setuptools"],
    zip_safe=True,
    maintainer="Marmik97",
    maintainer_email="parmarmarmik2005@gmail.com",
    description="Simulator-agnostic navigation preprocessing and SLAM/Nav2 utilities.",
    license="Apache-2.0",
    tests_require=["pytest"],
    entry_points={
        "console_scripts": [
            "scan_mask_node = rover_nav.scan_mask_node:main",
            "cliff_detector = rover_nav.cliff_detector_node:main",
            "velocity_guard = rover_nav.velocity_guard_node:main",
            "frontier_explorer = rover_nav.frontier_explorer_node:main",
        ],
    },
)
