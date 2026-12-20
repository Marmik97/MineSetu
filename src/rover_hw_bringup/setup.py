from glob import glob
import os
from setuptools import find_packages, setup

package_name = "rover_hw_bringup"

setup(
    name=package_name,
    version="0.1.0",
    packages=find_packages(exclude=["test"]),
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/" + package_name]),
        ("share/" + package_name, ["package.xml"]),
        (os.path.join("share", package_name, "launch"), glob("launch/*.launch.py")),
    ],
    install_requires=["setuptools"],
    zip_safe=True,
    maintainer="Marmik97",
    maintainer_email="parmarmarmik2005@gmail.com",
    description="Hardware bringup launch package for the tracked mine-exploration rover.",
    license="Apache-2.0",
    tests_require=["pytest"],
)
