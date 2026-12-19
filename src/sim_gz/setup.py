from setuptools import find_packages, setup

package_name = "sim_gz"

setup(
    name=package_name,
    version="0.1.0",
    packages=find_packages(exclude=["test"]),
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/" + package_name]),
        ("share/" + package_name, ["package.xml"]),
        ("share/" + package_name + "/config", ["config/bridge.yaml"]),
        ("share/" + package_name + "/launch", ["launch/gz_sim.launch.py"]),
        ("share/" + package_name + "/urdf", ["urdf/rover_gz.urdf.xacro"]),
    ],
    install_requires=["setuptools"],
    zip_safe=True,
    maintainer="Marmik97",
    maintainer_email="parmarmarmik2005@gmail.com",
    description="Gazebo Fortress simulation backend (SDF generator and gz bridge).",
    license="Apache-2.0",
    tests_require=["pytest"],
    entry_points={
        "console_scripts": [
            "tof_adapter = sim_gz.tof_adapter:main",
            "gt_pose_relay = sim_gz.gt_pose_relay:main",
            "sensor_cov_adapter = sim_gz.sensor_cov_adapter:main",
            "rockfall_spawner = sim_gz.rockfall_spawner:main",
        ],
    },
)
