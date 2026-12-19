from setuptools import find_packages, setup

package_name = "rover_gas"

setup(
    name=package_name,
    version="0.1.0",
    packages=find_packages(exclude=["test"]),
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/" + package_name]),
        ("share/" + package_name, ["package.xml"]),
    ],
    install_requires=["setuptools"],
    zip_safe=True,
    maintainer="Marmik97",
    maintainer_email="parmarmarmik2005@gmail.com",
    description=" analytic gas field, sensor models, screening-flag evaluator, and sim-only ROS 2 gas node.",
    license="Apache-2.0",
    tests_require=["pytest"],
    entry_points={
        "console_scripts": [
            "gas_sim_node = rover_gas.gas_sim_node:main",
        ],
    },
)
