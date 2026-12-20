from setuptools import find_packages, setup

package_name = "rover_hw_driver"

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
    description="UART hardware driver, binary MCU protocol, gas adapter, odom diagnostics, and MCU emulator.",
    license="Apache-2.0",
    tests_require=["pytest"],
    entry_points={
        "console_scripts": [
            "base_driver = rover_hw_driver.base_driver_node:main",
            "gas_adapter = rover_hw_driver.gas_adapter_node:main",
            "odom_diagnostics = rover_hw_driver.odom_diagnostics_node:main",
            "fake_mcu = rover_hw_driver.fake_mcu:main",
        ],
    },
)
