from setuptools import find_packages, setup

package_name = "arm_teleop"

setup(
    name=package_name,
    version="0.0.1",
    packages=find_packages(exclude=["test"]),
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/" + package_name]),
        ("share/" + package_name, ["package.xml"]),
        ("share/" + package_name + "/launch", [
            "launch/teleop_sim.launch.py",
            "launch/teleop_only.launch.py",
        ]),
        ("share/" + package_name + "/config", [
            "config/teleop_keymaps.yaml",
        ]),
    ],
    install_requires=["setuptools"],
    zip_safe=True,
    maintainer="You",
    maintainer_email="you@example.com",
    description="Keyboard teleop (joint + Cartesian) for arm in ROS 2 Jazzy/Gazebo/MoveIt.",
    license="Apache-2.0",
    tests_require=["pytest"],
    entry_points={
        "console_scripts": [
            "teleop_keyboard = arm_teleop.teleop_keyboard:main",
        ],
    },
)