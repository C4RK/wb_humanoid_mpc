import os
from glob import glob
from setuptools import setup

package_name = "remote_control"

setup(
    name=package_name,
    version="0.0.0",
    packages=[package_name],
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/" + package_name]),
        ("share/" + package_name, ["package.xml"]),
        (os.path.join("share", package_name, "launch"), glob("launch/*.launch.py")),
    ],
    install_requires=["setuptools"],
    zip_safe=True,
    maintainer="Manuel Yves Galliker",
    maintainer_email="manuel.galliker@gmx.ch",
    description="Ros2 remote control interfaces",
    license="BSD-3",
    tests_require=["pytest"],
    entry_points={
        "console_scripts": [
            "base_velocity_controller_gui = remote_control.base_velocity_controller_gui:main",
            "xbox_velocity_publisher = remote_control.xbox_walking_command_publisher:main",
            "em_tracker_node = remote_control.em_tracker_node:main",
            "calibration_node = remote_control.calibration_node:main",
            "retargeting_node = remote_control.retargeting_node:main",
            "dual_em_tracker_node = remote_control.dual_em_tracker_node:main",
            "dual_em_tracker_bt_node = remote_control.dual_em_tracker_bt_node:main",
            "dual_calibration_node = remote_control.dual_calibration_node:main",
            "dual_retargeting_node = remote_control.dual_retargeting_node:main",
            "dual_arm_target_merger = remote_control.dual_arm_target_merger:main",
            "dual_receiver_rigidity_check = remote_control.dual_receiver_rigidity_check:main",
            "dual_raw_quaternion_check = remote_control.dual_raw_quaternion_check:main",
            "arm_target_udp_sender = remote_control.arm_target_udp_sender:main",
            "pose_sequence_node = remote_control.pose_sequence_node:main",
            "check_quaternion_stability = remote_control.check_quaternion_stability:main",
        ],
    },
)
