#!/usr/bin/env python3

"""Combine the left and right arm targets into one MPC joint vector.

Two dual_retargeting_node instances run with output_mode:=arm and publish

    /arm_target/left   (sensor_msgs/JointState, left_* joint names)
    /arm_target/right  (sensor_msgs/JointState, right_* joint names)

This node writes them into the MPC joint vector (DEFAULT_JOINT_STATE, legs and
waist at their defaults) and publishes it on /arm_joint_target_sim. Each
retargeting node already keeps its own arm clear of the torso; this node adds
the arm-versus-arm check: a combined target whose arm capsules come closer than
arm_collision_margin_m is not published and the last safe combined target is
repeated instead.

An arm whose target stops arriving keeps its last value (warning after
stale_timeout_s); an arm that has never sent a target stays at the default pose.
"""

import math
import time

import numpy as np
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from sensor_msgs.msg import JointState

from remote_control.arm_side import (
    ARM_SIDES,
    SIDE_ARM_TARGET_TOPICS,
    SIDE_JOINT_INDICES,
    SIDE_JOINT_NAMES,
)
from remote_control.g1_arm_collision import arm_arm_clearance
from remote_control.retargeting_node import DEFAULT_JOINT_STATE


class DualArmTargetMerger(Node):
    def __init__(self):
        super().__init__('dual_arm_target_merger')
        self.declare_parameter('output_topic', '/arm_joint_target_sim')
        # 23 = MPC model with right_wrist_roll_joint free (since 2026-12-04);
        # 22 only for an older model in which it is fixed.
        self.declare_parameter('joint_dim', len(DEFAULT_JOINT_STATE))
        self.declare_parameter('enable_arm_collision_check', True)
        self.declare_parameter('arm_collision_margin_m', 0.03)
        self.declare_parameter('stale_timeout_s', 0.25)
        self.declare_parameter('publish_rate_hz', 50.0)

        self.output_topic = str(self.get_parameter('output_topic').value)
        self.joint_dim = int(self.get_parameter('joint_dim').value)
        if self.joint_dim < len(DEFAULT_JOINT_STATE):
            raise ValueError(f'joint_dim must be at least {len(DEFAULT_JOINT_STATE)}')
        self.check_arms = bool(self.get_parameter('enable_arm_collision_check').value)
        self.arm_margin = max(0.0, float(self.get_parameter('arm_collision_margin_m').value))
        self.stale_timeout = max(0.05, float(self.get_parameter('stale_timeout_s').value))
        publish_rate = float(self.get_parameter('publish_rate_hz').value)
        if publish_rate <= 0.0:
            raise ValueError('publish_rate_hz must be positive')
        if self.output_topic != '/arm_joint_target_sim':
            self.get_logger().warn(
                f'Publishing on {self.output_topic} (real robot): run '
                'arm_target_udp_sender with arms:=both and g1_arm_sdk_bridge.py '
                'with --arms right or both.')

        # Arm angles in G1 joint order (pitch, roll, yaw, elbow, wrist) per side.
        self._angles = {side: np.zeros(5) for side in ARM_SIDES}
        self._received_at = {side: None for side in ARM_SIDES}
        self._safe_angles = {side: np.zeros(5) for side in ARM_SIDES}
        self._blocked = False
        self._published = 0

        for side in ARM_SIDES:
            self.create_subscription(
                JointState, SIDE_ARM_TARGET_TOPICS[side],
                lambda msg, side=side: self._on_target(side, msg), 10)
        self._publisher = self.create_publisher(JointState, self.output_topic, 10)
        self._timer = self.create_timer(1.0 / publish_rate, self._publish)

        right_wrist_index = SIDE_JOINT_INDICES['right'][4]
        wrist_note = ('right wrist published' if right_wrist_index < self.joint_dim
                      else 'right wrist not published (joint_dim 22)')
        self.get_logger().info(
            f'Merging {SIDE_ARM_TARGET_TOPICS["left"]} and {SIDE_ARM_TARGET_TOPICS["right"]} '
            f'into {self.output_topic} ({self.joint_dim} joints, {wrist_note}); '
            + (f'arm-arm check ENABLED with {self.arm_margin*1000:.0f} mm margin.'
               if self.check_arms else 'arm-arm check DISABLED.'))

    def _on_target(self, side, msg: JointState):
        names = list(msg.name)
        expected = SIDE_JOINT_NAMES[side]
        values = np.array(self._angles[side], dtype=float)
        if names:
            lookup = dict(zip(names, msg.position))
            unknown = [name for name in names if name not in expected]
            if unknown:
                self.get_logger().error(
                    f'{side} target contains joints of another arm: {unknown}; ignored.',
                    throttle_duration_sec=1.0)
                return
            for i, name in enumerate(expected):
                if name in lookup:
                    values[i] = float(lookup[name])
        elif len(msg.position) == 5:
            values = np.asarray(msg.position, dtype=float)
        else:
            self.get_logger().error(
                f'{side} target needs joint names or 5 positions; ignored.',
                throttle_duration_sec=1.0)
            return
        if not np.all(np.isfinite(values)):
            self.get_logger().error(f'{side} target is not finite; ignored.',
                                    throttle_duration_sec=1.0)
            return
        if self._received_at[side] is None:
            self.get_logger().info(f'First {side} arm target received.')
        self._angles[side] = values
        self._received_at[side] = time.monotonic()

    def _publish(self):
        if all(stamp is None for stamp in self._received_at.values()):
            return
        now = time.monotonic()
        stale = [side for side, stamp in self._received_at.items()
                 if stamp is not None and now - stamp > self.stale_timeout]
        if stale:
            self.get_logger().warn(
                f'No new target from the {" and ".join(stale)} arm for more than '
                f'{self.stale_timeout:.2f} s; holding its last value.',
                throttle_duration_sec=2.0)

        if self.check_arms:
            check = arm_arm_clearance(self._angles['left'], self._angles['right'])
            if check.clearance_m >= self.arm_margin:
                if self._blocked:
                    self.get_logger().info(
                        f'Arm-arm collision guard released (clearance '
                        f'{check.clearance_m*1000:.0f} mm).')
                self._blocked = False
                self._safe_angles = {side: self._angles[side].copy() for side in ARM_SIDES}
            else:
                # Keep moving the arm whose new target stays clear of the other
                # arm's last safe target; hold only the arm that causes contact.
                moved = []
                for side, other in (('left', 'right'), ('right', 'left')):
                    trial = {side: self._angles[side], other: self._safe_angles[other]}
                    if arm_arm_clearance(trial['left'], trial['right']).clearance_m >= self.arm_margin:
                        self._safe_angles[side] = self._angles[side].copy()
                        moved.append(side)
                        break
                if not self._blocked:
                    held = [side for side in ARM_SIDES if side not in moved]
                    self.get_logger().warn(
                        f'Arm-arm collision guard: {check.limiting_link} clearance '
                        f'{check.clearance_m*1000:.0f} mm < {self.arm_margin*1000:.0f} mm; '
                        f'holding the {" and ".join(held)} arm at its last safe target.')
                self._blocked = True
        else:
            self._safe_angles = {side: self._angles[side].copy() for side in ARM_SIDES}

        joints = list(DEFAULT_JOINT_STATE) + [0.0] * (self.joint_dim - len(DEFAULT_JOINT_STATE))
        for side in ARM_SIDES:
            for value, index in zip(self._safe_angles[side], SIDE_JOINT_INDICES[side]):
                if index < self.joint_dim:
                    joints[index] = float(value)
        output = JointState()
        output.header.stamp = self.get_clock().now().to_msg()
        output.position = joints
        self._publisher.publish(output)
        self._published += 1
        if self._published % 50 == 1:
            left, right = (np.degrees(self._safe_angles[s]) for s in ARM_SIDES)
            self.get_logger().info(
                'L ' + ' '.join(f'{v:+.0f}' for v in left) +
                ' | R ' + ' '.join(f'{v:+.0f}' for v in right) + ' deg'
                + (' (arm-arm guard holding)' if self._blocked else ''),
                throttle_duration_sec=1.0)


def main(args=None):
    rclpy.init(args=args)
    node = None
    try:
        node = DualArmTargetMerger()
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        if node is not None:
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
