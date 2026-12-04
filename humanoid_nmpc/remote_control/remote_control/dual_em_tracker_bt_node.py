#!/usr/bin/env python3

"""Publish a synchronized upper-arm/forearm WEMT pair from the Bluetooth (WEMT-BT) receiver.

Bluetooth counterpart of dual_em_tracker_node.py (TCP). Topics, message format and
all pair checks are the same, so calibration and retargeting run unchanged:

    /em/upper_arm_pose, /em/forearm_pose  (geometry_msgs/PoseStamped,
    frame_id 'em_transmitter', position in metres, unit quaternion)

One USB receiver (nRF52 dongle, e.g. /dev/ttyACM0) forwards packets from several
modules; the upper arm and forearm are selected by module id. Verified on
2026-12-02: module 2 (case label RX2) on the forearm, module 4 on the upper arm.

Right arm (optional, same receiver): set right_upper_arm_module_id and
right_forearm_module_id. Its pair is checked and published independently on

    /em/right/upper_arm_pose, /em/right/forearm_pose

Setting upper_arm_module_id:=-1 disables the left arm (right arm only).
The serial port can be opened by one process only, so both arms must be read
by this one node.
"""

from datetime import datetime, timezone
import math

import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from geometry_msgs.msg import PoseStamped
from wemt_bt_api import DeviceConfig, WemtBtAPI
from wemt_bt_api.discovery import find_receiver_ports, list_serial_ports

from remote_control.arm_side import SIDE_POSE_TOPICS


class _ArmPair:
    """State of one upper-arm/forearm module pair."""

    def __init__(self, side, upper_module, forearm_module, upper_publisher, forearm_publisher):
        self.side = side
        self.upper_module = upper_module
        self.forearm_module = forearm_module
        self.upper_publisher = upper_publisher
        self.forearm_publisher = forearm_publisher
        self.last_raw_stamps = None
        self.published_pairs = 0
        self.invalid_quaternion_active = False


class DualEmTrackerBtNode(Node):
    """Read two WEMT modules through one Bluetooth receiver and give paired poses one ROS timestamp."""

    def __init__(self):
        super().__init__('dual_em_tracker_bt_node')

        self.declare_parameter('port', '')              # '' = find the nRF52 receiver automatically
        self.declare_parameter('baudrate', 115200)
        self.declare_parameter('upper_arm_module_id', 4)
        self.declare_parameter('forearm_module_id', 2)
        # Right arm: -1 = not used.
        self.declare_parameter('right_upper_arm_module_id', -1)
        self.declare_parameter('right_forearm_module_id', -1)
        # The receiver only connects to the modules after 'set name <name>' (verified
        # 2026-12-04: no data without it after re-plugging). '' skips the command.
        self.declare_parameter('module_name', '0026')
        self.declare_parameter('send_start', True)      # send 'mag start' / 'mag stop'
        # Polling rate. A pair is published only when both modules sent a new packet, so the
        # output rate is limited by the Bluetooth packet rate (about 31 packets/s per module).
        self.declare_parameter('publish_rate_hz', 100.0)
        self.declare_parameter('max_pose_age_ms', 100.0)
        # Each module sends one packet (3 frames) about every 32 ms and the two modules are
        # interleaved, so the latest packets of the pair can differ by up to one packet period.
        self.declare_parameter('max_pair_skew_ms', 50.0)
        self.declare_parameter('min_quaternion_norm', 0.95)
        self.declare_parameter('max_quaternion_norm', 1.05)

        port = str(self.get_parameter('port').value).strip()
        baudrate = int(self.get_parameter('baudrate').value)
        module_ids = {
            'left': (int(self.get_parameter('upper_arm_module_id').value),
                     int(self.get_parameter('forearm_module_id').value)),
            'right': (int(self.get_parameter('right_upper_arm_module_id').value),
                      int(self.get_parameter('right_forearm_module_id').value)),
        }
        module_name = str(self.get_parameter('module_name').value).strip() or None
        send_start = bool(self.get_parameter('send_start').value)
        publish_rate = float(self.get_parameter('publish_rate_hz').value)
        self.max_pose_age_s = float(self.get_parameter('max_pose_age_ms').value) / 1000.0
        self.max_pair_skew_s = float(self.get_parameter('max_pair_skew_ms').value) / 1000.0
        self.min_quaternion_norm = float(self.get_parameter('min_quaternion_norm').value)
        self.max_quaternion_norm = float(self.get_parameter('max_quaternion_norm').value)

        enabled = {}
        for side, (upper_id, forearm_id) in module_ids.items():
            if upper_id < 0 and forearm_id < 0:
                continue
            if upper_id < 0 or forearm_id < 0:
                raise ValueError(f'{side} arm: set both module ids or neither')
            enabled[side] = (upper_id, forearm_id)
        if not enabled:
            raise ValueError('No arm enabled: set the module ids of at least one arm')
        used_ids = [module for pair in enabled.values() for module in pair]
        if len(set(used_ids)) != len(used_ids):
            raise ValueError(f'Every module id must be different, got {used_ids}')
        if publish_rate <= 0.0:
            raise ValueError('publish_rate_hz must be positive')
        if not (0.0 < self.min_quaternion_norm < self.max_quaternion_norm):
            raise ValueError('quaternion norm limits must satisfy 0 < min < max')

        if not port:
            ports = find_receiver_ports()
            if not ports:
                raise RuntimeError(
                    'No WEMT-BT receiver (nRF52 USB CDC) found. Serial ports seen: '
                    f'{list_serial_ports()}. Plug in the receiver or set the port parameter.')
            port = ports[0]

        self.arms = []
        for side, (upper_id, forearm_id) in enabled.items():
            upper_topic, forearm_topic = SIDE_POSE_TOPICS[side]
            self.arms.append(_ArmPair(
                side, upper_id, forearm_id,
                self.create_publisher(PoseStamped, upper_topic, 10),
                self.create_publisher(PoseStamped, forearm_topic, 10)))

        self.get_logger().info(
            f'Opening WEMT-BT receiver {port}: ' + '; '.join(
                f'{arm.side} upper_arm=module {arm.upper_module}, '
                f'forearm=module {arm.forearm_module}' for arm in self.arms))
        # smoothing_window=1: position and orientation come from the same (latest)
        # frame, as in the TCP node; filtering is done after pairing.
        self.api = WemtBtAPI(
            devices=[DeviceConfig(id='receiver', port=port, baudrate=baudrate)],
            smoothing_window=1,
            send_start=send_start,
            module_name=module_name,
        )
        self.api.start_tracking()

        self._timer = self.create_timer(1.0 / publish_rate, self._read_and_publish)
        self.get_logger().info(
            'Waiting for the modules; output topics: ' + ', '.join(
                ' and '.join(SIDE_POSE_TOPICS[arm.side]) for arm in self.arms) + '.')

    def _receiver_error(self):
        errors = [t.error for t in self.api.trackers.trackers() if t.error]
        return errors[0] if errors else None

    def _read_and_publish(self):
        for arm in self.arms:
            self._read_and_publish_arm(arm)

    def _read_and_publish_arm(self, arm):
        # Log prefix only when the right arm is involved, so single-left-arm
        # output stays as before.
        tag = '' if [a.side for a in self.arms] == ['left'] else f'[{arm.side}] '
        poses = {}
        missing = []
        for label, module in (('upper arm', arm.upper_module), ('forearm', arm.forearm_module)):
            try:
                poses[label] = self.api.pose(module)
            except KeyError:
                missing.append(f'{label} (module {module})')
        if missing:
            error = self._receiver_error()
            seen = self.api.module_ids()
            self.get_logger().warn(
                tag + 'Waiting for module data: ' + ', '.join(missing) +
                f'; modules seen: {seen}' + (f'; receiver error: {error}' if error else ''),
                throttle_duration_sec=1.0)
            return
        upper, forearm = poses['upper arm'], poses['forearm']

        unavailable = []
        for label, pose in (('upper arm', upper), ('forearm', forearm)):
            if not pose.connected or pose.timestamp is None or pose.updated_at is None:
                unavailable.append(label)
            elif pose.error:
                self.get_logger().warn(
                    f'{tag}{label} module error: {pose.error}', throttle_duration_sec=1.0)
                return
        if unavailable:
            self.get_logger().warn(
                tag + 'Waiting for module data: ' + ', '.join(unavailable),
                throttle_duration_sec=1.0)
            return

        quaternion_norms = {}
        invalid_quaternions = []
        for label, pose in (('upper arm', upper), ('forearm', forearm)):
            try:
                values = [float(value) for value in pose.quaternion_wxyz]
                norm = math.sqrt(sum(value * value for value in values))
            except (TypeError, ValueError, OverflowError):
                norm = float('nan')
            quaternion_norms[label] = norm
            if (not math.isfinite(norm) or norm < self.min_quaternion_norm or
                    norm > self.max_quaternion_norm):
                invalid_quaternions.append(label)
        if invalid_quaternions:
            arm.invalid_quaternion_active = True
            norms_text = ', '.join(
                f'{label}={quaternion_norms[label]:.3f}' for label in ('upper arm', 'forearm'))
            self.get_logger().error(
                tag + 'Invalid raw WEMT quaternion norm: ' + norms_text +
                f'; expected [{self.min_quaternion_norm:.2f}, {self.max_quaternion_norm:.2f}]. '
                'Pair dropped. Power-cycle the affected module if this persists.',
                throttle_duration_sec=1.0)
            return
        if arm.invalid_quaternion_active:
            self.get_logger().info(tag + 'Raw WEMT quaternion norms recovered; publishing resumed.')
            arm.invalid_quaternion_active = False

        now_utc = datetime.now(timezone.utc)
        upper_age = (now_utc - upper.updated_at).total_seconds()
        forearm_age = (now_utc - forearm.updated_at).total_seconds()
        if max(upper_age, forearm_age) > self.max_pose_age_s:
            self.get_logger().warn(
                f'{tag}Stale WEMT data: upper={upper_age*1000:.0f} ms, forearm={forearm_age*1000:.0f} ms',
                throttle_duration_sec=1.0)
            return

        skew_s = abs((upper.updated_at - forearm.updated_at).total_seconds())
        if skew_s > self.max_pair_skew_s:
            self.get_logger().warn(
                f'{tag}Module pair skew {skew_s*1000:.1f} ms exceeds '
                f'{self.max_pair_skew_s*1000:.0f} ms; pair dropped.',
                throttle_duration_sec=1.0)
            return

        raw_stamps = (upper.timestamp, forearm.timestamp)
        if arm.last_raw_stamps is not None:
            # Wait until both modules have supplied a new hardware frame, so one old
            # pose is never paired repeatedly with newer poses.
            if raw_stamps[0] == arm.last_raw_stamps[0] or raw_stamps[1] == arm.last_raw_stamps[1]:
                return

        stamp = self.get_clock().now().to_msg()
        arm.upper_publisher.publish(self._pose_message(upper, stamp))
        arm.forearm_publisher.publish(self._pose_message(forearm, stamp))
        arm.last_raw_stamps = raw_stamps
        arm.published_pairs += 1

        if arm.published_pairs == 1:
            self.get_logger().info(
                f'{tag}First synchronized pair published (arrival skew {skew_s*1000:.1f} ms, '
                f'battery upper={upper.battery}, forearm={forearm.battery}).')

    @staticmethod
    def _pose_message(pose, stamp) -> PoseStamped:
        msg = PoseStamped()
        msg.header.stamp = stamp
        msg.header.frame_id = 'em_transmitter'
        msg.pose.position.x = float(pose.position_mm[0]) / 1000.0
        msg.pose.position.y = float(pose.position_mm[1]) / 1000.0
        msg.pose.position.z = float(pose.position_mm[2]) / 1000.0
        q = pose.quaternion_wxyz
        norm = math.sqrt(sum(float(v) ** 2 for v in q))
        msg.pose.orientation.w = float(q[0]) / norm
        msg.pose.orientation.x = float(q[1]) / norm
        msg.pose.orientation.y = float(q[2]) / norm
        msg.pose.orientation.z = float(q[3]) / norm
        return msg

    def destroy_node(self):
        self.get_logger().info('Stopping WEMT-BT receiver...')
        self.api.stop_tracking()
        super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = None
    try:
        node = DualEmTrackerBtNode()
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
