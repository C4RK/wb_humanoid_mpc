"""Left/right arm selection for the dual-receiver calibration and retargeting nodes.

The right arm reuses the complete left-arm pipeline through a mirror about the
sagittal (x-z) plane of the transmitter frame:

    p' = S p,   R' = S R S,   S = diag(1, -1, 1)

A right-arm motion mirrored this way is a left-arm motion, so the left-arm
calibration fits, joint-angle solver and torso collision filter apply
unchanged. The calibration absorbs any rotation between the transmitter frame
and the body, so the mirror plane only has to be a fixed reflection, not the
true body plane.

The G1 arm kinematics are mirror symmetric (g1_23dof.urdf: all right-arm joint
origins are the left ones with y negated). Left-equivalent angles therefore map
to the right arm as

    (pitch, roll, yaw, elbow, wrist) -> (pitch, -roll, -yaw, elbow, -wrist).

Verified with MuJoCo forward kinematics of g1_23dof.xml on 2026-12-04: the
right hand pose equals the mirrored left hand pose to 1e-5 m (URDF rounding).
The torso collision box of g1_arm_collision is symmetric in y, so the left-arm
torso check on mirrored angles is the right-arm torso check.
"""

import numpy as np


ARM_SIDES = ('left', 'right')

MIRROR = np.diag([1.0, -1.0, 1.0])

# Sign that maps left-equivalent (pitch, roll, yaw, elbow, wrist) to this side.
SIDE_JOINT_SIGNS = {
    'left': np.array([1.0, 1.0, 1.0, 1.0, 1.0]),
    'right': np.array([1.0, -1.0, -1.0, 1.0, -1.0]),
}

SIDE_JOINT_NAMES = {
    side: [
        f'{side}_shoulder_pitch_joint',
        f'{side}_shoulder_roll_joint',
        f'{side}_shoulder_yaw_joint',
        f'{side}_elbow_joint',
        f'{side}_wrist_roll_joint',
    ]
    for side in ARM_SIDES
}

# Positions in the 23-element MPC joint vector (g1_centroidal_mpc task.info).
# right_wrist_roll_joint was removed from fixedJointNames on 2026-12-04. With an
# older 22-element model the right wrist (index 22) is skipped.
SIDE_JOINT_INDICES = {
    'left': [13, 14, 15, 16, 17],
    'right': [18, 19, 20, 21, 22],
}

# Topics written by dual_em_tracker_bt_node. The left topics are the original
# single-arm topics, so existing commands keep working.
SIDE_POSE_TOPICS = {
    'left': ('/em/upper_arm_pose', '/em/forearm_pose'),
    'right': ('/em/right/upper_arm_pose', '/em/right/forearm_pose'),
}

# Per-arm target topic (sensor_msgs/JointState with joint names) used when
# both arms run together; dual_arm_target_merger combines them.
SIDE_ARM_TARGET_TOPICS = {
    'left': '/arm_target/left',
    'right': '/arm_target/right',
}


def check_side(side: str) -> str:
    side = str(side).strip().lower()
    if side not in ARM_SIDES:
        raise ValueError(f"arm_side must be 'left' or 'right', got {side!r}")
    return side


def mirror_position(position: np.ndarray) -> np.ndarray:
    return MIRROR @ np.asarray(position, dtype=float)


def mirror_rotation(rotation: np.ndarray) -> np.ndarray:
    return MIRROR @ np.asarray(rotation, dtype=float) @ MIRROR


def to_side_angles(left_equivalent: np.ndarray, side: str) -> np.ndarray:
    """Map left-equivalent joint angles to the joints of the given side."""
    return SIDE_JOINT_SIGNS[side] * np.asarray(left_equivalent, dtype=float)


def to_left_equivalent(side_angles: np.ndarray, side: str) -> np.ndarray:
    """Inverse of to_side_angles (the sign map is its own inverse)."""
    return SIDE_JOINT_SIGNS[side] * np.asarray(side_angles, dtype=float)


def write_arm_into_joint_vector(joint_vector, side_angles, side: str) -> int:
    """Write the arm angles into the MPC joint vector; return the joints written.

    Joints whose index lies outside the vector (the right wrist in an older
    22-element model) are skipped.
    """
    written = 0
    for value, index in zip(side_angles, SIDE_JOINT_INDICES[side]):
        if index < len(joint_vector):
            joint_vector[index] = float(value)
            written += 1
    return written
