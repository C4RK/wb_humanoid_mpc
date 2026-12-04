"""Pose the SMPL-X neutral body in the seven Chapter 4 reference poses and write OBJ meshes.

Frames: B (thesis) x forward, y left, z up; SMPL-X S: x left, y up, z forward.
The thesis left-arm chain is R = Ry(q_p) Rx(q_r) Rz(q_y) from the DOWN pose (upper arm down,
elbow hinge left-right), elbow zero = 90 deg flexion, q_e = 90 deg = straight.
SMPL-X rest pose is the T-pose; Rx(-90 deg) in B turns the T-pose left arm into the DOWN frame.
Usage: python smplx_reference_poses.py <SMPLX model dir> <out dir>
Writes <out>/<pose>.obj (vertices in B, metres) and <out>/leftarm_faces.npy (faces on the left arm).
"""
import os, sys
import numpy as np
import torch
import smplx
from smplx.joint_names import JOINT_NAMES
from scipy.spatial.transform import Rotation as Rot

MODEL_DIR, OUT = sys.argv[1], sys.argv[2]
os.makedirs(OUT, exist_ok=True)
POSES = {"down": (0, 0, 0, 0), "forward_30": (-30, 0, 0, 0), "forward_60": (-60, 0, 0, 0),
         "forward": (-90, 0, 0, 0), "sideways": (0, 90, 0, 90),
         "straight_down": (0, 0, 0, 90), "straight_forward": (-90, 0, 0, 90)}
M = np.array([[0, 1, 0], [0, 0, 1], [1, 0, 0]], float)   # S = M B

def to_S(R_B):
    return M @ R_B @ M.T

def rotvec(R):
    return Rot.from_matrix(R).as_rotvec()

GENDER = os.environ.get("SMPLX_GENDER", "male")
model = smplx.create(MODEL_DIR, model_type="smplx", gender=GENDER, use_pca=False,
                     flat_hand_mean=True, num_betas=10)
J = {n: i for i, n in enumerate(JOINT_NAMES)}
bi = lambda name: J[name] - 1   # body_pose excludes the pelvis
Rx = lambda a: Rot.from_euler("x", a, degrees=True).as_matrix()
Ry = lambda a: Rot.from_euler("y", a, degrees=True).as_matrix()
Rz = lambda a: Rot.from_euler("z", a, degrees=True).as_matrix()

# right arm hanging straight down, slightly away from the body
R_right = to_S(Rx(84))
faces = model.faces.astype(np.int64)
weights = model.lbs_weights.detach().numpy()
left_ids = [J[n] for n in ("left_shoulder", "left_elbow", "left_wrist")] + \
           [i for n, i in J.items() if i < 55 and n.startswith("left_") and any(k in n for k in ("index", "middle", "pinky", "ring", "thumb"))]
vert_left = weights[:, left_ids].sum(1) > 0.5
np.save(os.path.join(OUT, "leftarm_faces.npy"), vert_left[faces].all(1))

# Display only: with q_r = 0 a vertical arm cuts into the hip of the mesh. For the two hanging
# poses the upper arm is abducted by the smallest angle that keeps the arm clear of the body.
CLEAR = {"down", "straight_down"}
body_faces = ~vert_left[faces].any(1)

def arm_inside_body(v):
    """Count left-arm vertices that lie inside the body silhouette slab-wise (coarse test)."""
    arm = v[vert_left]; body = v[~vert_left]
    hip = body[(body[:, 2] > 0.85) & (body[:, 2] < 1.15)]
    a = arm[(arm[:, 2] > 0.85) & (arm[:, 2] < 1.15)]
    if len(a) == 0: return 0
    ymax = np.array([hip[np.abs(hip[:, 2] - z) < 0.01][:, 1].max() if np.any(np.abs(hip[:, 2] - z) < 0.01) else 0 for z in a[:, 2]])
    return int(np.sum(a[:, 1] - 0.005 < ymax))

def pose_verts(qp, qr, qy, qe):
    body = np.zeros((21, 3))
    body[bi("left_shoulder")] = rotvec(to_S(Ry(qp) @ Rx(qr) @ Rz(qy) @ Rx(-90)))
    body[bi("left_elbow")] = rotvec(Rot.from_euler("y", -(90 - qe), degrees=True).as_matrix())
    body[bi("right_shoulder")] = rotvec(R_right)
    out = model(body_pose=torch.tensor(body.reshape(1, -1), dtype=torch.float32), return_verts=True)
    v = out.vertices[0].detach().numpy() @ M
    v[:, 2] -= v[:, 2].min()
    return v

for name, (qp, qr, qy, qe) in POSES.items():
    if name in CLEAR:
        for extra in range(0, 21):
            if arm_inside_body(pose_verts(qp, qr + extra, qy, qe)) == 0:
                break
        print(name, "display abduction", extra, "deg")
        qr = qr + extra
    v = pose_verts(qp, qr, qy, qe)
    with open(os.path.join(OUT, f"{name}.obj"), "w") as f:
        f.writelines(f"v {a:.5f} {b:.5f} {c:.5f}\n" for a, b, c in v)
        f.writelines(f"f {a+1} {b+1} {c+1}\n" for a, b, c in faces)
    print("wrote", name)
