"""Render the seven Chapter 4 reference poses with the SMPL-X neutral body in MuJoCo.

Step 1 (venv with torch + smplx): smplx_reference_poses.py writes one OBJ per pose (frame B:
x forward, y left, z up) and a mask of the left-arm faces.
Step 2 (this script, Python with mujoco): renders each pose on a white background.
Forward poses are viewed from the left side, SIDEWAYS from the front.
Usage: MUJOCO_GL=glfw python3 render_ch4_reference_poses.py <obj dir> [--plain]
  --plain  draw the left arm in the body colour instead of blue
"""
import os, sys
import numpy as np
import mujoco
from PIL import Image

SRC = sys.argv[1]
PLAIN = "--plain" in sys.argv
OUT = os.path.join(os.path.dirname(__file__), "..", "docs", "figures")
POSES = {"down": "side", "forward_30": "side", "forward_60": "side", "forward": "side",
         "sideways": "front", "straight_down": "side", "straight_forward": "side"}
VIEWS = {"side": (270, -5), "front": (180, -5)}
CROP = {"side": (130, 0, 880, 860), "front": (110, 0, 1000, 860)}
ARM = "0.82 0.80 0.78 1" if PLAIN else "0.30 0.52 0.80 1"
left_faces = np.load(os.path.join(SRC, "leftarm_faces.npy"))


def split(name):
    lines = open(os.path.join(SRC, name + ".obj")).read().splitlines()
    v = [l for l in lines if l.startswith("v ")]
    f = [l for l in lines if l.startswith("f ")]
    parts = {}
    for tag, sel in (("body", ~left_faces), ("arm", left_faces)):
        p = os.path.join(SRC, f"{name}_{tag}.obj")
        with open(p, "w") as fh:
            fh.write("\n".join(v) + "\n" + "\n".join(np.array(f)[sel]) + "\n")
        parts[tag] = p
    return parts


cam = mujoco.MjvCamera()
cam.type = mujoco.mjtCamera.mjCAMERA_FREE
for name, view in POSES.items():
    parts = split(name)
    xml = f"""
<mujoco>
  <compiler inertiafromgeom="false"/>
  <visual><global offwidth="1400" offheight="1400"/>
    <headlight ambient="0.35 0.35 0.35" diffuse="0.5 0.5 0.5" specular="0.05 0.05 0.05"/></visual>
  <asset>
    <texture type="skybox" builtin="flat" rgb1="1 1 1" rgb2="1 1 1" width="32" height="32"/>
    <mesh name="body" file="{parts['body']}" inertia="shell"/>
    <mesh name="arm" file="{parts['arm']}" inertia="shell"/>
    <material name="skin" rgba="0.82 0.80 0.78 1" specular="0.2" shininess="0.3"/>
    <material name="arm" rgba="{ARM}" specular="0.2" shininess="0.3"/>
  </asset>
  <worldbody>
    <light pos="1.5 1.5 3" dir="-0.4 -0.4 -1" diffuse="0.45 0.45 0.45" castshadow="false"/>
    <light pos="-1.5 -1 3" dir="0.4 0.3 -1" diffuse="0.25 0.25 0.25" castshadow="false"/>
    <geom type="mesh" mesh="body" material="skin" contype="0" conaffinity="0"/>
    <geom type="mesh" mesh="arm" material="arm" contype="0" conaffinity="0"/>
  </worldbody>
</mujoco>"""
    m = mujoco.MjModel.from_xml_string(xml)
    d = mujoco.MjData(m)
    mujoco.mj_forward(m, d)
    r = mujoco.Renderer(m, 1000, 1000)
    az, el = VIEWS[view]
    cam.azimuth, cam.elevation = az, el
    cam.distance = 2.4 if view == "front" else 2.2
    cam.lookat[:] = (0.12 if view == "side" else 0.0, 0.14 if view == "front" else 0.0, 1.25)
    r.update_scene(d, cam)
    img = r.render().copy()
    r.close()
    Image.fromarray(img).crop(CROP[view]).save(os.path.join(OUT, f"ch4_pose_{name}.jpg"), quality=92)
    print("wrote", name)
