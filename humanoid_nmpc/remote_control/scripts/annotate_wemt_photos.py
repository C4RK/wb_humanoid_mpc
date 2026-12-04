"""Annotate WEMT transmitter/receiver photos with key dimensions and part labels.

Pixel coordinates were picked by hand on the original photos in docs/figures.
Outputs *_annotated.png next to the originals.
"""
import os
import numpy as np
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from PIL import Image

FIG = os.path.join(os.path.dirname(__file__), "..", "docs", "figures")
DIM_C = "#c0392b"
LAB_C = "#1f4e79"
FS = 32


def setup(name):
    im = Image.open(os.path.join(FIG, name + ".jpg")).convert("RGB")
    w, h = im.size
    fig = plt.figure(figsize=(w / 100, h / 100), dpi=100)
    ax = fig.add_axes([0, 0, 1, 1])
    ax.imshow(im)
    ax.set_xlim(0, w)
    ax.set_ylim(h, 0)
    ax.axis("off")
    return fig, ax


def dim(ax, p, q, off, text, toff=28, tpos=None):
    p, q, off = map(np.asarray, (p, q, off))
    n = off / np.linalg.norm(off)
    a, b = p + off, q + off
    for s, e in ((p + 6 * n, a + 8 * n), (q + 6 * n, b + 8 * n)):
        ax.plot([s[0], e[0]], [s[1], e[1]], color=DIM_C, lw=2.5)
    ax.annotate("", xy=b, xytext=a,
                arrowprops=dict(arrowstyle="<|-|>", color=DIM_C, lw=3.5,
                                mutation_scale=30, shrinkA=0, shrinkB=0))
    m = (a + b) / 2 + toff * n if tpos is None else np.asarray(tpos)
    ax.text(m[0], m[1], text, color=DIM_C, fontsize=FS, fontweight="bold",
            ha="center", va="center",
            bbox=dict(boxstyle="round,pad=0.25", fc="white", ec=DIM_C, lw=2.0, alpha=0.9))


def label(ax, target, pos, text):
    ax.annotate(text, xy=target, xytext=pos, color=LAB_C, fontsize=FS,
                ha="center", va="center",
                bbox=dict(boxstyle="round,pad=0.3", fc="white", ec=LAB_C, lw=2.0, alpha=0.92),
                arrowprops=dict(arrowstyle="-|>", color=LAB_C, lw=3.0, mutation_scale=28,
                                shrinkA=2, shrinkB=3))


def label_multi(ax, targets, pos, text, starts=None):
    """One label, several arrows. starts: arrow start points for targets[1:]."""
    label(ax, targets[0], pos, text)
    for i, t in enumerate(targets[1:]):
        st = pos if starts is None else starts[i]
        ax.annotate("", xy=t, xytext=st,
                    arrowprops=dict(arrowstyle="-|>", color=LAB_C, lw=3.0, mutation_scale=28,
                                    shrinkA=0 if starts else 22, shrinkB=3))


def note(ax, xy, text):
    ax.text(xy[0], xy[1], text, color=LAB_C, fontsize=FS, ha="right", va="bottom",
            bbox=dict(boxstyle="round,pad=0.35", fc="white", ec=LAB_C, lw=2.0, alpha=0.92))


def title(ax, text, xy=(25, 50)):
    ax.text(xy[0], xy[1], text, color="white", fontsize=40, fontweight="bold",
            ha="left", va="center",
            bbox=dict(boxstyle="round,pad=0.35", fc=LAB_C, ec="none"))


def save(fig, name):
    fig.savefig(os.path.join(FIG, "ch3_" + name + "_annotated.png"), dpi=100)
    plt.close(fig)


# Receiver, assembled
fig, ax = setup("Receiver_completed")
title(ax, "Receiver")
dim(ax, (195, 372), (940, 240), (-8, -45), "70 mm")
dim(ax, (195, 372), (300, 552), (-48, 27), "23 mm", toff=34)
dim(ax, (1122, 350), (1086, 456), (48, 16), "13 mm", tpos=(1170, 530))
label(ax, (527, 465), (900, 110), "Switch")
label(ax, (252, 600), (235, 800), "Charging port")
save(fig, "Receiver_completed")

# Transmitter, assembled
fig, ax = setup("Transmitter_completed")
title(ax, "Transmitter")
P0, P1, P3, P4, P5 = (350, 762), (296, 580), (1007, 598), (1089, 334), (234, 362)
S = (790, 652)
dim(ax, P0, P3, (25, 120), "76 mm", toff=78)
dim(ax, P0, S, (8, 38), "45 mm", toff=40)
dim(ax, S, P3, (8, 38), "31 mm", toff=40)
dim(ax, (758, 489), (700, 675), (-29, -9), "22 mm", toff=48)
dim(ax, P4, P3, (55, 15), "32 mm", toff=42)
dim(ax, P5, (330, 655), (-60, 18), "39 mm", toff=40)
label(ax, (486, 694), (170, 905), "Switch")
label(ax, (420, 470), (430, 150), "Low section")
label(ax, (880, 260), (1000, 120), "High section")
save(fig, "Transmitter_completed")

# Receiver, opened
fig, ax = setup("Receiver_dissambled")
title(ax, "Receiver")
label(ax, (600, 300), (620, 110), "Housing lid")
label(ax, (760, 560), (980, 380), "Battery")
label(ax, (400, 560), (190, 380), "PCB")
label(ax, (482, 620), (560, 830), "Switch")
label(ax, (282, 600), (170, 800), "Charging port")
save(fig, "Receiver_dissambled")

# Transmitter, opened
fig, ax = setup("Transmitter_dissambled")
title(ax, "Transmitter")
label(ax, (1065, 480), (1060, 800), "Transmitter coils")
label(ax, (720, 480), (820, 880), "PCB")
label(ax, (545, 590), (260, 860), "Battery")
label(ax, (640, 240), (520, 110), "Housing lid")
label(ax, (668, 748), (560, 915), "Switch")
label(ax, (160, 630), (250, 330), "Nylon screws and nuts")
save(fig, "Transmitter_dissambled")
# Receivers in their mounts (top: upper arm, bottom: forearm)
# Printed at half text width, same as the device photos.
FS = 40
fig, ax = setup("Receiver")
title(ax, "Receiver")
label(ax, (640, 150), (1070, 230), "Upper arm")
label(ax, (800, 470), (1080, 880), "Forearm")
label_multi(ax, [(500, 378), (730, 820)], (200, 620), "Strap slot", starts=[(200, 668)])
label(ax, (330, 220), (150, 330), "Mount")
save(fig, "Receiver")

# Transmitter in its mount
fig, ax = setup("Transmitter")
title(ax, "Transmitter")
label(ax, (330, 560), (130, 640), "Mount")
label_multi(ax, [(620, 745), (1000, 615)], (1000, 860), "Strap slot")
save(fig, "Transmitter")
# Operator wearing the system (operator's left arm is on the image right)
FS = 36
fig, ax = setup("ch3_wearing")
label(ax, (400, 270), (200, 60), "Transmitter")
label(ax, (1040, 270), (990, 60), "Upper-arm receiver")
label(ax, (790, 790), (1030, 905), "Forearm receiver")
label_multi(ax, [(560, 320), (930, 380)], (150, 470), "Strap", starts=[(235, 470)])
fig.savefig(os.path.join(FIG, "ch3_wearing_annotated.png"), dpi=100)
plt.close(fig)

# Unitree G1 (robot's left arm is on the image right)
FS = 46
fig, ax = setup("ch3_g1_robot")
label(ax, (628, 520), (800, 300), "Left arm")
label(ax, (380, 20), (190, 230), "Gantry")
label(ax, (150, 840), (165, 1010), "Ethernet\ncable")
fig.savefig(os.path.join(FIG, "ch3_g1_robot_annotated.png"), dpi=100)
plt.close(fig)
# Chapter 6: operator with ArUco markers (IDs checked with DICT_4X4_50 detection)
FS = 32
fig, ax = setup("ch6_visual_operator_raw")
label(ax, (465, 190), (230, 70), "Transmitter")
label(ax, (1010, 300), (1110, 470), "ID 10\n(upper arm)")
label(ax, (930, 790), (1140, 880), "ID 20\n(forearm)")
fig.savefig(os.path.join(FIG, "ch6_visual_operator.jpg"), dpi=100, pil_kwargs={"quality": 93})
plt.close(fig)
# Chapter 6: G1 tracking experiment (printed at 0.85 text width -> smaller labels)
FS = 22
fig, ax = setup("ch6_g1_experiment_raw")
label(ax, (812, 150), (560, 60), "Transmitter")
label(ax, (992, 95), (1110, 30), "Upper-arm\nreceiver")
label(ax, (1128, 200), (1130, 370), "Forearm\nreceiver")
label(ax, (500, 330), (530, 480), "G1 left arm")
label(ax, (275, 40), (110, 200), "Gantry")
fig.savefig(os.path.join(FIG, "ch6_g1_experiment.jpg"), dpi=100, pil_kwargs={"quality": 93})
plt.close(fig)
# Chapter 6: task-level demonstration (second EM pair: target on pole, receiver on G1 hand)
FS = 15
fig, ax = setup("ch6_task_demo_raw")
label(ax, (300, 228), (150, 140), "Target transmitter")
label(ax, (372, 268), (470, 420), "Hand receiver")
fig.savefig(os.path.join(FIG, "ch6_task_demo.jpg"), dpi=100, pil_kwargs={"quality": 93})
plt.close(fig)
print("done")
