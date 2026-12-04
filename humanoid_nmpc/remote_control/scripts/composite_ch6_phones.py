"""Composite the two phone-stand photos into one image (Chapter 6 setup figure).

Only one phone stand was available, so the stand was photographed at each position
separately. Photo B is aligned to photo A with a similarity transform fitted on
distinctive wall features (sign, socket box, pipe, door frame), the second stand is
segmented (differs from A and is dark or orange), colour-matched and pasted into A.
"""
import os
import cv2
import numpy as np

FIG = os.path.join(os.path.dirname(__file__), "..", "docs", "figures")
A_PATH = os.path.join(FIG, "photo_5219997999549850954_y.jpg")  # base: stand at left, blue phone
B_PATH = os.path.join(FIG, "photo_5219997999549850953_y.jpg")  # stand in the middle, orange phone
# Stand regions (x0, y0, x1, y1) excluded from feature matching.
STAND_A = (40, 190, 340, 950)
STAND_B = (650, 260, 840, 830)
OUT = os.path.join(FIG, "ch6_two_phone_setup.jpg")

A8 = cv2.imread(A_PATH)
B = cv2.imread(B_PATH)
A = A8.astype(np.float32)
h, w = A.shape[:2]


def feature_mask(img, stand_box):
    m = np.zeros(img.shape[:2], np.uint8)
    m[0:600, 700:1280] = 255
    x0, y0, x1, y1 = stand_box
    m[y0:y1, x0:x1] = 0
    return m


sift = cv2.SIFT_create(5000, contrastThreshold=0.01)
kA, dA = sift.detectAndCompute(cv2.cvtColor(A8, cv2.COLOR_BGR2GRAY), feature_mask(A8, STAND_A))
kB, dB = sift.detectAndCompute(cv2.cvtColor(B, cv2.COLOR_BGR2GRAY), feature_mask(B, STAND_B))
pairs = cv2.BFMatcher().knnMatch(dB, dA, k=2)
good = [a for a, b in pairs if a.distance < 0.75 * b.distance]
src = np.float32([kB[g.queryIdx].pt for g in good])
dst = np.float32([kA[g.trainIdx].pt for g in good])
M, inl = cv2.estimateAffinePartial2D(src, dst, method=cv2.RANSAC, ransacReprojThreshold=2.5)
print("matches", len(good), "inliers", int(inl.sum()), "scale", np.hypot(M[0, 0], M[1, 0]),
      "rot deg", np.degrees(np.arctan2(M[1, 0], M[0, 0])), "shift", M[:, 2])

Bw = cv2.warpAffine(B, M, (w, h), flags=cv2.INTER_CUBIC).astype(np.float32)
valid = cv2.warpAffine(np.full(B.shape[:2], 255, np.uint8), M, (w, h)) > 0

# colour match on wall and table away from both stands
corners = np.float32([[STAND_B[0], STAND_B[1]], [STAND_B[2], STAND_B[3]]])
(bx0, by0), (bx1, by1) = cv2.transform(corners[None], M)[0].astype(int)
ref = valid.copy()
ref[STAND_A[1]:STAND_A[3], STAND_A[0]:STAND_A[2]] = False
ref[by0:by1, bx0:bx1] = False
Bc = np.clip(Bw * (A[ref].mean(0) / Bw[ref].mean(0)), 0, 255)

# segment the second stand and phone
box = np.zeros((h, w), bool)
box[by0:by1, bx0:bx1] = True
diff = np.abs(Bc - A).max(2)
hsv = cv2.cvtColor(Bc.astype(np.uint8), cv2.COLOR_BGR2HSV)
dark = hsv[:, :, 2] < 120
orange = (hsv[:, :, 1] > 110) & (hsv[:, :, 0] < 25)
cand = (box & valid & (diff > 35) & (dark | orange)).astype(np.uint8) * 255
cand = cv2.morphologyEx(cand, cv2.MORPH_CLOSE, np.ones((7, 7), np.uint8))
n, lab, st, _ = cv2.connectedComponentsWithStats(cand)
# keep the largest component (stand + phone) and only pieces right next to it,
# so text on the wall sign is never taken from photo B
main = 1 + int(np.argmax(st[1:, cv2.CC_STAT_AREA]))
near = cv2.dilate((lab == main).astype(np.uint8), np.ones((25, 25), np.uint8)) > 0
keep = np.zeros_like(cand)
for i in range(1, n):
    if st[i, cv2.CC_STAT_AREA] > 800 and (i == main or near[lab == i].any()):
        keep[lab == i] = 255
keep = cv2.dilate(keep, np.ones((3, 3), np.uint8))
# Phone and clamp (top): fill holes so the phone body is solid. The pole and
# tripod are kept as segmented, so the table between the legs stays from photo A.
TOP = by0 + int(0.25 * (by1 - by0))
top = keep.copy(); top[TOP:] = 0
cnts, _ = cv2.findContours(top, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_NONE)
fill = np.zeros_like(keep)
cv2.drawContours(fill, cnts, -1, 255, -1)
fill[TOP:] = keep[TOP:]
fill = cv2.morphologyEx(fill, cv2.MORPH_CLOSE, np.ones((3, 3), np.uint8))

alpha = cv2.GaussianBlur(fill, (0, 0), 1.5).astype(np.float32)[..., None] / 255
comp = A * (1 - alpha) + Bc * alpha
cv2.imwrite(OUT, comp.astype(np.uint8), [cv2.IMWRITE_JPEG_QUALITY, 95])
print("wrote", OUT)
