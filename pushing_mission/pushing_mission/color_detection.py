"""Colour cube detection and ground-plane projection (OpenCV + NumPy, no ROS).

The cubes are strongly saturated red/green/blue, while the target zones are
pale (low saturation), the floor and walls are grey. A saturation threshold
therefore separates cubes from everything else, and the hue picks the colour.
"""
import math

import cv2
import numpy as np

# OpenCV HSV: H in [0, 180), S and V in [0, 255]
HUE_RANGES = {
    'red': [(0, 10), (170, 180)],
    'green': [(40, 85)],
    'blue': [(100, 135)],
}
MIN_SATURATION = 130   # cubes ~240, pale target zones ~80-100
MIN_VALUE = 40
MIN_AREA = 60          # pixels; a cube 4 m away is still ~150 px


def color_mask(hsv, color, min_s=MIN_SATURATION, min_v=MIN_VALUE):
    mask = np.zeros(hsv.shape[:2], np.uint8)
    for lo, hi in HUE_RANGES[color]:
        mask |= cv2.inRange(hsv, (lo, min_s, min_v), (hi, 255, 255))
    kernel = np.ones((3, 3), np.uint8)
    return cv2.morphologyEx(mask, cv2.MORPH_OPEN, kernel)


def detect_cubes(bgr, min_area=MIN_AREA):
    """Find the largest blob of each cube colour.

    Returns {color: blob} with blob = dict(u, v_bottom, bottom_pixels, area,
    bbox, touches_border). bottom_pixels holds (u, v) of the lowest blob
    pixel of each column, i.e. where the visible cube faces meet the floor.
    """
    hsv = cv2.cvtColor(bgr, cv2.COLOR_BGR2HSV)
    h, w = hsv.shape[:2]
    found = {}
    for color in HUE_RANGES:
        mask = color_mask(hsv, color)
        n, labels, stats, cent = cv2.connectedComponentsWithStats(mask, connectivity=8)
        best = None
        for i in range(1, n):
            area = int(stats[i, cv2.CC_STAT_AREA])
            if area < min_area or (best is not None and area <= best['area']):
                continue
            x, y = int(stats[i, cv2.CC_STAT_LEFT]), int(stats[i, cv2.CC_STAT_TOP])
            bw, bh = int(stats[i, cv2.CC_STAT_WIDTH]), int(stats[i, cv2.CC_STAT_HEIGHT])
            bottom = y + bh - 1
            # Lowest blob pixel of every column = silhouette's lower boundary,
            # which is where the visible faces meet the floor.
            sub = labels[y:y + bh, x:x + bw] == i
            has = sub.any(axis=0)
            low = bh - 1 - np.argmax(sub[::-1], axis=0)
            cols = np.nonzero(has)[0]
            bottom_pixels = np.stack([cols + x + 0.5, low[cols] + y + 1.0], axis=1)
            best = dict(
                u=float(cent[i][0]), v_bottom=float(bottom),
                bottom_pixels=bottom_pixels,
                area=area, bbox=(x, y, bw, bh),
                touches_border=(x <= 1 or y <= 1 or x + bw >= w - 1 or bottom >= h - 2),
            )
        if best is not None:
            found[color] = best
    return found


def quaternion_to_matrix(qx, qy, qz, qw):
    n = math.sqrt(qx * qx + qy * qy + qz * qz + qw * qw)
    qx, qy, qz, qw = qx / n, qy / n, qz / n, qw / n
    return np.array([
        [1 - 2 * (qy * qy + qz * qz), 2 * (qx * qy - qz * qw), 2 * (qx * qz + qy * qw)],
        [2 * (qx * qy + qz * qw), 1 - 2 * (qx * qx + qz * qz), 2 * (qy * qz - qx * qw)],
        [2 * (qx * qz - qy * qw), 2 * (qy * qz + qx * qw), 1 - 2 * (qx * qx + qy * qy)],
    ])


def pixel_to_ground(u, v, K, R, t, ground_z):
    """Intersect the camera ray through pixel (u, v) with the plane z = ground_z.

    K: 3x3 intrinsics. R, t: pose of the optical frame in the target frame
    (p_target = R @ p_optical + t). Returns (x, y) or None if the ray does not
    hit the floor in front of the camera.
    """
    ray_cam = np.array([(u - K[0, 2]) / K[0, 0], (v - K[1, 2]) / K[1, 1], 1.0])
    ray = R @ ray_cam
    if ray[2] >= -1e-6:
        return None
    s = (ground_z - t[2]) / ray[2]
    if s <= 0:
        return None
    p = t + s * ray
    return float(p[0]), float(p[1])


def cube_center_from_blob(blob, K, R, t, ground_z, cube_half=0.09):
    """Estimate the cube centre on the floor from its silhouette.

    The lower boundary of the blob is projected onto the floor. For an
    axis-aligned cube (true at the start of the mission) the visible bottom
    edges lie on x = cx -/+ h and y = cy -/+ h, so along each axis the centre
    is half a cube behind the nearest edge, or the middle of the edge when the
    camera looks straight at that face.
    """
    pixels = blob['bottom_pixels']
    if len(pixels) > 6:
        # The outermost columns end on the cube's vertical edges, not on the
        # floor; drop them.
        pixels = pixels[2:-2]
    pts = []
    for u, v in pixels:
        hit = pixel_to_ground(u, v, K, R, t, ground_z)
        if hit is not None:
            pts.append(hit)
    if len(pts) < 2:
        return None
    pts = np.array(pts)
    # Every floor contact point is at most one cube diagonal behind the
    # nearest one; anything further is a misprojected top/edge pixel.
    dist = np.hypot(pts[:, 0] - t[0], pts[:, 1] - t[1])
    pts = pts[dist <= dist.min() + 2.0 * math.sqrt(2.0) * cube_half + 0.02]
    center = []
    for axis in (0, 1):
        lo, hi = pts[:, axis].min(), pts[:, axis].max()
        if t[axis] < lo:
            center.append(lo + cube_half)
        elif t[axis] > hi:
            center.append(hi - cube_half)
        else:
            center.append(0.5 * (lo + hi))
    return float(center[0]), float(center[1])
