"""Cube detection on synthetic camera images.

A small NumPy ray caster renders what the robot camera sees (floor, pale
target zones, coloured cubes) with the camera geometry from the URDF, then the
detector must find each cube and project it back to the right map position.
"""
import math

import numpy as np
import pytest

from pushing_mission.color_detection import (cube_center_from_blob, detect_cubes,
                                             pixel_to_ground)

W, H = 640, 480
FX = (W / 2) / math.tan(math.radians(40))
K = np.array([[FX, 0, W / 2], [0, FX, H / 2], [0, 0, 1.0]])
GROUND_Z = -0.05  # base_link is on the wheel axle, 0.05 m above the floor

# Gazebo colours of the world (RGB, 0..1)
CUBE_RGB = {'red': (0.85, 0.05, 0.05), 'green': (0.05, 0.75, 0.05),
            'blue': (0.05, 0.15, 0.90)}
ZONE_RGB = {'red': (0.95, 0.65, 0.65), 'green': (0.65, 0.92, 0.65),
            'blue': (0.65, 0.72, 0.98)}


def rot(axis, a):
    c, s = math.cos(a), math.sin(a)
    if axis == 'x':
        return np.array([[1, 0, 0], [0, c, -s], [0, s, c]])
    if axis == 'y':
        return np.array([[c, 0, s], [0, 1, 0], [-s, 0, c]])
    return np.array([[c, -s, 0], [s, c, 0], [0, 0, 1]])


def camera_pose(x, y, yaw):
    """Pose of camera_optical_link in map for a robot at (x, y, yaw)."""
    r_base = rot('z', yaw)
    t_cam = np.array([x, y, 0.0]) + r_base @ np.array([0.21, 0.0, 0.15])
    r_cam = r_base @ rot('y', 0.12)
    r_opt = r_cam @ (rot('z', -math.pi / 2) @ rot('x', -math.pi / 2))
    return r_opt, t_cam


def render(robot, cubes, zones):
    R, t = camera_pose(*robot)
    u, v = np.meshgrid(np.arange(W) + 0.5, np.arange(H) + 0.5)
    rays = np.stack([(u - K[0, 2]) / K[0, 0], (v - K[1, 2]) / K[1, 1], np.ones_like(u)], -1)
    rays = rays @ R.T
    img = np.zeros((H, W, 3))
    img[:] = (0.55, 0.6, 0.65)  # far background / walls
    depth = np.full((H, W), np.inf)
    # floor
    with np.errstate(divide='ignore', invalid='ignore'):
        s = (GROUND_Z - t[2]) / rays[..., 2]
    floor = s > 0
    depth[floor] = s[floor]
    px = t[0] + s * rays[..., 0]
    py = t[1] + s * rays[..., 1]
    img[floor] = (0.40, 0.40, 0.40)
    for color, (zx, zy) in zones.items():
        m = floor & (abs(px - zx) <= 0.3) & (abs(py - zy) <= 0.3)
        img[m] = ZONE_RGB[color]
    # cubes: axis-aligned boxes, slab intersection
    for color, (cx, cy) in cubes.items():
        lo = np.array([cx - 0.09, cy - 0.09, GROUND_Z])
        hi = np.array([cx + 0.09, cy + 0.09, GROUND_Z + 0.18])
        with np.errstate(divide='ignore', invalid='ignore'):
            t1 = (lo - t) / rays
            t2 = (hi - t) / rays
        tmin = np.nanmax(np.minimum(t1, t2), axis=-1)
        tmax = np.nanmin(np.maximum(t1, t2), axis=-1)
        hit = (tmax >= tmin) & (tmin > 0) & (tmin < depth)
        depth[hit] = tmin[hit]
        hit_z = t[2] + tmin * rays[..., 2]
        top = hit & (hit_z > GROUND_Z + 0.179)
        img[hit] = np.array(CUBE_RGB[color]) * 0.8   # side faces are darker
        img[top] = CUBE_RGB[color]
    bgr = (img[..., ::-1] * 255).clip(0, 255).astype(np.uint8)
    return bgr


ZONES = {'red': (2.35, 1.2), 'green': (2.35, 0.0), 'blue': (2.35, -1.2)}


@pytest.mark.parametrize('robot,cubes', [
    ((-2.4, -1.4, 0.0), {'blue': (-1.6, -1.2)}),
    ((-2.8, -0.6, 0.0), {'green': (-1.6, 0.0), 'blue': (-1.6, -1.2)}),
    ((-2.37, -0.05, 0.0), {'green': (-1.6, 0.0)}),
    ((-2.24, 1.47, -0.32), {'red': (-1.6, 1.2)}),
    ((0.6, -0.3, 0.0), {'green': (1.6, -0.2)}),
])
def test_detect_and_locate(robot, cubes):
    img = render(robot, cubes, ZONES)
    found = detect_cubes(img)
    assert set(found) == set(cubes)
    R, t = camera_pose(*robot)
    for color, true_xy in cubes.items():
        blob = found[color]
        assert not blob['touches_border']
        est = cube_center_from_blob(blob, K, R, t, GROUND_Z)
        err = math.hypot(est[0] - true_xy[0], est[1] - true_xy[1])
        assert err < 0.04, f'{color}: estimated {est}, true {true_xy}, err {err:.3f}'


def test_pale_target_zones_are_not_cubes():
    # Robot in the right section looking at the three empty target zones
    img = render((1.2, 0.0, 0.0), {}, ZONES)
    assert detect_cubes(img) == {}


def test_pixel_to_ground_roundtrip():
    R, t = camera_pose(-1.0, 0.5, 0.7)
    p = np.array([-0.3, 1.0, GROUND_Z])
    q = R.T @ (p - t)
    u = K[0, 0] * q[0] / q[2] + K[0, 2]
    v = K[1, 1] * q[1] / q[2] + K[1, 2]
    x, y = pixel_to_ground(u, v, K, R, t, GROUND_Z)
    assert abs(x - p[0]) < 1e-6 and abs(y - p[1]) < 1e-6


@pytest.mark.parametrize('color', ['red', 'green', 'blue'])
def test_cube_visible_from_observation_pose(color):
    from pushing_mission import arena
    pose = arena.observation_pose(arena.CUBE_START[color], arena.PUSH_PATHS[color])
    img = render(pose, arena.CUBE_START, ZONES)
    blob = detect_cubes(img)[color]
    assert not blob['touches_border']
    R, t = camera_pose(*pose)
    est = cube_center_from_blob(blob, K, R, t, GROUND_Z)
    true_xy = arena.CUBE_START[color]
    assert math.hypot(est[0] - true_xy[0], est[1] - true_xy[1]) < 0.03
