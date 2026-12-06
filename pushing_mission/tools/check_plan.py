#!/usr/bin/env python3
"""Offline geometry check of config/mission_plan.yaml (no ROS needed).

Replays the mission with straight-line motions and reports the smallest clearance
between the robot footprint / pushed cube and the walls / other cubes.
Nav2 legs are approximated as straight lines between via-points, so treat the
result as a sanity check, not a guarantee.

    pip install shapely pyyaml
    python3 tools/check_plan.py
"""
import math
import os
import sys

import yaml
from shapely import affinity
from shapely.geometry import Polygon, box

HERE = os.path.dirname(os.path.abspath(__file__))
PLAN = os.path.join(HERE, '..', 'config', 'mission_plan.yaml')

WALL_T = 0.10
WALLS = [box(cx - sx / 2, cy - sy / 2, cx + sx / 2, cy + sy / 2) for cx, cy, sx, sy in [
    (0.0, 2.0, 6.1, WALL_T), (0.0, -2.0, 6.1, WALL_T),
    (3.0, 0.0, WALL_T, 4.1), (-3.0, 0.0, WALL_T, 4.1),
    (-0.35, -1.275, WALL_T, 1.45), (-0.35, 1.275, WALL_T, 1.45),
    (0.90, -1.5, WALL_T, 1.0), (0.90, 1.1, WALL_T, 1.8),
]]
TARGETS = {'red': (2.35, 1.2), 'green': (2.35, 0.0), 'blue': (2.35, -1.2)}
CUBES0 = {'red': (-1.6, 1.2), 'green': (-1.6, 0.0), 'blue': (-1.6, -1.2)}
START = (-2.4, -1.4, 0.0)
# Footprint: chassis + wheels + pusher (conservative rectangle)
FOOT = Polygon([(0.30, 0.18), (0.30, -0.18), (-0.21, -0.18), (-0.21, 0.18)])
HALF = 0.09

worst = []


def robot(x, y, yaw):
    return affinity.translate(affinity.rotate(FOOT, yaw, origin=(0, 0), use_radians=True), x, y)


def cube(x, y):
    return box(x - HALF, y - HALF, x + HALF, y + HALF)


def clearance(shape, others):
    return min(shape.distance(o) for o in others) if others else 9.9


def report(label, c):
    flag = 'OK ' if c >= 0.03 else ('LOW' if c > 0.0 else 'HIT')
    worst.append((c, label))
    print(f'  [{flag}] {c:6.3f} m  {label}')


def rotate(pose, yaw_to, obstacles, label):
    x, y, yaw = pose
    d = math.atan2(math.sin(yaw_to - yaw), math.cos(yaw_to - yaw))
    n = max(2, int(abs(d) / 0.05))
    c = min(clearance(robot(x, y, yaw + d * i / n), obstacles) for i in range(n + 1))
    report(f'rotate {label}', c)
    return (x, y, yaw_to)


def drive(pose, gx, gy, obstacles, label, final_yaw=None):
    x, y, yaw = pose
    dist = math.hypot(gx - x, gy - y)
    if dist > 0.02:
        heading = math.atan2(gy - y, gx - x)
        pose = rotate(pose, heading, obstacles, f'face {label}')
        n = max(2, int(dist / 0.02))
        c = min(clearance(robot(x + (gx - x) * i / n, y + (gy - y) * i / n, heading), obstacles)
                for i in range(n + 1))
        report(f'drive {label}', c)
        pose = (gx, gy, heading)
    if final_yaw is not None:
        pose = rotate(pose, final_yaw, obstacles, f'align {label}')
    return pose


def main():
    p = yaml.safe_load(open(PLAN))['mission']['ros__parameters']
    fo, pre, back = p['front_offset'], p['pre_push_dist'], p['backoff_dist']
    cubes = dict(CUBES0)
    pose = START
    print('scan rotation at start')
    pose = rotate(pose, p['scan_yaw_to'], WALLS + [cube(*c) for c in cubes.values()], 'scan')

    for color in p['order']:
        print(f'\n=== {color} ===')
        path = p[f'{color}_path']
        pts = list(zip(path[0::2], path[1::2]))
        route = p[f'{color}_route']
        others = lambda excl=None: [cube(*v) for k, v in cubes.items() if k != excl]  # noqa: E731
        for i, (vx, vy) in enumerate(zip(route[0::2], route[1::2])):
            pose = drive(pose, vx, vy, WALLS + others(), f'route[{i}] -> ({vx}, {vy})')
        for s in range(len(pts) - 1):
            (ax, ay), (bx, by) = pts[s], pts[s + 1]
            L = math.hypot(bx - ax, by - ay)
            ux, uy = (bx - ax) / L, (by - ay) / L
            th = math.atan2(uy, ux)
            px, py = ax - ux * pre, ay - uy * pre
            pose = drive(pose, px, py, WALLS + others(), f'seg{s} pre-push ({px:.2f}, {py:.2f})',
                         final_yaw=th)
            # push: robot from pre-push to (B - fo*u); cube from A to B
            n = int((L + pre - fo) / 0.02) + 1
            cr = cc = 9.9
            for i in range(n + 1):
                t = (L + pre - fo) * i / n
                rx, ry = px + ux * t, py + uy * t
                contact = max(0.0, t - (pre - fo))
                cx, cy = ax + ux * contact, ay + uy * contact
                obs = WALLS + others(color)
                cr = min(cr, clearance(robot(rx, ry, th), obs))
                cc = min(cc, clearance(cube(cx, cy), obs))
            report(f'seg{s} push robot', cr)
            report(f'seg{s} push cube', cc)
            cubes[color] = (bx, by)
            ex, ey = bx - ux * fo, by - uy * fo
            pose = (ex - ux * back, ey - uy * back, th)
        tx, ty = TARGETS[color]
        fx, fy = cubes[color]
        inside = abs(fx - tx) <= 0.30 - HALF and abs(fy - ty) <= 0.30 - HALF
        print(f'  final cube ({fx:.2f}, {fy:.2f}) fully inside {color} zone: {inside}')
        if not inside:
            worst.append((-1, f'{color} not inside zone'))

    worst.sort()
    print('\nTightest spots:')
    for c, lbl in worst[:6]:
        print(f'  {c:6.3f}  {lbl}')
    sys.exit(0 if worst[0][0] > 0 else 1)


if __name__ == '__main__':
    main()
