"""Offline check of the push plan: simulates each push with ideal unicycle
kinematics (cube held in the pusher pocket) and checks clearances."""
import itertools
import math

import pytest

from pushing_mission import arena
from pushing_mission.push_controller import goto_pose_command, PushFollower

DT = 0.05
WALL_MARGIN = 0.04
CUBE_MARGIN = 0.05


def simulate_push(color, cubes, speed=0.15, path=None, corner_speed=None):
    """Return list of (robot_pose, cube_xy) samples and the final cube position."""
    path = arena.PUSH_PATHS[color] if path is None else path
    x, y, yaw = arena.observation_pose(cubes[color], path)
    px = x + arena.PUSH_OFFSET * math.cos(yaw)
    py = y + arena.PUSH_OFFSET * math.sin(yaw)
    follower = PushFollower([(px, py)] + arena.shifted_path(path, cubes[color]),
                            speed=speed, corner_speed=corner_speed)
    cube = cubes[color]
    attached = False
    samples = []
    for _ in range(int(300 / DT)):
        v, w, done = follower.command(x, y, yaw)
        if done:
            break
        x += v * math.cos(yaw) * DT
        y += v * math.sin(yaw) * DT
        yaw += w * DT
        cx = x + arena.PUSH_OFFSET * math.cos(yaw)
        cy = y + arena.PUSH_OFFSET * math.sin(yaw)
        if not attached and math.hypot(cx - cube[0], cy - cube[1]) < 0.01:
            attached = True
        if attached:
            cube = (cx, cy)
        samples.append(((x, y, yaw), cube, attached))
    else:
        raise AssertionError(f'{color}: push did not finish')
    assert attached, f'{color}: robot never reached the cube'
    # back away
    for _ in range(int(0.35 / 0.15 / DT)):
        x -= 0.15 * math.cos(yaw) * DT
        y -= 0.15 * math.sin(yaw) * DT
        samples.append(((x, y, yaw), cube, False))
    return samples, cube


@pytest.mark.parametrize('speed,corner_speed', [(0.15, None), (0.20, None), (0.28, 0.20)])
def test_full_mission_clearances_and_delivery(speed, corner_speed):
    cubes = dict(arena.CUBE_START)
    for color in arena.MISSION_ORDER:
        obs = arena.observation_pose(cubes[color], arena.PUSH_PATHS[color])
        assert not arena.hits_wall(arena.robot_polygon(*obs), WALL_MARGIN), \
            f'{color}: observation pose too close to a wall'
        samples, final = simulate_push(color, cubes, speed, corner_speed=corner_speed)
        for (x, y, yaw), cube, attached in samples:
            robot = arena.robot_polygon(x, y, yaw)
            assert not arena.hits_wall(robot, WALL_MARGIN), \
                f'{color}: robot hits a wall at ({x:.2f}, {y:.2f})'
            cube_poly = arena.square_polygon(cube[0], cube[1], yaw if attached else 0.0)
            assert not arena.hits_wall(cube_poly, WALL_MARGIN), \
                f'{color}: cube hits a wall at ({cube[0]:.2f}, {cube[1]:.2f})'
            for other, pos in cubes.items():
                if other == color:
                    continue
                other_poly = arena.square_polygon(pos[0], pos[1], 0.0)
                assert not arena.polygons_overlap(robot, other_poly, CUBE_MARGIN), \
                    f'{color}: robot touches {other} cube at ({x:.2f}, {y:.2f})'
                assert not arena.polygons_overlap(cube_poly, other_poly, CUBE_MARGIN), \
                    f'{color}: cube touches {other} cube'
        assert arena.is_delivered(color, final), f'{color}: ended at {final}'
        tx, ty = arena.TARGETS[color]
        assert math.hypot(final[0] - tx, final[1] - ty) < 0.05
        cubes[color] = final


def _seg_point_dist(a, b, p):
    ax, ay = a
    bx, by = b
    sx, sy = bx - ax, by - ay
    t = ((p[0] - ax) * sx + (p[1] - ay) * sy) / (sx * sx + sy * sy)
    t = min(max(t, 0.0), 1.0)
    return math.hypot(p[0] - ax - t * sx, p[1] - ay - t * sy)


def test_nav_vias_keep_away_from_cubes():
    """Straight lines between Nav2 via points must pass >= 0.45 m from cubes."""
    cubes = dict(arena.CUBE_START)
    robot_pos = arena.START_POSE[:2]
    for color in arena.MISSION_ORDER:
        obs = arena.observation_pose(cubes[color], arena.PUSH_PATHS[color])
        points = [robot_pos] + list(arena.NAV_VIAS[color]) + [obs[:2]]
        for a, b in zip(points, points[1:]):
            for other, pos in cubes.items():
                min_d = 0.45 if other != color else 0.55
                assert _seg_point_dist(a, b, pos) >= min_d, \
                    f'{color}: nav leg {a}->{b} passes {other} cube'
            mid = ((a[0] + b[0]) / 2, (a[1] + b[1]) / 2)
            assert not arena.hits_wall(arena.square_polygon(*mid, 0.0, 0.18))
        samples, final = simulate_push(color, cubes)
        robot_pos = samples[-1][0][:2]
        cubes[color] = final


@pytest.mark.parametrize('max_v,max_w', [(0.12, 0.6), (0.15, 0.9)])
def test_goto_pose_converges(max_v, max_w):
    x, y, yaw = 0.1, -0.15, 0.4
    for _ in range(2000):
        v, w, done = goto_pose_command(x, y, yaw, 0.0, 0.0, 0.0, max_v=max_v, max_w=max_w)
        if done:
            break
        x += v * math.cos(yaw) * DT
        y += v * math.sin(yaw) * DT
        yaw += w * DT
    assert done
    assert math.hypot(x, y) < 0.03 and abs(yaw) < 0.04


@pytest.mark.parametrize('layout', list(itertools.permutations(arena.COLORS)))
def test_any_color_layout_is_delivered(layout):
    """The camera picks the target, so every colour-to-slot layout must work."""
    slot_color = dict(zip(arena.COLORS, layout))
    cubes = {slot_color[s]: arena.CUBE_START[s] for s in arena.COLORS}
    for slot in arena.MISSION_ORDER:
        color = slot_color[slot]
        path = arena.push_path(slot, color)
        samples, final = simulate_push(color, cubes, 0.28, path, 0.20)
        for (x, y, yaw), cube, attached in samples:
            robot = arena.robot_polygon(x, y, yaw)
            assert not arena.hits_wall(robot, WALL_MARGIN), \
                f'{layout} {color}: robot hits a wall at ({x:.2f}, {y:.2f})'
            cube_poly = arena.square_polygon(cube[0], cube[1], yaw if attached else 0.0)
            assert not arena.hits_wall(cube_poly, WALL_MARGIN), \
                f'{layout} {color}: cube hits a wall'
            for other, pos in cubes.items():
                if other == color:
                    continue
                other_poly = arena.square_polygon(pos[0], pos[1], 0.0)
                assert not arena.polygons_overlap(cube_poly, other_poly, CUBE_MARGIN), \
                    f'{layout} {color}: cube touches {other} cube'
        assert arena.is_delivered(color, final), f'{layout} {color}: ended at {final}'
        cubes[color] = final
