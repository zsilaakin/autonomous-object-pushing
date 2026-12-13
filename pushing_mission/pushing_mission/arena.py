"""Fixed competition arena and push plan (all units: metres, frame: map = arena frame).

Everything here is plain Python (no ROS) so it can be unit-tested offline.
"""
import math

# ----------------------------------------------------------------- arena
WALL_T = 0.10
ARENA_HALF_X = 3.0
ARENA_HALF_Y = 2.0

# Walls as axis-aligned rectangles (xmin, ymin, xmax, ymax)
WALLS = [
    (-3.05, 1.95, 3.05, 2.05),     # north
    (-3.05, -2.05, 3.05, -1.95),   # south
    (2.95, -2.05, 3.05, 2.05),     # east
    (-3.05, -2.05, -2.95, 2.05),   # west
    (-0.40, -2.00, -0.30, -0.55),  # inner wall A, low part
    (-0.40, 0.55, -0.30, 2.00),    # inner wall A, high part
    (0.85, -2.00, 0.95, -1.00),    # inner wall B, low part
    (0.85, 0.20, 0.95, 2.00),      # inner wall B, high part
]

CUBE_SIZE = 0.18
CUBE_HALF = CUBE_SIZE / 2.0
ZONE_HALF = 0.30
# A cube is delivered when it is fully inside the zone: |centre offset| <= 0.30 - 0.09
DELIVERY_TOL = ZONE_HALF - CUBE_HALF

COLORS = ('red', 'green', 'blue')
CUBE_START = {'red': (-1.6, 1.2), 'green': (-1.6, 0.0), 'blue': (-1.6, -1.2)}
TARGETS = {'red': (2.35, 1.2), 'green': (2.35, 0.0), 'blue': (2.35, -1.2)}
START_POSE = (-2.4, -1.4, 0.0)

# ----------------------------------------------------------------- robot
# Nav2 footprint (includes the pusher), in base_link
FOOTPRINT = [(0.30, 0.18), (0.30, -0.18), (-0.21, -0.18), (-0.21, 0.18)]
# Cube centre is 0.31 m in front of base_link when the pusher touches it
PUSH_OFFSET = 0.31

# ----------------------------------------------------------------- plan
# Slots in visit order. The bottom slot is right in front of the start pose,
# so it goes first (no Nav2 leg at all). All orders keep the push paths
# clear of the waiting cubes (test/test_plan.py).
MISSION_ORDER = ('blue', 'green', 'red')  # slots, named by default colour

# Polyline the CUBE CENTRE should follow, from its start to its target.
# Both inner-wall gaps are crossed almost horizontally (gap A: y in
# [-0.55, 0.55], gap B: y in [-1.00, 0.20]) so the 0.36 m wide robot has
# >= 0.15 m clearance on each side. Checked by test/test_plan.py.
# A push path is the slot prefix (start slot -> through gap A) followed by
# the target suffix (through gap B -> target zone of the detected colour).
# The slot is fixed by the arena; the target is chosen at run time from the
# colour the camera sees, so any colour-to-slot assignment works.
SLOT_PREFIX = {
    'green': [(-1.6, 0.0), (-0.20, 0.0), (0.40, -0.35)],
    'red': [(-1.6, 1.2), (-1.15, 1.05), (-0.85, 0.65), (-0.75, 0.15),
            (-0.50, 0.0), (-0.20, 0.0), (0.40, -0.35)],
    'blue': [(-1.6, -1.2), (-1.15, -1.05), (-0.85, -0.65), (-0.75, -0.15),
             (-0.50, 0.0), (-0.20, 0.0), (0.40, -0.35)],
}
TARGET_SUFFIX = {
    'green': [(1.30, -0.35), (1.80, -0.05), (2.35, 0.0)],
    'red': [(1.30, -0.35), (1.85, 0.30), (2.20, 0.95), (2.35, 1.20)],
    'blue': [(1.30, -0.40), (1.85, -0.85), (2.35, -1.20)],
}


def push_path(slot, color):
    """Path for the cube centre from start slot `slot` to the zone of `color`."""
    return SLOT_PREFIX[slot] + TARGET_SUFFIX[color]


# Default plan (cube colour == slot name), as in the competition layout.
PUSH_PATHS = {c: push_path(c, c) for c in COLORS}

# Nav2 via points visited before the observation pose of each cube. Nav2
# does not see the cubes (they are below the LiDAR plane), so these keep
# the planned path away from cubes that are still waiting or already
# delivered.
NAV_VIAS = {
    'green': [(1.30, -0.40), (0.20, -0.30), (-0.70, 0.0), (-1.10, -0.55),
              (-2.20, -0.55)],
    'red': [(1.30, -0.40), (0.20, -0.30), (-0.70, 0.0), (-1.10, 0.55),
            (-2.20, 0.55)],
    'blue': [],
}

# Distance from the cube centre to base_link at the observation pose. From
# here the camera sees the bottom edge of the cube (needed for the ground
# projection), and the pusher is ~0.4 m from the cube.
OBSERVE_DIST = 0.80


def path_direction(path, i=0):
    (x0, y0), (x1, y1) = path[i], path[i + 1]
    d = math.hypot(x1 - x0, y1 - y0)
    return (x1 - x0) / d, (y1 - y0) / d


def observation_pose(cube_xy, path):
    """Robot pose (x, y, yaw) behind the cube, facing the first push direction."""
    dx, dy = path_direction(path)
    return (cube_xy[0] - OBSERVE_DIST * dx, cube_xy[1] - OBSERVE_DIST * dy,
            math.atan2(dy, dx))


def shifted_path(path, cube_xy):
    """Push path with its first point replaced by the measured cube position.

    The next waypoint is kept, so a small detection offset only bends the
    first segment.
    """
    return [tuple(cube_xy)] + [tuple(p) for p in path[1:]]


def is_delivered(color, cube_xy):
    tx, ty = TARGETS[color]
    return abs(cube_xy[0] - tx) <= DELIVERY_TOL and abs(cube_xy[1] - ty) <= DELIVERY_TOL


# ----------------------------------------------------------------- geometry
def transform(points, x, y, yaw):
    c, s = math.cos(yaw), math.sin(yaw)
    return [(x + c * px - s * py, y + s * px + c * py) for px, py in points]


def robot_polygon(x, y, yaw):
    return transform(FOOTPRINT, x, y, yaw)


def square_polygon(cx, cy, yaw, half=CUBE_HALF):
    corners = [(half, half), (half, -half), (-half, -half), (-half, half)]
    return transform(corners, cx, cy, yaw)


def rect_polygon(rect):
    x0, y0, x1, y1 = rect
    return [(x0, y0), (x1, y0), (x1, y1), (x0, y1)]


def _axes(poly):
    n = len(poly)
    for i in range(n):
        (x0, y0), (x1, y1) = poly[i], poly[(i + 1) % n]
        yield (y0 - y1, x1 - x0)


def polygons_overlap(a, b, margin=0.0):
    """Separating-axis test for convex polygons; margin inflates the gap."""
    for ax, ay in list(_axes(a)) + list(_axes(b)):
        norm = math.hypot(ax, ay)
        ax, ay = ax / norm, ay / norm
        pa = [px * ax + py * ay for px, py in a]
        pb = [px * ax + py * ay for px, py in b]
        if max(pa) + margin < min(pb) or max(pb) + margin < min(pa):
            return False
    return True


def hits_wall(poly, margin=0.0):
    return any(polygons_overlap(poly, rect_polygon(w), margin) for w in WALLS)
