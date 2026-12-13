"""Low-level motion laws used by the mission (pure Python, no ROS).

PushFollower moves a control point P that sits PUSH_OFFSET in front of
base_link (= where the cube centre is while the pusher touches it) along a
polyline. With unicycle kinematics the velocity of P is

    dP/dt = v * h + d * w * n        (h: heading, n: left normal, d: offset)

so a desired P velocity u is reached exactly with v = u.h and w = u.n / d
(feedback linearisation). The robot body then trails behind P like a
trailer, which keeps the cube in the U-shaped pusher pocket.
"""
import math


def wrap(a):
    return math.atan2(math.sin(a), math.cos(a))


class PushFollower:

    def __init__(self, path, offset=0.31, speed=0.15, lookahead=0.30,
                 max_w=0.8, min_v=0.02, goal_tol=0.02, slow_dist=0.20,
                 corner_speed=None, corner_angle=0.25, corner_before=0.35,
                 corner_after=0.15, end_dist=0.30):
        if len(path) < 2:
            raise ValueError('path needs at least two points')
        self.path = [tuple(p) for p in path]
        self.offset = offset
        self.speed = speed
        self.lookahead = lookahead
        self.max_w = max_w
        self.min_v = min_v
        self.goal_tol = goal_tol
        self.slow_dist = slow_dist
        self._cum = [0.0]
        for (x0, y0), (x1, y1) in zip(self.path, self.path[1:]):
            self._cum.append(self._cum[-1] + math.hypot(x1 - x0, y1 - y0))
        self.length = self._cum[-1]
        self.progress = 0.0  # arc length of P's projection, never decreases
        # Optional slow zones: around every bend sharper than corner_angle
        # and over the last end_dist, speed is capped at corner_speed, so the
        # cube can be pushed faster on the straights without slipping out of
        # the pusher pocket in the turns or overshooting the target.
        self.corner_speed = corner_speed
        self.corner_before = corner_before
        self.corner_after = corner_after
        self.end_dist = end_dist
        self.corners = []
        for i in range(1, len(self.path) - 1):
            (x0, y0), (x1, y1), (x2, y2) = self.path[i - 1:i + 2]
            turn = wrap(math.atan2(y2 - y1, x2 - x1) - math.atan2(y1 - y0, x1 - x0))
            if abs(turn) > corner_angle:
                self.corners.append(self._cum[i])

    def control_point(self, x, y, yaw):
        return x + self.offset * math.cos(yaw), y + self.offset * math.sin(yaw)

    def point_at(self, s):
        s = min(max(s, 0.0), self.length)
        for i in range(len(self.path) - 1):
            if s <= self._cum[i + 1] or i == len(self.path) - 2:
                seg = self._cum[i + 1] - self._cum[i]
                t = 0.0 if seg <= 0 else (s - self._cum[i]) / seg
                (x0, y0), (x1, y1) = self.path[i], self.path[i + 1]
                return x0 + t * (x1 - x0), y0 + t * (y1 - y0)
        return self.path[-1]

    def _project(self, px, py):
        # Search only a window ahead of the current progress so the
        # projection cannot jump to a later part of a path that loops back.
        best_s, best_d = self.progress, float('inf')
        window_end = self.progress + 0.6
        for i in range(len(self.path) - 1):
            if self._cum[i] > window_end:
                break
            if self._cum[i + 1] < self.progress - 1e-9:
                continue
            (x0, y0), (x1, y1) = self.path[i], self.path[i + 1]
            sx, sy = x1 - x0, y1 - y0
            seg2 = sx * sx + sy * sy
            t = 0.0 if seg2 == 0 else ((px - x0) * sx + (py - y0) * sy) / seg2
            t = min(max(t, 0.0), 1.0)
            s = self._cum[i] + t * math.sqrt(seg2)
            if s < self.progress:
                continue
            d = math.hypot(px - (x0 + t * sx), py - (y0 + t * sy))
            if d < best_d:
                best_s, best_d = s, d
        self.progress = max(self.progress, best_s)
        return best_d

    def remaining(self):
        return self.length - self.progress

    def in_slow_zone(self):
        if self.remaining() < self.end_dist:
            return True
        return any(c - self.corner_before < self.progress < c + self.corner_after
                   for c in self.corners)

    def command(self, x, y, yaw):
        """Return (v, w, done) for the current robot pose."""
        px, py = self.control_point(x, y, yaw)
        self._project(px, py)
        gx, gy = self.path[-1]
        to_goal = math.hypot(gx - px, gy - py)
        if self.remaining() < self.goal_tol or (
                self.remaining() < 0.10 and to_goal < self.goal_tol):
            return 0.0, 0.0, True
        tx, ty = self.point_at(self.progress + self.lookahead)
        ex, ey = tx - px, ty - py
        dist = math.hypot(ex, ey)
        if dist < 1e-6:
            return 0.0, 0.0, True
        speed = self.speed
        if self.corner_speed is not None and self.in_slow_zone():
            speed = min(speed, self.corner_speed)
        speed *= min(1.0, max(0.25, self.remaining() / self.slow_dist))
        ux, uy = speed * ex / dist, speed * ey / dist
        c, s = math.cos(yaw), math.sin(yaw)
        v = ux * c + uy * s
        w = (-ux * s + uy * c) / self.offset
        # Never pull back from the cube and never spin hard while pushing.
        v = max(v, self.min_v)
        w = max(-self.max_w, min(self.max_w, w))
        return v, w, False


def goto_pose_command(x, y, yaw, gx, gy, gyaw, max_v=0.12, max_w=0.6,
                      xy_tol=0.02, yaw_tol=0.03):
    """Simple and precise turn-drive-turn controller for short moves.

    Drives backwards when the goal is behind the robot, so small corrections
    after Nav2 do not need a full turn. Returns (v, w, done).
    """
    dx, dy = gx - x, gy - y
    dist = math.hypot(dx, dy)
    if dist > xy_tol:
        bearing = math.atan2(dy, dx)
        err = wrap(bearing - yaw)
        direction = 1.0
        if abs(err) > math.pi / 2:
            err = wrap(err + math.pi)
            direction = -1.0
        w = max(-max_w, min(max_w, 2.0 * err))
        if abs(err) > 0.25:
            return 0.0, w, False
        v = direction * min(max_v, 1.0 * dist + 0.02)
        return v, w, False
    err = wrap(gyaw - yaw)
    if abs(err) > yaw_tol:
        w = max(-max_w, min(max_w, 2.0 * err))
        if abs(w) < 0.1:
            w = math.copysign(0.1, w)
        return 0.0, w, False
    return 0.0, 0.0, True
