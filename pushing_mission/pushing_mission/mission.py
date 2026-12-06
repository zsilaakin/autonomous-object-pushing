"""Autonomous cube-pushing mission (state machine).

States:
  WAIT_READY  -> wait for map->base_link TF (AMCL) and the Nav2 action server
  SCAN        -> rotate in place at the start pose, collect camera detections
  for each cube in `order`:
    TRAVEL    -> Nav2 NavigateToPose through the via-points of <color>_route
    APPROACH  -> drive to the pre-push pose of the next segment, align heading
    REFINE    -> (first segment) re-estimate the cube position with the camera
    PUSH      -> controlled low-speed straight push along the segment (line following)
    BACKOFF   -> reverse away from the cube
  DONE

Nav2 is used for the long collision-free travel legs; the short pre-push
approach and the push itself use a simple pose controller on the map pose
(map -> base_link from AMCL), because the cubes are below the LiDAR plane and
therefore invisible to the Nav2 costmaps.
"""
import json
import math
import statistics
import threading
import time

import rclpy
from action_msgs.msg import GoalStatus
from geometry_msgs.msg import PoseStamped, Twist
from nav2_msgs.action import NavigateToPose
from rclpy.action import ActionClient
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.time import Time
from std_msgs.msg import String
from tf2_ros import Buffer, TransformException, TransformListener


def wrap(a):
    return math.atan2(math.sin(a), math.cos(a))


def clamp(v, lo, hi):
    return max(lo, min(hi, v))


class Mission(Node):

    def __init__(self):
        super().__init__('mission')
        defaults = {
            'order': ['green', 'blue', 'red'],
            'time_limit': 480.0,
            'front_offset': 0.31,
            'pre_push_dist': 0.50,
            'backoff_dist': 0.25,
            'push_speed': 0.18,
            'approach_speed': 0.22,
            'max_turn_rate': 0.9,
            'heading_gain': 2.0,
            'crosstrack_gain': 2.5,
            'scan_yaw_from': 0.0,
            'scan_yaw_to': 1.35,
            'detection_match_radius': 0.35,
            'green_path': [-1.6, 0.0, 2.3, -0.15],
            'green_route': [-2.4, -0.4],
            'blue_path': [-1.6, -1.2, 2.3, -1.2],
            'blue_route': [-2.4, -0.4],
            'red_path': [-1.6, 1.2, 2.3, 1.2],
            'red_route': [-2.4, -0.4],
        }
        for k, v in defaults.items():
            self.declare_parameter(k, v)
        self.p = {k: self.get_parameter(k).value for k in defaults}

        self.cmd_pub = self.create_publisher(Twist, '/cmd_vel', 10)
        self.state_pub = self.create_publisher(String, '/mission/state', 10)
        self.create_subscription(String, '/cube_detections', self.on_detections, 10)

        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        self.nav = ActionClient(self, NavigateToPose, 'navigate_to_pose')

        self.lock = threading.Lock()
        self.latest_det = {}
        self.latest_det_wall = 0.0
        self.collect = None  # dict color -> list of (x, y) while collecting
        self.t0 = None

    # ------------------------------------------------------------------ utils
    def log(self, text):
        elapsed = '' if self.t0 is None else f'[t={self.elapsed():6.1f}s] '
        self.get_logger().info(elapsed + text)

    def set_state(self, state):
        self.state_pub.publish(String(data=state))
        self.log(f'STATE -> {state}')

    def now_s(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def elapsed(self):
        return self.now_s() - self.t0

    def time_left(self):
        return self.p['time_limit'] - self.elapsed()

    def on_detections(self, msg):
        try:
            det = json.loads(msg.data)
        except ValueError:
            return
        with self.lock:
            self.latest_det = det
            self.latest_det_wall = time.time()
            if self.collect is not None:
                for color, val in det.items():
                    self.collect.setdefault(color, []).append((val[0], val[1]))

    def pose(self):
        try:
            tf = self.tf_buffer.lookup_transform('map', 'base_link', Time())
        except TransformException:
            return None
        t, q = tf.transform.translation, tf.transform.rotation
        yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
        return t.x, t.y, yaw

    def wait_pose(self):
        while rclpy.ok():
            p = self.pose()
            if p is not None:
                return p
            time.sleep(0.02)

    def send(self, v=0.0, w=0.0):
        msg = Twist()
        msg.linear.x = float(v)
        msg.angular.z = float(w)
        self.cmd_pub.publish(msg)

    def stop(self):
        for _ in range(3):
            self.send(0.0, 0.0)
            time.sleep(0.03)

    # ------------------------------------------------------------ primitives
    def rotate_to(self, yaw_goal, tol=0.03, timeout=15.0, max_w=None):
        max_w = max_w or self.p['max_turn_rate']
        end = time.time() + timeout
        while rclpy.ok() and time.time() < end:
            _, _, yaw = self.wait_pose()
            err = wrap(yaw_goal - yaw)
            if abs(err) < tol:
                break
            w = clamp(2.0 * err, -max_w, max_w)
            if abs(w) < 0.15:
                w = math.copysign(0.15, w)
            self.send(0.0, w)
            time.sleep(0.05)
        self.stop()

    def drive_to(self, gx, gy, speed=None, tol=0.03, timeout=30.0):
        speed = speed or self.p['approach_speed']
        x, y, _ = self.wait_pose()
        if math.hypot(gx - x, gy - y) < tol:
            return True
        self.rotate_to(math.atan2(gy - y, gx - x), tol=0.05)
        sx, sy = x, y
        total = math.hypot(gx - sx, gy - sy)
        ux, uy = (gx - sx) / total, (gy - sy) / total
        end = time.time() + timeout
        while rclpy.ok() and time.time() < end:
            x, y, yaw = self.wait_pose()
            dist = math.hypot(gx - x, gy - y)
            along = (x - sx) * ux + (y - sy) * uy
            if dist < tol or along >= total:
                self.stop()
                return True
            err = wrap(math.atan2(gy - y, gx - x) - yaw)
            if abs(err) > 0.6:  # drifted badly: turn on the spot first
                self.rotate_to(math.atan2(gy - y, gx - x), tol=0.05)
                continue
            v = min(speed, 0.6 * dist + 0.04)
            w = clamp(2.0 * err, -self.p['max_turn_rate'], self.p['max_turn_rate'])
            self.send(v, w)
            time.sleep(0.05)
        self.stop()
        self.log(f'drive_to ({gx:.2f}, {gy:.2f}) timed out')
        return False

    def reverse(self, dist, speed=0.15, timeout=10.0):
        sx, sy, _ = self.wait_pose()
        end = time.time() + timeout
        while rclpy.ok() and time.time() < end:
            x, y, _ = self.wait_pose()
            if math.hypot(x - sx, y - sy) >= dist:
                break
            self.send(-speed, 0.0)
            time.sleep(0.05)
        self.stop()

    def nav_to(self, x, y, yaw, timeout=90.0):
        goal = NavigateToPose.Goal()
        goal.pose = PoseStamped()
        goal.pose.header.frame_id = 'map'
        goal.pose.header.stamp = self.get_clock().now().to_msg()
        goal.pose.pose.position.x = float(x)
        goal.pose.pose.position.y = float(y)
        goal.pose.pose.orientation.z = math.sin(yaw / 2)
        goal.pose.pose.orientation.w = math.cos(yaw / 2)

        fut = self.nav.send_goal_async(goal)
        if not self.wait_future(fut, 10.0) or not fut.result().accepted:
            self.log(f'Nav2 rejected goal ({x:.2f}, {y:.2f})')
            return False
        handle = fut.result()
        res = handle.get_result_async()
        if not self.wait_future(res, timeout):
            self.log(f'Nav2 goal ({x:.2f}, {y:.2f}) timed out, cancelling')
            self.wait_future(handle.cancel_goal_async(), 5.0)
            return False
        ok = res.result().status == GoalStatus.STATUS_SUCCEEDED
        if not ok:
            self.log(f'Nav2 goal ({x:.2f}, {y:.2f}) failed (status {res.result().status})')
        return ok

    @staticmethod
    def wait_future(fut, timeout):
        end = time.time() + timeout
        while rclpy.ok() and not fut.done() and time.time() < end:
            time.sleep(0.02)
        return fut.done()

    def push(self, ax, ay, bx, by):
        """Line-following push: keep base_link on the line through A along A->B."""
        L = math.hypot(bx - ax, by - ay)
        ux, uy = (bx - ax) / L, (by - ay) / L
        th = math.atan2(uy, ux)
        fo, pre = self.p['front_offset'], self.p['pre_push_dist']
        px, py = ax - ux * pre, ay - uy * pre          # line origin (pre-push pose)
        s_end = L + pre - fo                              # robot travel along the line
        v_max = self.p['push_speed']
        timeout = s_end / v_max * 2.5 + 5.0
        end = time.time() + timeout
        while rclpy.ok() and time.time() < end:
            x, y, yaw = self.wait_pose()
            along = (x - px) * ux + (y - py) * uy
            if along >= s_end:
                break
            cross = ux * (y - py) - uy * (x - px)        # >0: robot is left of the line
            remaining = s_end - along
            v = v_max if remaining > 0.15 else max(0.06, v_max * remaining / 0.15)
            heading_des = th - math.atan2(self.p['crosstrack_gain'] * cross, v + 0.05)
            w = clamp(self.p['heading_gain'] * wrap(heading_des - yaw),
                      -0.6 * self.p['max_turn_rate'], 0.6 * self.p['max_turn_rate'])
            self.send(v, w)
            time.sleep(0.05)
        else:
            self.log('push timed out')
        self.stop()

    # ------------------------------------------------------------ perception
    def collect_for(self, seconds):
        with self.lock:
            self.collect = {}
        time.sleep(seconds)
        with self.lock:
            data, self.collect = self.collect, None
        return {c: (statistics.median(p[0] for p in pts), statistics.median(p[1] for p in pts))
                for c, pts in data.items() if len(pts) >= 2}

    def match(self, color, nominal, estimates):
        if color not in estimates:
            return None
        ex, ey = estimates[color]
        if math.hypot(ex - nominal[0], ey - nominal[1]) <= self.p['detection_match_radius']:
            return ex, ey
        return None

    # ----------------------------------------------------------------- mission
    def pre_push_pose(self, a, b):
        L = math.hypot(b[0] - a[0], b[1] - a[1])
        ux, uy = (b[0] - a[0]) / L, (b[1] - a[1]) / L
        pre = self.p['pre_push_dist']
        return a[0] - ux * pre, a[1] - uy * pre, math.atan2(uy, ux)

    def run(self):
        self.get_logger().info('Waiting for localization (map -> base_link) ...')
        self.wait_pose()
        self.get_logger().info('Waiting for Nav2 (navigate_to_pose) ...')
        while rclpy.ok() and not self.nav.wait_for_server(timeout_sec=2.0):
            self.get_logger().info('  ... still waiting for Nav2')
        time.sleep(1.0)

        self.t0 = self.now_s()
        self.set_state('STARTED')

        paths = {}
        for c in self.p['order']:
            flat = list(self.p[f'{c}_path'])
            paths[c] = [(flat[i], flat[i + 1]) for i in range(0, len(flat), 2)]

        # ---------------- SCAN ----------------
        self.set_state('SCAN')
        with self.lock:
            self.collect = {}
        self.rotate_to(self.p['scan_yaw_to'], max_w=0.4, timeout=12.0)
        time.sleep(0.5)
        with self.lock:
            data, self.collect = self.collect, None
        estimates = {c: (statistics.median(p[0] for p in pts), statistics.median(p[1] for p in pts))
                     for c, pts in data.items() if len(pts) >= 2}
        for c in self.p['order']:
            m = self.match(c, paths[c][0], estimates)
            if m:
                self.log(f'camera: {c} cube at ({m[0]:.2f}, {m[1]:.2f}) '
                         f'(nominal {paths[c][0][0]:.2f}, {paths[c][0][1]:.2f})')
                paths[c][0] = m
            else:
                self.log(f'camera: {c} cube not confirmed during scan, using nominal start')

        # ---------------- CUBES ----------------
        delivered = []
        for color in self.p['order']:
            if self.time_left() < 20.0:
                self.log('Not enough time left, stopping')
                break
            pts = paths[color]
            self.set_state(f'{color.upper()}_TRAVEL')
            flat = list(self.p[f'{color}_route'])
            route = [(flat[i], flat[i + 1]) for i in range(0, len(flat), 2)]
            first_pre = self.pre_push_pose(pts[0], pts[1])
            for i, (vx, vy) in enumerate(route):
                nx, ny = route[i + 1] if i + 1 < len(route) else first_pre[:2]
                yaw = math.atan2(ny - vy, nx - vx)
                if not self.nav_to(vx, vy, yaw):
                    self.log('Nav2 leg failed, using direct drive fallback')
                    self.drive_to(vx, vy)

            for s in range(len(pts) - 1):
                a, b = pts[s], pts[s + 1]
                self.set_state(f'{color.upper()}_APPROACH_{s}')
                px, py, th = self.pre_push_pose(a, b)
                self.drive_to(px, py)
                self.rotate_to(th)

                if s == 0:  # REFINE with the camera while facing the cube
                    est = self.collect_for(0.6)
                    m = self.match(color, a, est)
                    if m and math.hypot(m[0] - a[0], m[1] - a[1]) > 0.03:
                        self.log(f'refine: {color} cube at ({m[0]:.2f}, {m[1]:.2f})')
                        pts[0] = a = m
                        px, py, th = self.pre_push_pose(a, b)
                        self.drive_to(px, py)
                        self.rotate_to(th)

                self.set_state(f'{color.upper()}_PUSH_{s}')
                self.push(a[0], a[1], b[0], b[1])
                self.set_state(f'{color.upper()}_BACKOFF_{s}')
                self.reverse(self.p['backoff_dist'])

            delivered.append(color)
            self.log(f'{color} cube pushed to its target zone')

        self.stop()
        self.set_state('DONE')
        self.log(f'Mission finished. Attempted: {delivered}. '
                 'See the referee output for confirmed deliveries.')


def main():
    rclpy.init()
    node = Mission()
    executor = MultiThreadedExecutor()
    executor.add_node(node)
    spin = threading.Thread(target=executor.spin, daemon=True)
    spin.start()
    try:
        node.run()
    except KeyboardInterrupt:
        pass
    finally:
        try:
            node.stop()
        except Exception:  # noqa: BLE001
            pass
        executor.shutdown()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
