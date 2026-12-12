"""Autonomous cube-pushing mission (state machine).

For each cube (order: green, red, blue):

  NAVIGATE  Nav2 NavigateThroughPoses: via points + observation pose
            0.8 m behind the cube, facing the first push direction.
  ALIGN     short, precise turn-drive-turn move to the observation pose
            (Nav2's goal tolerance is 0.25 m, too coarse for pushing).
  DETECT    collect camera detections (/cubes/<color>) for a moment and
            take the median as the cube position. If it differs from the
            plan, the push path is re-anchored and ALIGN/DETECT run again.
  PUSH      slow approach + push: the point 0.31 m in front of base_link
            (cube centre when the pusher touches it) follows the push path
            through both wall gaps into the target zone.
  BACK_OFF  reverse 0.35 m so the cube is released inside the zone.

Then DONE. The robot pose comes from TF map -> base_link (AMCL).
"""
from collections import deque
import math
import statistics
import threading
import time

from geometry_msgs.msg import PointStamped, PoseStamped, Twist
from nav2_simple_commander.robot_navigator import BasicNavigator, TaskResult
from nav_msgs.msg import Path
import rclpy
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import DurabilityPolicy, QoSProfile
from rclpy.time import Time
from std_msgs.msg import String
from tf2_ros import Buffer, TransformException, TransformListener

from pushing_mission import arena
from pushing_mission.push_controller import goto_pose_command, PushFollower


def yaw_to_quaternion(yaw):
    return 0.0, 0.0, math.sin(yaw / 2.0), math.cos(yaw / 2.0)


class MissionNode(Node):

    def __init__(self):
        super().__init__('mission')
        p = self.declare_parameter
        self.order = list(p('order', list(arena.MISSION_ORDER)).value)
        self.push_speed = p('push_speed', 0.20).value
        self.approach_speed = p('approach_speed', 0.12).value
        self.lookahead = p('lookahead', 0.30).value
        self.max_push_w = p('max_push_angular', 0.8).value
        self.observe_time = p('observe_time', 1.5).value
        self.detection_gate = p('detection_gate', 0.40).value
        self.replan_threshold = p('replan_threshold', 0.04).value
        self.backoff_dist = p('backoff_distance', 0.35).value
        self.backoff_speed = p('backoff_speed', 0.25).value
        self.align_max_v = p('align_max_linear', 0.15).value
        self.align_max_w = p('align_max_angular', 0.9).value
        self.align_settle = p('align_settle_time', 0.3).value
        self.observe_settle = p('observe_settle_time', 0.2).value
        self.nav_timeout = p('nav_timeout', 240.0).value
        self.push_timeout = p('push_timeout', 300.0).value
        self.time_limit = p('mission_time_limit', 480.0).value
        self.rate_hz = p('control_rate', 20.0).value
        self.set_initial_pose = p('set_initial_pose', True).value

        self.cmd_pub = self.create_publisher(Twist, '/cmd_vel', 10)
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.state_pub = self.create_publisher(String, '/mission/state', latched)
        self.path_pub = self.create_publisher(Path, '/mission/push_path', latched)
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)

        self.lock = threading.Lock()
        self.detections = {c: deque(maxlen=100) for c in arena.COLORS}
        for color in arena.COLORS:
            self.create_subscription(
                PointStamped, f'/cubes/{color}',
                lambda msg, c=color: self.on_detection(c, msg), 10)
        self.start_time = None

    # ------------------------------------------------------------ helpers
    def on_detection(self, color, msg):
        with self.lock:
            self.detections[color].append(
                (Time.from_msg(msg.header.stamp).nanoseconds, msg.point.x, msg.point.y))

    def now_ns(self):
        return self.get_clock().now().nanoseconds

    def elapsed(self):
        return 0.0 if self.start_time is None else (self.now_ns() - self.start_time) * 1e-9

    def set_state(self, text):
        self.get_logger().info(f'[{self.elapsed():6.1f} s] {text}')
        self.state_pub.publish(String(data=text))

    def robot_pose(self):
        try:
            tf = self.tf_buffer.lookup_transform('map', 'base_link', Time())
        except TransformException:
            return None
        q = tf.transform.rotation
        yaw = math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))
        return tf.transform.translation.x, tf.transform.translation.y, yaw

    def wait_pose(self, timeout=10.0):
        end = time.monotonic() + timeout
        while time.monotonic() < end:
            pose = self.robot_pose()
            if pose is not None:
                return pose
            time.sleep(0.1)
        raise RuntimeError('No TF map -> base_link (is Nav2/AMCL running?)')

    def send_cmd(self, v=0.0, w=0.0):
        msg = Twist()
        msg.linear.x = float(v)
        msg.angular.z = float(w)
        self.cmd_pub.publish(msg)

    def stop(self):
        for _ in range(3):
            self.send_cmd()
            time.sleep(0.02)

    def pose_stamped(self, x, y, yaw):
        ps = PoseStamped()
        ps.header.frame_id = 'map'
        ps.header.stamp = self.get_clock().now().to_msg()
        ps.pose.position.x = float(x)
        ps.pose.position.y = float(y)
        qx, qy, qz, qw = yaw_to_quaternion(yaw)
        ps.pose.orientation.z = qz
        ps.pose.orientation.w = qw
        return ps

    def publish_path(self, points):
        path = Path()
        path.header.frame_id = 'map'
        path.header.stamp = self.get_clock().now().to_msg()
        for (x0, y0), (x1, y1) in zip(points, list(points[1:]) + [points[-1]]):
            yaw = math.atan2(y1 - y0, x1 - x0) if (x1, y1) != (x0, y0) else 0.0
            path.poses.append(self.pose_stamped(x0, y0, yaw))
        self.path_pub.publish(path)

    def time_left(self):
        return self.time_limit - self.elapsed()

    # ------------------------------------------------------------ behaviours
    def navigate(self, navigator, vias, goal):
        points = list(vias) + [goal[:2]]
        poses = []
        for i, (x, y) in enumerate(points[:-1]):
            nx, ny = points[i + 1]
            poses.append(self.pose_stamped(x, y, math.atan2(ny - y, nx - x)))
        poses.append(self.pose_stamped(*goal))
        for attempt in range(2):
            if attempt == 0 and len(poses) > 1:
                ok = navigator.goThroughPoses(poses)
            else:
                ok = navigator.goToPose(poses[-1])
            if not ok:
                continue
            start = time.monotonic()
            while not navigator.isTaskComplete():
                if time.monotonic() - start > self.nav_timeout or self.time_left() < 0:
                    navigator.cancelTask()
                    break
            if navigator.getResult() == TaskResult.SUCCEEDED:
                return True
            self.get_logger().warn('Nav2 did not reach the goal, retrying with goToPose')
        return False

    def align(self, goal, timeout=60.0):
        # Let Nav2's velocity smoother finish its last (zero) command first.
        time.sleep(self.align_settle)
        start = time.monotonic()
        while time.monotonic() - start < timeout:
            pose = self.robot_pose()
            if pose is not None:
                v, w, done = goto_pose_command(*pose, *goal, max_v=self.align_max_v,
                                               max_w=self.align_max_w)
                if done:
                    break
                self.send_cmd(v, w)
            time.sleep(1.0 / self.rate_hz)
        self.stop()

    def observe(self, color, expected):
        """Median of fresh camera detections near the expected position."""
        time.sleep(self.observe_settle)  # let the robot settle
        t0 = self.now_ns()
        time.sleep(self.observe_time)
        with self.lock:
            pts = [(x, y) for stamp, x, y in self.detections[color] if stamp >= t0]
        pts = [p for p in pts
               if math.hypot(p[0] - expected[0], p[1] - expected[1]) < self.detection_gate]
        if len(pts) < 3:
            return None
        return statistics.median(p[0] for p in pts), statistics.median(p[1] for p in pts)

    def push(self, path, timeout):
        x, y, yaw = self.wait_pose()
        follower = PushFollower(
            [(x + arena.PUSH_OFFSET * math.cos(yaw), y + arena.PUSH_OFFSET * math.sin(yaw))]
            + path, offset=arena.PUSH_OFFSET, speed=self.push_speed,
            lookahead=self.lookahead, max_w=self.max_push_w)
        approach_len = follower._cum[1]
        start = time.monotonic()
        done = False
        while not done and time.monotonic() - start < timeout and self.time_left() > 0:
            pose = self.robot_pose()
            if pose is not None:
                # Touch the cube gently, then push at push speed.
                follower.speed = (self.approach_speed if follower.progress < approach_len
                                  else self.push_speed)
                v, w, done = follower.command(*pose)
                if not done:
                    self.send_cmd(v, w)
            time.sleep(1.0 / self.rate_hz)
        self.stop()
        return done

    def back_off(self):
        start_pose = self.wait_pose()
        t0 = time.monotonic()
        while time.monotonic() - t0 < 15.0:
            pose = self.robot_pose()
            if pose is not None and math.hypot(pose[0] - start_pose[0],
                                               pose[1] - start_pose[1]) >= self.backoff_dist:
                break
            self.send_cmd(-self.backoff_speed, 0.0)
            time.sleep(1.0 / self.rate_hz)
        self.stop()

    # ------------------------------------------------------------ mission
    def run_cube(self, navigator, color):
        plan = arena.PUSH_PATHS[color]
        cube = arena.CUBE_START[color]
        obs = arena.observation_pose(cube, plan)

        self.set_state(f'{color}: NAVIGATE to observation pose '
                       f'({obs[0]:.2f}, {obs[1]:.2f})')
        if not self.navigate(navigator, arena.NAV_VIAS[color], obs):
            self.get_logger().warn(f'{color}: navigation failed, trying to align anyway')

        path = arena.shifted_path(plan, cube)
        for attempt in range(2):
            self.set_state(f'{color}: ALIGN')
            self.align(obs)
            self.set_state(f'{color}: DETECT')
            seen = self.observe(color, cube)
            if seen is None:
                self.get_logger().warn(f'{color}: cube not seen by the camera, using '
                                       f'planned position {cube}')
                break
            self.get_logger().info(f'{color}: cube detected at ({seen[0]:.3f}, {seen[1]:.3f})')
            offset = math.hypot(seen[0] - cube[0], seen[1] - cube[1])
            cube = seen
            path = arena.shifted_path(plan, cube)
            if offset < self.replan_threshold or attempt == 1:
                break
            obs = arena.observation_pose(cube, path)

        self.publish_path(path)
        self.set_state(f'{color}: PUSH to target {arena.TARGETS[color]}')
        if not self.push(path, self.push_timeout):
            self.get_logger().warn(f'{color}: push did not finish')
        self.set_state(f'{color}: BACK_OFF')
        self.back_off()
        self.set_state(f'{color}: FINISHED')

    def run(self, navigator):
        if self.set_initial_pose:
            navigator.setInitialPose(self.pose_stamped(*arena.START_POSE))
        navigator.waitUntilNav2Active()
        self.wait_pose(30.0)
        self.start_time = self.now_ns()
        self.set_state('STARTED')
        for color in self.order:
            if self.time_left() <= 0:
                self.get_logger().warn('Mission time limit reached')
                break
            self.run_cube(navigator, color)
        self.stop()
        self.set_state(f'DONE in {self.elapsed():.1f} s')


def main(args=None):
    rclpy.init(args=args)
    node = MissionNode()
    navigator = BasicNavigator()
    navigator.set_parameters([Parameter('use_sim_time', Parameter.Type.BOOL,
                                        node.get_parameter('use_sim_time').value)])
    executor = MultiThreadedExecutor()
    executor.add_node(node)
    spin_thread = threading.Thread(target=executor.spin, daemon=True)
    spin_thread.start()
    try:
        node.run(navigator)
    except KeyboardInterrupt:
        pass
    finally:
        node.stop()
        executor.shutdown()
        navigator.destroy_node()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
