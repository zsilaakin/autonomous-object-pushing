"""Referee: reports when each cube is FULLY inside its correctly coloured target zone.

Uses Gazebo ground-truth model poses (/world_poses, bridged from
/world/arena/dynamic_pose/info). It is only an observer for evidence in the
report/video; the robot's mission never reads it.
"""
import math

import rclpy
from rclpy.node import Node
from std_msgs.msg import String
from tf2_msgs.msg import TFMessage

TARGETS = {'red': (2.35, 1.2), 'green': (2.35, 0.0), 'blue': (2.35, -1.2)}
ZONE_HALF = 0.30
CUBE_HALF = 0.09
TIME_LIMIT = 480.0


def yaw_of(q):
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))


def fully_inside(x, y, yaw, tx, ty):
    for sx in (-1, 1):
        for sy in (-1, 1):
            cx = x + CUBE_HALF * (sx * math.cos(yaw) - sy * math.sin(yaw))
            cy = y + CUBE_HALF * (sx * math.sin(yaw) + sy * math.cos(yaw))
            if abs(cx - tx) > ZONE_HALF or abs(cy - ty) > ZONE_HALF:
                return False
    return True


class Referee(Node):

    def __init__(self):
        super().__init__('referee')
        self.t0 = None
        self.delivered = {}
        self.create_subscription(String, '/mission/state', self.on_state, 10)
        self.create_subscription(TFMessage, '/world_poses', self.on_poses, 10)
        self.create_timer(10.0, self.summary)
        self.get_logger().info('referee ready (waiting for mission STARTED)')

    def now_s(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def on_state(self, msg):
        if msg.data == 'STARTED' and self.t0 is None:
            self.t0 = self.now_s()
            self.get_logger().info('[REFEREE] timer started (8:00)')

    def on_poses(self, msg):
        if self.t0 is None:
            return
        t = self.now_s() - self.t0
        for tf in msg.transforms:
            name = tf.child_frame_id
            for color, (tx, ty) in TARGETS.items():
                if name != f'{color}_cube' or color in self.delivered:
                    continue
                p, q = tf.transform.translation, tf.transform.rotation
                if fully_inside(p.x, p.y, yaw_of(q), tx, ty):
                    self.delivered[color] = t
                    late = ' (AFTER the 8-minute limit)' if t > TIME_LIMIT else ''
                    self.get_logger().info(
                        f'[REFEREE] {color.upper()} cube DELIVERED at t = {t:.1f} s{late}')

    def summary(self):
        if self.t0 is None:
            return
        t = self.now_s() - self.t0
        ok = [c for c, tt in self.delivered.items() if tt <= TIME_LIMIT]
        last = max((self.delivered[c] for c in ok), default=None)
        last_s = f', last delivery at {last:.1f} s' if last is not None else ''
        self.get_logger().info(
            f'[REFEREE] t = {t:.0f} s  delivered: {len(ok)}/3 {sorted(ok)}{last_s}')


def main():
    rclpy.init()
    node = Referee()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
