"""Test referee: reports cube deliveries from Gazebo ground-truth poses.

Uses /world_poses (true model poses bridged from Gazebo). It is ONLY for
testing and for the video; the mission never reads it. The timer starts when
the mission publishes STARTED on /mission/state.
"""
import rclpy
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from std_msgs.msg import String
from tf2_msgs.msg import TFMessage

from pushing_mission import arena


class Referee(Node):

    def __init__(self):
        super().__init__('referee')
        self.time_limit = self.declare_parameter('mission_time_limit', 480.0).value
        self.start_ns = None
        self.delivered = {}          # color -> delivery time [s]
        self.inside = {c: False for c in arena.COLORS}
        self.cubes = {}
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.report_pub = self.create_publisher(String, '/referee/report', latched)
        self.create_subscription(String, '/mission/state', self.on_state, latched)
        self.create_subscription(TFMessage, '/world_poses', self.on_poses, 10)
        self.create_timer(5.0, self.report)

    def elapsed(self):
        if self.start_ns is None:
            return 0.0
        return (self.get_clock().now().nanoseconds - self.start_ns) * 1e-9

    def on_state(self, msg):
        if msg.data == 'STARTED' and self.start_ns is None:
            self.start_ns = self.get_clock().now().nanoseconds
            self.get_logger().info('Mission timer started (8 min limit)')

    def on_poses(self, msg):
        for tf in msg.transforms:
            name = tf.child_frame_id.split('/')[-1].split('::')[0]
            for color in arena.COLORS:
                if name == f'{color}_cube':
                    p = tf.transform.translation
                    self.cubes[color] = (p.x, p.y)
                    self.check(color)

    def check(self, color):
        inside = arena.is_delivered(color, self.cubes[color])
        if inside != self.inside[color]:
            self.inside[color] = inside
            x, y = self.cubes[color]
            if inside and color not in self.delivered and self.start_ns is not None \
                    and self.elapsed() <= self.time_limit:
                self.delivered[color] = self.elapsed()
                self.get_logger().info(
                    f'DELIVERED {color} cube at ({x:.2f}, {y:.2f}) after '
                    f'{self.delivered[color]:.1f} s')
            elif not inside and color in self.delivered:
                self.get_logger().warn(f'{color} cube left its target zone ({x:.2f}, {y:.2f})')
            self.report()

    def report(self):
        if not self.cubes:
            self.get_logger().warn('No /world_poses yet', throttle_duration_sec=30.0)
            return
        n = sum(1 for c in arena.COLORS if self.inside[c])
        parts = []
        for c in arena.COLORS:
            if c in self.cubes:
                x, y = self.cubes[c]
                parts.append(f'{c}=({x:.2f},{y:.2f}){" OK" if self.inside[c] else ""}')
        text = f't={self.elapsed():.1f}s delivered={n}/3 ' + ' '.join(parts)
        self.report_pub.publish(String(data=text))


def main(args=None):
    rclpy.init(args=args)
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
