"""Camera cube detector.

Subscribes:  /camera/image_raw, /camera/camera_info
Publishes:   /cubes/<color>          geometry_msgs/PointStamped (map frame)
             /cubes/markers          visualization_msgs/MarkerArray (RViz)
             /cube_detector/image    sensor_msgs/Image (debug overlay)

The cube centre is found by projecting the lower edge of each colour blob
onto the floor using the camera intrinsics and the TF map -> camera frame.
"""
import cv2
from cv_bridge import CvBridge
from geometry_msgs.msg import PointStamped
import numpy as np
import rclpy
from rclpy.duration import Duration
from rclpy.node import Node
from rclpy.time import Time
from sensor_msgs.msg import CameraInfo, Image
from tf2_ros import Buffer, TransformException, TransformListener
from visualization_msgs.msg import Marker, MarkerArray

from pushing_mission.color_detection import (cube_center_from_blob, detect_cubes,
                                             quaternion_to_matrix)

DRAW_BGR = {'red': (0, 0, 255), 'green': (0, 200, 0), 'blue': (255, 80, 0)}
MARKER_RGB = {'red': (1.0, 0.0, 0.0), 'green': (0.0, 0.8, 0.0), 'blue': (0.0, 0.2, 1.0)}


class CubeDetector(Node):

    def __init__(self):
        super().__init__('cube_detector')
        self.target_frame = self.declare_parameter('target_frame', 'map').value
        self.ground_z = self.declare_parameter('ground_z', -0.05).value
        self.min_area = self.declare_parameter('min_area', 60).value
        self.publish_debug = self.declare_parameter('publish_debug_image', True).value

        self.bridge = CvBridge()
        self.K = None
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)

        self.point_pubs = {c: self.create_publisher(PointStamped, f'/cubes/{c}', 10)
                           for c in DRAW_BGR}
        self.marker_pub = self.create_publisher(MarkerArray, '/cubes/markers', 10)
        self.debug_pub = self.create_publisher(Image, '/cube_detector/image', 2)
        self.create_subscription(CameraInfo, '/camera/camera_info', self.on_info, 10)
        self.create_subscription(Image, '/camera/image_raw', self.on_image, 2)
        self.get_logger().info('Cube detector ready, waiting for camera images')

    def on_info(self, msg):
        self.K = np.array(msg.k, dtype=float).reshape(3, 3)

    def lookup_camera(self, frame, stamp):
        try:
            tf = self.tf_buffer.lookup_transform(
                self.target_frame, frame, Time.from_msg(stamp),
                timeout=Duration(seconds=0.05))
        except TransformException:
            try:
                tf = self.tf_buffer.lookup_transform(self.target_frame, frame, Time())
            except TransformException as exc:
                self.get_logger().warn(f'No TF {self.target_frame} -> {frame}: {exc}',
                                       throttle_duration_sec=5.0)
                return None
        q = tf.transform.rotation
        p = tf.transform.translation
        return quaternion_to_matrix(q.x, q.y, q.z, q.w), np.array([p.x, p.y, p.z])

    def on_image(self, msg):
        if self.K is None:
            return
        bgr = self.bridge.imgmsg_to_cv2(msg, desired_encoding='bgr8')
        found = detect_cubes(bgr, self.min_area)
        pose = self.lookup_camera(msg.header.frame_id, msg.header.stamp) if found else None
        markers = MarkerArray()
        for color, blob in found.items():
            est = None
            # A blob cut by the image border (e.g. the cube in the pusher
            # pocket) has no visible floor contact, so it is not localised.
            if pose is not None and not blob['touches_border']:
                est = cube_center_from_blob(blob, self.K, pose[0], pose[1], self.ground_z)
            if est is not None:
                pt = PointStamped()
                pt.header.stamp = msg.header.stamp
                pt.header.frame_id = self.target_frame
                pt.point.x, pt.point.y = est
                pt.point.z = self.ground_z + 0.09
                self.point_pubs[color].publish(pt)
                markers.markers.append(self.make_marker(color, pt))
            if self.publish_debug:
                x, y, w, h = blob['bbox']
                cv2.rectangle(bgr, (x, y), (x + w, y + h), DRAW_BGR[color], 2)
                label = color if est is None else f'{color} ({est[0]:.2f}, {est[1]:.2f})'
                cv2.putText(bgr, label, (x, max(12, y - 5)), cv2.FONT_HERSHEY_SIMPLEX,
                            0.5, DRAW_BGR[color], 2)
        if markers.markers:
            self.marker_pub.publish(markers)
        if self.publish_debug:
            out = self.bridge.cv2_to_imgmsg(bgr, encoding='bgr8')
            out.header = msg.header
            self.debug_pub.publish(out)

    def make_marker(self, color, pt):
        m = Marker()
        m.header = pt.header
        m.ns = 'detected_cubes'
        m.id = list(MARKER_RGB).index(color)
        m.type = Marker.CUBE
        m.action = Marker.ADD
        m.pose.position = pt.point
        m.pose.orientation.w = 1.0
        m.scale.x = m.scale.y = m.scale.z = 0.18
        m.color.r, m.color.g, m.color.b = MARKER_RGB[color]
        m.color.a = 0.6
        m.lifetime = Duration(seconds=0.5).to_msg()
        return m


def main(args=None):
    rclpy.init(args=args)
    node = CubeDetector()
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
