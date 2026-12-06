"""Camera-based cube detection.

Segments red / green / blue blobs in HSV, rejects flat floor patches (target
zones) by bounding-box aspect ratio, and projects each blob centroid onto the
horizontal plane z = cube_center_height using the camera intrinsics and the
TF map -> camera_optical_link. Publishes:

  /cube_detections   std_msgs/String  JSON {"red": [x, y, area], ...} (map frame)
  /cube_markers      visualization_msgs/MarkerArray (for RViz)
  /cube_detector/debug_image  sensor_msgs/Image (annotated)
"""
import json
import math

import cv2
import numpy as np
import rclpy
from cv_bridge import CvBridge
from rclpy.duration import Duration
from rclpy.node import Node
from rclpy.time import Time
from sensor_msgs.msg import CameraInfo, Image
from std_msgs.msg import String
from tf2_ros import Buffer, TransformException, TransformListener
from visualization_msgs.msg import Marker, MarkerArray

COLORS = ('red', 'green', 'blue')
RGB = {'red': (1.0, 0.1, 0.1), 'green': (0.1, 0.9, 0.1), 'blue': (0.1, 0.3, 1.0)}
BGR = {'red': (0, 0, 255), 'green': (0, 200, 0), 'blue': (255, 80, 0)}
TARGETS = {'red': (2.35, 1.2), 'green': (2.35, 0.0), 'blue': (2.35, -1.2)}


def quat_to_rot(q):
    x, y, z, w = q.x, q.y, q.z, q.w
    return np.array([
        [1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
        [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
        [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)],
    ])


class CubeDetector(Node):

    def __init__(self):
        super().__init__('cube_detector')
        p = self.declare_parameter
        p('image_topic', '/camera/image_raw')
        p('camera_info_topic', '/camera/camera_info')
        p('target_frame', 'map')
        p('ground_z', -0.05)
        p('cube_center_height', 0.09)
        p('cube_half', 0.09)
        p('min_area', 60)
        p('min_aspect', 0.45)
        p('max_aspect', 2.2)
        p('red1_low', [0, 120, 60])
        p('red1_high', [10, 255, 255])
        p('red2_low', [170, 120, 60])
        p('red2_high', [179, 255, 255])
        p('green_low', [45, 120, 60])
        p('green_high', [85, 255, 255])
        p('blue_low', [100, 120, 60])
        p('blue_high', [130, 255, 255])

        g = lambda n: self.get_parameter(n).value  # noqa: E731
        self.frame = g('target_frame')
        # base_link sits on the wheel axle, so the floor is at z = ground_z in the
        # (2D) map/odom frames; the projection plane is the cube-centre height.
        self.z_plane = float(g('ground_z')) + float(g('cube_center_height'))
        self.half = float(g('cube_half'))
        self.min_area = int(g('min_area'))
        self.min_aspect = float(g('min_aspect'))
        self.max_aspect = float(g('max_aspect'))
        arr = lambda n: np.array(g(n), dtype=np.uint8)  # noqa: E731
        self.ranges = {
            'red': [(arr('red1_low'), arr('red1_high')), (arr('red2_low'), arr('red2_high'))],
            'green': [(arr('green_low'), arr('green_high'))],
            'blue': [(arr('blue_low'), arr('blue_high'))],
        }

        self.bridge = CvBridge()
        self.K = None
        self.cam_frame = None
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)

        self.create_subscription(CameraInfo, g('camera_info_topic'), self.on_info, 10)
        self.create_subscription(Image, g('image_topic'), self.on_image, 5)
        self.pub = self.create_publisher(String, '/cube_detections', 10)
        self.pub_markers = self.create_publisher(MarkerArray, '/cube_markers', 10)
        self.pub_debug = self.create_publisher(Image, '/cube_detector/debug_image', 5)
        self.kernel = np.ones((5, 5), np.uint8)
        self.get_logger().info('cube_detector ready')

    def on_info(self, msg):
        self.K = np.array(msg.k, dtype=float).reshape(3, 3)

    def pixel_to_map(self, u, v, stamp):
        """Intersect the camera ray through (u, v) with the plane z = z_plane."""
        try:
            tf = self.tf_buffer.lookup_transform(
                self.frame, 'camera_optical_link', stamp, timeout=Duration(seconds=0.05))
        except TransformException:
            try:
                tf = self.tf_buffer.lookup_transform(self.frame, 'camera_optical_link', Time())
            except TransformException:
                return None
        fx, fy, cx, cy = self.K[0, 0], self.K[1, 1], self.K[0, 2], self.K[1, 2]
        ray_cam = np.array([(u - cx) / fx, (v - cy) / fy, 1.0])
        R = quat_to_rot(tf.transform.rotation)
        o = np.array([tf.transform.translation.x, tf.transform.translation.y,
                      tf.transform.translation.z])
        d = R @ ray_cam
        if abs(d[2]) < 1e-6:
            return None
        t = (self.z_plane - o[2]) / d[2]
        if t <= 0:
            return None
        p = o + t * d
        # The blob centroid is on the visible face; step half a cube further along the ray.
        h = math.hypot(d[0], d[1])
        if h > 1e-6:
            p[0] += self.half * d[0] / h
            p[1] += self.half * d[1] / h
        return float(p[0]), float(p[1])

    def on_image(self, msg):
        if self.K is None:
            return
        img = self.bridge.imgmsg_to_cv2(msg, desired_encoding='bgr8')
        hsv = cv2.cvtColor(img, cv2.COLOR_BGR2HSV)
        stamp = Time.from_msg(msg.header.stamp)
        result = {}
        debug = img.copy()

        for color in COLORS:
            mask = None
            for lo, hi in self.ranges[color]:
                m = cv2.inRange(hsv, lo, hi)
                mask = m if mask is None else cv2.bitwise_or(mask, m)
            mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, self.kernel)
            contours, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
            best = None
            for c in contours:
                area = cv2.contourArea(c)
                if area < self.min_area:
                    continue
                x, y, w, h = cv2.boundingRect(c)
                aspect = h / float(max(w, 1))
                if not (self.min_aspect <= aspect <= self.max_aspect):
                    continue  # flat floor patch (target zone) or noise
                if best is None or area > best[0]:
                    best = (area, x, y, w, h)
            if best is None:
                continue
            area, x, y, w, h = best
            u, v = x + w / 2.0, y + h / 2.0
            pos = self.pixel_to_map(u, v, stamp)
            if pos is None:
                continue
            px, py = pos
            if not (-2.95 < px < 2.95 and -1.95 < py < 1.95):
                continue
            tx, ty = TARGETS[color]
            if abs(px - tx) < 0.30 and abs(py - ty) < 0.30:
                continue  # already delivered cube - ignore for the mission
            result[color] = [round(px, 3), round(py, 3), int(area)]
            cv2.rectangle(debug, (x, y), (x + w, y + h), BGR[color], 2)
            cv2.putText(debug, f'{color} ({px:.2f},{py:.2f})', (x, max(12, y - 6)),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.5, BGR[color], 1)

        self.pub.publish(String(data=json.dumps(result)))
        self.publish_markers(result, msg.header.stamp)
        dbg = self.bridge.cv2_to_imgmsg(debug, encoding='bgr8')
        dbg.header = msg.header
        self.pub_debug.publish(dbg)

    def publish_markers(self, result, stamp):
        arr = MarkerArray()
        for i, color in enumerate(COLORS):
            m = Marker()
            m.header.frame_id = self.frame
            m.header.stamp = stamp
            m.ns = 'cubes'
            m.id = i
            if color not in result:
                m.action = Marker.DELETE
            else:
                m.type = Marker.CUBE
                m.action = Marker.ADD
                m.pose.position.x, m.pose.position.y = result[color][0], result[color][1]
                m.pose.position.z = self.z_plane
                m.pose.orientation.w = 1.0
                m.scale.x = m.scale.y = m.scale.z = 2 * self.half
                m.color.r, m.color.g, m.color.b = RGB[color]
                m.color.a = 0.6
                m.lifetime = Duration(seconds=0.5).to_msg()
            arr.markers.append(m)
        self.pub_markers.publish(arr)


def main():
    rclpy.init()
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
