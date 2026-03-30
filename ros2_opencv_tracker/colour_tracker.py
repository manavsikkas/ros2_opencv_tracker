"""
Real-time colour tracking node using OpenCV.

Subscribes to colour and depth camera topics, detects objects by HSV colour
range, computes bounding box + centroid, estimates depth, and publishes
the tracked object's 3D position. Synchronized using message_filters.
"""

import cv2
import math
import rclpy
import message_filters
from rclpy.node import Node
from sensor_msgs.msg import Image
from geometry_msgs.msg import PointStamped
from cv_bridge import CvBridge


class ColourTracker(Node):
    def __init__(self):
        super().__init__('colour_tracker')

        self.declare_parameter('colour_topic', '/intel_realsense_r200_depth/image_raw')
        self.declare_parameter('depth_topic', '/intel_realsense_r200_depth/depth/image_raw')
        self.declare_parameter('h_min', 100)
        self.declare_parameter('s_min', 150)
        self.declare_parameter('v_min', 50)
        self.declare_parameter('h_max', 130)
        self.declare_parameter('s_max', 255)
        self.declare_parameter('v_max', 255)
        self.declare_parameter('min_area', 500)
        self.declare_parameter('show_debug', True)

        self.colour_topic = self.get_parameter('colour_topic').value
        self.depth_topic = self.get_parameter('depth_topic').value
        self.hsv_lower = (
            self.get_parameter('h_min').value,
            self.get_parameter('s_min').value,
            self.get_parameter('v_min').value,
        )
        self.hsv_upper = (
            self.get_parameter('h_max').value,
            self.get_parameter('s_max').value,
            self.get_parameter('v_max').value,
        )
        self.min_area = self.get_parameter('min_area').value
        self.show_debug = self.get_parameter('show_debug').value

        self.bridge = CvBridge()

        # Synchronized colour + depth subscribers
        colour_sub = message_filters.Subscriber(self, Image, self.colour_topic)
        depth_sub = message_filters.Subscriber(self, Image, self.depth_topic)
        self.sync = message_filters.ApproximateTimeSynchronizer(
            [colour_sub, depth_sub], queue_size=10, slop=0.1)
        self.sync.registerCallback(self.camera_callback)

        # Also support colour-only mode (no depth camera)
        self.colour_only_sub = self.create_subscription(
            Image, self.colour_topic, self.colour_only_callback, 10)

        self.position_pub = self.create_publisher(PointStamped, '/tracker/position', 10)
        self.debug_pub = self.create_publisher(Image, '/tracker/debug_image', 10)

        self.has_depth = False
        self.get_logger().info(
            f'Colour tracker started (HSV: {self.hsv_lower} - {self.hsv_upper})')

    def detect_object(self, colour_image):
        """Detect the largest object matching the HSV range.
        Returns (cx, cy, x, y, w, h) or None if not found."""
        hsv = cv2.cvtColor(colour_image, cv2.COLOR_BGR2HSV)
        mask = cv2.inRange(hsv, self.hsv_lower, self.hsv_upper)
        mask = cv2.erode(mask, None, iterations=2)
        mask = cv2.dilate(mask, None, iterations=2)

        contours, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
        if not contours:
            return None

        largest = max(contours, key=cv2.contourArea)
        area = cv2.contourArea(largest)
        if area < self.min_area:
            return None

        x, y, w, h = cv2.boundingRect(largest)
        M = cv2.moments(largest)
        if M['m00'] == 0:
            return None

        cx = int(M['m10'] / M['m00'])
        cy = int(M['m01'] / M['m00'])
        return cx, cy, x, y, w, h

    def camera_callback(self, colour_msg, depth_msg):
        """Synchronized colour + depth callback."""
        self.has_depth = True
        colour_image = self.bridge.imgmsg_to_cv2(colour_msg, 'bgr8')
        depth_image = self.bridge.imgmsg_to_cv2(depth_msg, 'passthrough')

        detection = self.detect_object(colour_image)
        if detection is None:
            self.publish_debug(colour_image)
            return

        cx, cy, x, y, w, h = detection
        depth = float(depth_image[cy, cx])
        if math.isnan(depth) or math.isinf(depth):
            depth = 0.0

        # Publish 3D position (camera frame)
        pos = PointStamped()
        pos.header.stamp = self.get_clock().now().to_msg()
        pos.header.frame_id = 'camera_link'
        pos.point.x = depth
        pos.point.y = float(cx - colour_image.shape[1] / 2) * depth / 500.0
        pos.point.z = float(cy - colour_image.shape[0] / 2) * depth / 500.0
        self.position_pub.publish(pos)

        self.annotate_and_publish(colour_image, cx, cy, x, y, w, h, depth)

    def colour_only_callback(self, colour_msg):
        """Fallback: colour-only tracking when no depth camera."""
        if self.has_depth:
            return  # synchronized callback is handling it

        colour_image = self.bridge.imgmsg_to_cv2(colour_msg, 'bgr8')
        detection = self.detect_object(colour_image)
        if detection is None:
            self.publish_debug(colour_image)
            return

        cx, cy, x, y, w, h = detection

        pos = PointStamped()
        pos.header.stamp = self.get_clock().now().to_msg()
        pos.header.frame_id = 'camera_link'
        pos.point.x = 0.0  # no depth available
        pos.point.y = float(cx - colour_image.shape[1] / 2)
        pos.point.z = float(cy - colour_image.shape[0] / 2)
        self.position_pub.publish(pos)

        self.annotate_and_publish(colour_image, cx, cy, x, y, w, h, None)

    def annotate_and_publish(self, image, cx, cy, x, y, w, h, depth):
        cv2.rectangle(image, (x, y), (x + w, y + h), (0, 255, 0), 2)
        cv2.circle(image, (cx, cy), 5, (0, 0, 255), -1)

        label = f'({cx}, {cy})'
        if depth is not None:
            label += f' d={depth:.2f}m'
        cv2.putText(image, label, (x, y - 10),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 255, 0), 2)

        self.publish_debug(image)
        self.get_logger().info(f'Tracking: centroid=({cx},{cy}) depth={depth}')

    def publish_debug(self, image):
        debug_msg = self.bridge.cv2_to_imgmsg(image, 'bgr8')
        self.debug_pub.publish(debug_msg)


def main(args=None):
    rclpy.init(args=args)
    rclpy.spin(ColourTracker())
    rclpy.shutdown()


if __name__ == '__main__':
    main()
