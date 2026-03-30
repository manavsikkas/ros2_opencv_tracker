"""
Autonomous coloured pillar counter.

Detects and counts green and blue pillars during SLAM exploration.
Uses HSV colour filtering on the camera feed, depth estimation for
world position, and robot odometry to avoid double-counting.
Each colour is tracked independently.
"""

import math
import cv2
import rclpy
import message_filters
from rclpy.node import Node
from sensor_msgs.msg import Image
from nav_msgs.msg import Odometry
from std_msgs.msg import String
from cv_bridge import CvBridge

COLOURS = {
    'green': {'lower': (35, 100, 50), 'upper': (85, 255, 255), 'bgr': (0, 255, 0)},
    'blue':  {'lower': (100, 150, 50), 'upper': (130, 255, 255), 'bgr': (255, 0, 0)},
}


class PillarCounter(Node):
    def __init__(self):
        super().__init__('pillar_counter')

        self.declare_parameter('colour_topic', '/intel_realsense_r200_depth/image_raw')
        self.declare_parameter('depth_topic', '/intel_realsense_r200_depth/depth/image_raw')
        self.declare_parameter('min_area', 300)
        self.declare_parameter('unique_distance', 1.0)

        self.colour_topic = self.get_parameter('colour_topic').value
        self.depth_topic = self.get_parameter('depth_topic').value
        self.min_area = self.get_parameter('min_area').value
        self.unique_dist = self.get_parameter('unique_distance').value

        self.bridge = CvBridge()

        colour_sub = message_filters.Subscriber(self, Image, self.colour_topic)
        depth_sub = message_filters.Subscriber(self, Image, self.depth_topic)
        self.sync = message_filters.ApproximateTimeSynchronizer(
            [colour_sub, depth_sub], queue_size=10, slop=0.1)
        self.sync.registerCallback(self.camera_callback)

        # Fallback: colour-only if depth sync fails
        self.colour_only_sub = self.create_subscription(
            Image, self.colour_topic, self.colour_only_callback, 10)
        self.has_depth = False

        self.odom_sub = self.create_subscription(Odometry, '/odom', self.odom_callback, 10)

        self.summary_pub = self.create_publisher(String, '/pillar_counter/summary', 10)
        self.debug_pub = self.create_publisher(Image, '/pillar_counter/debug_image', 10)

        self.robot_x = 0.0
        self.robot_y = 0.0
        self.robot_yaw = 0.0
        self.pillars = {name: [] for name in COLOURS}  # {colour: [(x, y), ...]}

        self.get_logger().info('Pillar counter started — tracking green and blue pillars')

    def odom_callback(self, msg):
        self.robot_x = msg.pose.pose.position.x
        self.robot_y = msg.pose.pose.position.y
        q = msg.pose.pose.orientation
        self.robot_yaw = math.atan2(
            2.0 * (q.w * q.z + q.x * q.y),
            1.0 - 2.0 * (q.y * q.y + q.z * q.z))

    def detect_colour(self, hsv_image, lower, upper):
        """Detect objects of a specific HSV range. Returns list of (cx, cy, x, y, w, h)."""
        mask = cv2.inRange(hsv_image, lower, upper)
        mask = cv2.erode(mask, None, iterations=2)
        mask = cv2.dilate(mask, None, iterations=2)

        contours, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)

        results = []
        for c in contours:
            if cv2.contourArea(c) < self.min_area:
                continue
            M = cv2.moments(c)
            if M['m00'] == 0:
                continue
            cx = int(M['m10'] / M['m00'])
            cy = int(M['m01'] / M['m00'])
            x, y, w, h = cv2.boundingRect(c)
            results.append((cx, cy, x, y, w, h))
        return results

    def pixel_to_world(self, cx, depth, img_w):
        """Convert pixel + depth to world coordinates."""
        if depth <= 0 or math.isnan(depth) or math.isinf(depth):
            return None
        fov_h = math.radians(60)
        angle_offset = (cx - img_w / 2) / img_w * fov_h
        obj_angle = self.robot_yaw + angle_offset
        return (
            self.robot_x + depth * math.cos(obj_angle),
            self.robot_y + depth * math.sin(obj_angle),
        )

    def is_new(self, colour, wx, wy):
        for px, py in self.pillars[colour]:
            if math.hypot(wx - px, wy - py) < self.unique_dist:
                return False
        return True

    def colour_only_callback(self, colour_msg):
        """Fallback when depth sync isn't working."""
        if self.has_depth:
            return
        self.process_image(self.bridge.imgmsg_to_cv2(colour_msg, 'bgr8'), None)

    def camera_callback(self, colour_msg, depth_msg):
        self.has_depth = True
        colour_image = self.bridge.imgmsg_to_cv2(colour_msg, 'bgr8')
        depth_image = self.bridge.imgmsg_to_cv2(depth_msg, 'passthrough')
        self.process_image(colour_image, depth_image)

    def process_image(self, colour_image, depth_image):
        img_h, img_w = colour_image.shape[:2]
        hsv = cv2.cvtColor(colour_image, cv2.COLOR_BGR2HSV)

        for colour_name, cfg in COLOURS.items():
            detections = self.detect_colour(hsv, cfg['lower'], cfg['upper'])

            for cx, cy, x, y, w, h in detections:
                depth = 0.0
                if depth_image is not None:
                    depth = float(depth_image[cy, cx])
                world_pos = self.pixel_to_world(cx, depth if depth > 0 else 1.0, img_w)

                if world_pos and self.is_new(colour_name, *world_pos):
                    self.pillars[colour_name].append(world_pos)
                    self.get_logger().info(
                        f'{colour_name.upper()} pillar #{len(self.pillars[colour_name])} '
                        f'at ({world_pos[0]:.2f}, {world_pos[1]:.2f})')

                cv2.rectangle(colour_image, (x, y), (x + w, y + h), cfg['bgr'], 2)
                cv2.circle(colour_image, (cx, cy), 5, (0, 0, 255), -1)
                label = f'{colour_name} d={depth:.1f}m'
                cv2.putText(colour_image, label, (x, y - 10),
                            cv2.FONT_HERSHEY_SIMPLEX, 0.4, cfg['bgr'], 1)

        # Summary overlay
        y_offset = 30
        for colour_name, cfg in COLOURS.items():
            count = len(self.pillars[colour_name])
            text = f'{colour_name}: {count}'
            cv2.putText(colour_image, text, (10, y_offset),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.7, cfg['bgr'], 2)
            y_offset += 30

        total = sum(len(v) for v in self.pillars.values())
        cv2.putText(colour_image, f'Total: {total}', (10, y_offset),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.7, (255, 255, 255), 2)

        # Publish summary
        summary = String()
        parts = [f'{c}: {len(p)}' for c, p in self.pillars.items()]
        summary.data = f'Pillars — {", ".join(parts)}, total: {total}'
        self.summary_pub.publish(summary)

        self.debug_pub.publish(self.bridge.cv2_to_imgmsg(colour_image, 'bgr8'))


def main(args=None):
    rclpy.init(args=args)
    rclpy.spin(PillarCounter())
    rclpy.shutdown()


if __name__ == '__main__':
    main()
