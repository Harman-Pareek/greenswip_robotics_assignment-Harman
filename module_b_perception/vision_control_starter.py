#!/usr/bin/env python3
import os
import csv
import time
import cv2
import numpy as np
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist
from std_msgs.msg import Bool
from ament_index_python.packages import get_package_share_directory


class VisionControlNode(Node):
    def __init__(self):
        super().__init__('vision_control_node')
        self.declare_parameter('video_path', 'sample_path.mp4')
        self.declare_parameter('max_linear_vel', 0.5)
        self.declare_parameter('max_angular_vel', 0.8)

        self.max_lin = self.get_parameter('max_linear_vel').value
        self.max_ang = self.get_parameter('max_angular_vel').value

        self.cmd_pub = self.create_publisher(Twist, '/cmd_vel', 10)
        self.override_sub = self.create_subscription(
            Bool, '/manual_override', self.override_callback, 10
        )

        # Setup CSV file
        self.start_time = time.time()
        self.log_file = open('cmd_vel_log.csv', 'w', newline='')
        self.csv_writer = csv.writer(self.log_file)
        self.csv_writer.writerow([
            'timestamp', 'event', 'cx', 'pixel_error',
            'green_area_px', 'green_ratio', 'turn_factor',
            'dist_factor', 'linear_x', 'angular_z',
            'manual_override', 'watchdog_triggered'
        ])

        # Load sample_path.mp4 (works both locally and with ros2 run)
        video_path = self.get_parameter('video_path').value
        if not os.path.exists(video_path):
            share_dir = get_package_share_directory('greenswip_robotics')
            video_path = os.path.join(share_dir, 'media', video_path)

        self.cap = cv2.VideoCapture(video_path)

        # Safety states
        self.manual_override = False
        self.watchdog_triggered = False
        self.last_frame_time = self.get_clock().now()

        # Timers: 30 Hz for video frames, 10 Hz for 0.5s safety watchdog
        self.timer = self.create_timer(1.0 / 30.0, self.process_frame)
        self.watchdog_timer = self.create_timer(0.1, self.check_watchdog)

    def override_callback(self, msg):
        self.manual_override = msg.data
        if self.manual_override:
            self.get_logger().warn('Manual override ON - Stopping vehicle')
            self.cmd_pub.publish(Twist())
        else:
            self.get_logger().info('Manual override OFF - Resuming tracking')

    def check_watchdog(self):
        time_diff = (self.get_clock().now() - self.last_frame_time).nanoseconds / 1e9
        if time_diff > 0.5:
            self.cmd_pub.publish(Twist())
            if not self.watchdog_triggered:
                self.get_logger().warn('Watchdog triggered - No frames for 0.5s, stopping')
                self.watchdog_triggered = True

    def process_frame(self):
        ret, frame = self.cap.read()

        if not ret:
            if not self.watchdog_triggered:
                   self.get_logger().warn('Video ended or frame unavailable')

                   self.timer.cancel()
                   return

        # Reset watchdog timer whenever a frame arrives
        self.last_frame_time = self.get_clock().now()
        self.watchdog_triggered = False

        # Stay stopped if manual override is True
        if self.manual_override:
            self.cmd_pub.publish(Twist())
            return

        h, w, _ = frame.shape
        hsv = cv2.cvtColor(frame, cv2.COLOR_BGR2HSV)
        mask = cv2.inRange(hsv, np.array([35, 60, 60]), np.array([85, 255, 255]))

        moments = cv2.moments(mask)
        cmd = Twist()

        # Default values so CSV logging never crashes if target is missing
        event = 'target_lost'
        cx = 0
        pixel_error = 0
        green_area_px = 0.0
        green_ratio = 0.0
        turn_factor = 0.0
        dist_factor = 0.0

        if moments['m00'] > 500:
            event = 'tracking'
            cx = int(moments['m10'] / moments['m00'])
            pixel_error = cx - (w // 2)

            # 1. Deadband (15 px) to prevent steering jitter near center
            if abs(pixel_error) < 15:
                error_norm = 0.0
            else:
                error_norm = pixel_error / (w / 2.0)

            # 2. Angular velocity within max limit
            raw_angular = -1.0 * error_norm
            cmd.angular.z = max(-self.max_ang, min(self.max_ang, raw_angular))

            # 3. Slow down during sharp turns
            turn_factor = max(0.2, 1.0 - 0.7 * abs(error_norm))

            # 4. Slow down when target gets closer (Z-axis area grows)
            green_area_px = moments['m00'] / 255.0
            green_ratio = green_area_px / (w * h)

            if green_ratio <= 0.015:
                dist_factor = 1.0
            elif green_ratio >= 0.050:
                dist_factor = 0.0
            else:
                dist_factor = 1.0 - ((green_ratio - 0.015) / (0.050 - 0.015))

            raw_linear = self.max_lin * turn_factor * dist_factor
            cmd.linear.x = max(0.0, min(self.max_lin, raw_linear))

        self.cmd_pub.publish(cmd)

        # Save row to CSV file
        timestamp = round(time.time() - self.start_time, 3)
        self.csv_writer.writerow([
            timestamp, event, cx, pixel_error,
            round(green_area_px, 1), round(green_ratio, 4),
            round(turn_factor, 2), round(dist_factor, 2),
            round(cmd.linear.x, 3), round(cmd.angular.z, 3),
            self.manual_override, self.watchdog_triggered
        ])
        self.log_file.flush()


def main():
    rclpy.init()
    node = VisionControlNode()
    rclpy.spin(node)
    node.cap.release()
    node.log_file.close()
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()