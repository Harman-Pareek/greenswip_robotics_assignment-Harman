#!/usr/bin/env python3
import math
import time
import rclpy
from rclpy.node import Node
from std_msgs.msg import Bool
from geometry_msgs.msg import PoseStamped
from nav2_simple_commander.robot_navigator import BasicNavigator, TaskResult


class PauseMonitor(Node):
    def __init__(self):
        super().__init__('pause_nav_monitor')
        self.pause_requested = False
        self.create_subscription(Bool, '/pause_nav', self.pause_callback, 10)

    def pause_callback(self, msg: Bool):
        if msg.data and not self.pause_requested:
            self.pause_requested = True
            self.get_logger().warn('Interrupt received on /pause_nav (True)! Aborting active navigation task...')


def create_pose(navigator: BasicNavigator, x: float, y: float, yaw: float) -> PoseStamped:
    pose = PoseStamped()
    pose.header.frame_id = 'map'
    pose.header.stamp = navigator.get_clock().now().to_msg()
    pose.pose.position.x = x
    pose.pose.position.y = y
    pose.pose.position.z = 0.0
    pose.pose.orientation.x = 0.0
    pose.pose.orientation.y = 0.0
    pose.pose.orientation.z = math.sin(yaw / 2.0)
    pose.pose.orientation.w = math.cos(yaw / 2.0)
    return pose


def main():
    rclpy.init()
    navigator = BasicNavigator()
    pause_monitor = PauseMonitor()

    # Define 3 waypoints in the 'map' frame spaced cleanly for a 1.2m turning radius
    waypoints = [
        create_pose(navigator, 2.5, 0.0, 0.0),
        create_pose(navigator, 5.0, 2.5, math.pi / 2.0),
        create_pose(navigator, 2.5, 5.0, math.pi),
    ]

    pause_monitor.get_logger().info(f'Starting 3-waypoint mission in map frame...')
    navigator.followWaypoints(waypoints)

    last_log_time = time.time()
    aborted = False

    while not navigator.isTaskComplete():
        # Process incoming /pause_nav messages without blocking the control loop
        rclpy.spin_once(pause_monitor, timeout_sec=0.05)

        if pause_monitor.pause_requested:
            pause_monitor.get_logger().warn('ABORTING NAVIGATION: Canceling FollowWaypoints goal immediately.')
            navigator.cancelTask()
            aborted = True
            break

        feedback = navigator.getFeedback()
        if feedback and (time.time() - last_log_time) >= 1.0:
            pause_monitor.get_logger().info(
                f'Executing waypoint {feedback.current_waypoint + 1} of {len(waypoints)}...'
            )
            last_log_time = time.time()

    if aborted:
        pause_monitor.get_logger().warn('Navigation mission aborted due to /pause_nav interrupt.')
    else:
        result = navigator.getResult()
        if result == TaskResult.SUCCEEDED:
            pause_monitor.get_logger().info('All 3 waypoints reached successfully!')
        elif result == TaskResult.CANCELED:
            pause_monitor.get_logger().warn('Navigation task was canceled.')
        else:
            pause_monitor.get_logger().error('Navigation task failed.')

    pause_monitor.destroy_node()
    navigator.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
