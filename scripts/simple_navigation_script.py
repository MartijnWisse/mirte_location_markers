#!/usr/bin/env python3
"""
Simplest possible ROS 2 example:
- Load labeled poses from YAML
- Send a goal to Nav2 (navigate_to_pose)
- Wait for it to finish
- Send the next goal

Students can insert their own actions between the two calls.
"""

import os
import yaml

import rclpy
from rclpy.node import Node
from rclpy.action import ActionClient

from geometry_msgs.msg import PoseStamped
from nav2_msgs.action import NavigateToPose
from ament_index_python.packages import get_package_share_directory


def load_pose_from_yaml(label: str):
    """Load a labeled pose from the mirte_location_markers/locations/stored_poses.yaml file."""
    pkg_share = get_package_share_directory('mirte_location_markers')
    poses_path = os.path.join(pkg_share, 'locations', 'stored_poses.yaml')
    with open(poses_path, 'r') as f:
        data = yaml.safe_load(f) or {}
    if label not in data:
        raise KeyError(f"Label '{label}' not found in {poses_path}")
    p = data[label]
    return p  # dict with 'position' and 'orientation'


class SimpleNav(Node):
    def __init__(self):
        super().__init__('simple_navigation_script_minimal')
        # Action client to Nav2
        self.client = ActionClient(self, NavigateToPose, 'navigate_to_pose')

    def send_goal_and_wait(self, label: str):
        """Send a goal by label and block until Nav2 finishes."""
        # 1) Look up pose in YAML
        pose_dict = load_pose_from_yaml(label)

        # 2) Build Goal message (map frame)
        goal = NavigateToPose.Goal()
        goal.pose = PoseStamped()
        goal.pose.header.frame_id = 'map'
        goal.pose.header.stamp = self.get_clock().now().to_msg()

        pos = pose_dict['position']
        ori = pose_dict['orientation']
        goal.pose.pose.position.x = float(pos['x'])
        goal.pose.pose.position.y = float(pos['y'])
        goal.pose.pose.position.z = float(pos.get('z', 0.0))
        goal.pose.pose.orientation.x = float(ori.get('x', 0.0))
        goal.pose.pose.orientation.y = float(ori.get('y', 0.0))
        goal.pose.pose.orientation.z = float(ori['z'])
        goal.pose.pose.orientation.w = float(ori['w'])

        # 3) Ensure server is ready, send, and wait
        self.get_logger().info(f"Sending goal to label '{label}'...")
        self.client.wait_for_server()
        send_future = self.client.send_goal_async(goal)
        rclpy.spin_until_future_complete(self, send_future)
        goal_handle = send_future.result()

        if not goal_handle or not goal_handle.accepted:
            self.get_logger().error("Goal rejected by Nav2.")
            return False

        result_future = goal_handle.get_result_async()
        self.get_logger().info("Waiting for Nav2 to finish...")
        rclpy.spin_until_future_complete(self, result_future)
        result = result_future.result()

        # 4) Report outcome
        from action_msgs.msg import GoalStatus
        if result and result.status == GoalStatus.STATUS_SUCCEEDED:
            self.get_logger().info(f"Goal '{label}' SUCCEEDED.")
            return True
        else:
            self.get_logger().warn(f"Goal '{label}' did not succeed (status={getattr(result, 'status', 'unknown')}).")
            return False


def main():
    rclpy.init()
    node = SimpleNav()
    try:
        # Step 1: go to "start"
        node.send_goal_and_wait("start")

        # >>> Students can insert other actions here, e.g. move an arm <<<

        # Step 2: go to "test_location"
        node.send_goal_and_wait("test_location")

    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
