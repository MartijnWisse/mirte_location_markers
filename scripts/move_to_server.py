#!/usr/bin/env python3
# ROS2 Humble

import os
import math
import yaml

import rclpy
from rclpy.node import Node
from rclpy.action import ActionClient

from std_msgs.msg import String
from geometry_msgs.msg import PoseStamped, PoseWithCovarianceStamped
from nav2_msgs.action import NavigateToPose
from ament_index_python.packages import get_package_share_directory

from mirte_location_markers_msgs.srv import MoveTo        # label -> pose
from mirte_location_markers_msgs.srv import MoveForward   # float32 meters
from mirte_location_markers_msgs.srv import RotateCCW     # float32 degrees


class MoveToLocation(Node):
    def __init__(self):
        super().__init__('move_to_location_node')

        # Resolve poses YAML inside this package
        self.package_share = get_package_share_directory('mirte_location_markers')
        self.locations_dir = os.path.join(self.package_share, 'locations')

        # Status publisher
        self.status_pub = self.create_publisher(String, '/robot_status', 10)

        # Nav2 action client
        self.nav_client = ActionClient(self, NavigateToPose, 'navigate_to_pose')
        self.get_logger().info('Waiting for navigate_to_pose action server...')
        self.nav_client.wait_for_server()
        self.get_logger().info('navigate_to_pose action server is available')

        # Cache current pose from AMCL (map frame)
        self.current_pose = None
        self.create_subscription(
            PoseWithCovarianceStamped, '/amcl_pose', self._amcl_cb, 10
        )

        # Services
        self.srv_move_to = self.create_service(MoveTo, 'move_to', self.handle_move_to)
        self.srv_move_forward = self.create_service(MoveForward, 'move_forward', self.handle_move_forward)
        self.srv_rotate_ccw = self.create_service(RotateCCW, 'rotate_ccw', self.handle_rotate_ccw)
        self.get_logger().info("Services ready: /move_to, /move_forward, /rotate_ccw")

        # Track current Nav2 goal
        self.current_goal_handle = None

    # ---------- Subscribers ----------

    def _amcl_cb(self, msg: PoseWithCovarianceStamped):
        # Cache only the pose (in map frame)
        self.current_pose = msg.pose.pose

    # ---------- YAML I/O ----------

    def load_locations(self, map_file_name: str):
        locations_file_path = os.path.join(self.locations_dir, f'{map_file_name}.yaml')
        if not os.path.exists(locations_file_path):
            self.get_logger().warn(f"No locations file found for {map_file_name}")
            self.get_logger().warn(f"Tried to look at {locations_file_path}")
            return {}
        with open(locations_file_path, 'r') as file:
            locations_data = yaml.safe_load(file) or {}
        if not locations_data:
            self.get_logger().warn(f"No locations data in file {locations_file_path}")
        return locations_data

    # ---------- Helpers: yaw & quaternion ----------

    @staticmethod
    def _yaw_from_quat(x, y, z, w) -> float:
        # planar yaw from quaternion
        # yaw = atan2(2*(w*z + x*y), 1 - 2*(y*y + z*z)) ; assuming planar x≈y≈0
        return math.atan2(2.0 * (w * z + x * y), 1.0 - 2.0 * (y * y + z * z))

    @staticmethod
    def _quat_from_yaw(yaw: float):
        half = 0.5 * yaw
        return (0.0, 0.0, math.sin(half), math.cos(half))  # x, y, z, w

    def _build_goal_from_xyyaw(self, x: float, y: float, yaw: float) -> NavigateToPose.Goal:
        qx, qy, qz, qw = self._quat_from_yaw(yaw)
        goal_msg = NavigateToPose.Goal()
        goal_msg.pose = PoseStamped()
        goal_msg.pose.header.frame_id = 'map'
        goal_msg.pose.header.stamp = self.get_clock().now().to_msg()
        goal_msg.pose.pose.position.x = float(x)
        goal_msg.pose.pose.position.y = float(y)
        goal_msg.pose.pose.position.z = 0.0
        goal_msg.pose.pose.orientation.x = qx
        goal_msg.pose.pose.orientation.y = qy
        goal_msg.pose.pose.orientation.z = qz
        goal_msg.pose.pose.orientation.w = qw
        return goal_msg

    def _send_goal(self, goal_msg: NavigateToPose.Goal, status_message_ok: str, status_message_rejected: str):
        # Cancel current goal if any
        if self.current_goal_handle is not None:
            try:
                self.current_goal_handle.cancel_goal_async()
            except Exception:
                pass
            finally:
                self.current_goal_handle = None

        # Publish status
        self.status_pub.publish(String(data=status_message_ok))

        # Send goal async and hook result callback
        send_future = self.nav_client.send_goal_async(goal_msg)

        def _on_goal_sent(fut):
            goal_handle = fut.result()
            if not goal_handle or not goal_handle.accepted:
                self.status_pub.publish(String(data=status_message_rejected))
                return
            self.current_goal_handle = goal_handle
            result_future = goal_handle.get_result_async()
            result_future.add_done_callback(self.move_base_done_cb)

        send_future.add_done_callback(_on_goal_sent)

    # ---------- Services ----------

    # Existing: label -> pose
    def handle_move_to(self, req, resp):
        location_label = req.location
        locations_data = self.load_locations('stored_poses')

        if location_label not in locations_data:
            message = "location unknown"
            self.status_pub.publish(String(data=message))
            resp.success = False
            resp.message = message
            return resp

        location = locations_data[location_label]
        position = location['position']
        orientation = location['orientation']

        goal_msg = NavigateToPose.Goal()
        goal_msg.pose = PoseStamped()
        goal_msg.pose.header.frame_id = 'map'
        goal_msg.pose.header.stamp = self.get_clock().now().to_msg()
        goal_msg.pose.pose.position.x = float(position['x'])
        goal_msg.pose.pose.position.y = float(position['y'])
        goal_msg.pose.pose.position.z = float(position.get('z', 0.0))
        goal_msg.pose.pose.orientation.x = float(orientation.get('x', 0.0))
        goal_msg.pose.pose.orientation.y = float(orientation.get('y', 0.0))
        goal_msg.pose.pose.orientation.z = float(orientation['z'])
        goal_msg.pose.pose.orientation.w = float(orientation['w'])

        message_ok = f"moving to {location_label}"
        message_rej = 'NavigateToPose goal rejected.'
        self._send_goal(goal_msg, message_ok, message_rej)

        resp.success = True
        resp.message = message_ok
        return resp

    # NEW: move forward in meters, keeping same yaw
    def handle_move_forward(self, req, resp):
        meters = float(req.meters)
        if self.current_pose is None:
            resp.success = False
            resp.message = "No current pose available from /amcl_pose"
            return resp

        x0 = float(self.current_pose.position.x)
        y0 = float(self.current_pose.position.y)
        yaw0 = self._yaw_from_quat(
            float(self.current_pose.orientation.x),
            float(self.current_pose.orientation.y),
            float(self.current_pose.orientation.z),
            float(self.current_pose.orientation.w),
        )

        # Move along current heading
        x1 = x0 + meters * math.cos(yaw0)
        y1 = y0 + meters * math.sin(yaw0)
        yaw1 = yaw0  # keep orientation

        goal_msg = self._build_goal_from_xyyaw(x1, y1, yaw1)

        message_ok = f"moving forward {meters:.3f} m"
        message_rej = 'NavigateToPose goal rejected.'
        self._send_goal(goal_msg, message_ok, message_rej)

        resp.success = True
        resp.message = message_ok
        return resp

    # NEW: rotate in place CCW by degrees (negative -> CW)
    def handle_rotate_ccw(self, req, resp):
        degrees = float(req.degrees)
        if self.current_pose is None:
            resp.success = False
            resp.message = "No current pose available from /amcl_pose"
            return resp

        x0 = float(self.current_pose.position.x)
        y0 = float(self.current_pose.position.y)
        yaw0 = self._yaw_from_quat(
            float(self.current_pose.orientation.x),
            float(self.current_pose.orientation.y),
            float(self.current_pose.orientation.z),
            float(self.current_pose.orientation.w),
        )

        dyaw = math.radians(degrees)  # positive = CCW (left)
        yaw1 = self._normalize_angle(yaw0 + dyaw)

        goal_msg = self._build_goal_from_xyyaw(x0, y0, yaw1)

        message_ok = f"rotating {degrees:.1f} deg (CCW positive)"
        message_rej = 'NavigateToPose goal rejected.'
        self._send_goal(goal_msg, message_ok, message_rej)

        resp.success = True
        resp.message = message_ok
        return resp

    @staticmethod
    def _normalize_angle(a: float) -> float:
        # Normalize to [-pi, pi)
        return (a + math.pi) % (2.0 * math.pi) - math.pi

    # ---------- Result callback ----------

    def move_base_done_cb(self, fut):
        from action_msgs.msg import GoalStatus
        result = fut.result()
        if result and result.status == GoalStatus.STATUS_SUCCEEDED:
            message = "Move base action succeeded."
        else:
            message = "Move base action failed."
        self.status_pub.publish(String(data=message))
        self.current_goal_handle = None


def main():
    rclpy.init()
    node = MoveToLocation()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
