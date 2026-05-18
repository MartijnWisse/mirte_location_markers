#!/usr/bin/env python3

import os
import yaml
from typing import Dict

import rclpy
from rclpy.node import Node

from geometry_msgs.msg import Pose, PoseWithCovarianceStamped
from mirte_location_markers_msgs.srv import GetStoredPose, StorePose  # <— NEW: StorePose
from ament_index_python.packages import get_package_share_directory


class PoseManager(Node):
    """
    ROS 2 Humble 'pose_manager' with explicit labeling:
      - Subscribes to /amcl_pose to cache current pose
      - /store_current_pose (mirte_location_markers/StorePose): requires 'label' and stores the current pose under that key (no overwrite)
      - /get_stored_pose   (mirte_location_markers/GetStoredPose): returns Pose for a given label

    YAML path is hardcoded relative to this package:
      <share>/mirte_location_markers/locations/stored_poses.yaml
    """
    def __init__(self):
        super().__init__('pose_manager')

        # Hardcoded path within package share
        pkg_share = get_package_share_directory('mirte_location_markers')
        self.poses_file = os.path.join(pkg_share, 'locations', 'stored_poses.yaml')
        self.get_logger().info(f"Using poses file: {self.poses_file}")

        # Subscribe to AMCL pose
        self.current_pose = None
        self.sub = self.create_subscription(
            PoseWithCovarianceStamped, '/amcl_pose', self._pose_cb, 10
        )

        # Services
        self.store_srv = self.create_service(StorePose, '/store_current_pose', self._store_current_pose)
        self.get_srv = self.create_service(GetStoredPose, '/get_stored_pose', self._get_stored_pose)

        self.get_logger().info(
            "Pose manager services are ready:\n"
            "  - /store_current_pose   (mirte_location_markers_msgs/srv/StorePose)\n"
            "  - /get_stored_pose      (mirte_location_markers_msgs/srv/GetStoredPose)"
        )

    # ------------------ Callbacks ------------------

    def _pose_cb(self, msg: PoseWithCovarianceStamped):
        self.current_pose = msg.pose.pose

    def _store_current_pose(self, req: StorePose.Request, resp: StorePose.Response):
        label = (req.label or "").strip()
        if not label:
            resp.success = False
            resp.message = "Label must be a non-empty string"
            return resp

        if self.current_pose is None:
            resp.success = False
            resp.message = "No current pose available"
            return resp

        poses = self._read_yaml()

        if label in poses:
            resp.success = False
            resp.message = f"Label '{label}' already exists; refusing to overwrite"
            return resp

        poses[label] = {
            'position': {
                'x': float(self.current_pose.position.x),
                'y': float(self.current_pose.position.y),
                'z': float(self.current_pose.position.z),
            },
            'orientation': {
                'x': float(self.current_pose.orientation.x),
                'y': float(self.current_pose.orientation.y),
                'z': float(self.current_pose.orientation.z),
                'w': float(self.current_pose.orientation.w),
            },
        }

        if self._write_yaml(poses):
            resp.success = True
            resp.message = f"Pose stored with label '{label}'"
        else:
            resp.success = False
            resp.message = f"Failed to write poses file: {self.poses_file}"
        return resp

    def _get_stored_pose(self, req: GetStoredPose.Request, resp: GetStoredPose.Response):
        label = req.pose_name
        poses = self._read_yaml()

        if not poses or label not in poses:
            resp.success = False
            return resp

        p = poses[label]
        pose_msg = Pose()
        pose_msg.position.x = float(p['position']['x'])
        pose_msg.position.y = float(p['position']['y'])
        pose_msg.position.z = float(p['position']['z'])
        pose_msg.orientation.x = float(p['orientation'].get('x', 0.0))
        pose_msg.orientation.y = float(p['orientation'].get('y', 0.0))
        pose_msg.orientation.z = float(p['orientation']['z'])
        pose_msg.orientation.w = float(p['orientation']['w'])

        resp.success = True
        resp.pose = pose_msg
        return resp

    # ------------------ YAML I/O ------------------

    def _read_yaml(self) -> Dict:
        if os.path.exists(self.poses_file):
            try:
                with open(self.poses_file, 'r') as f:
                    data = yaml.safe_load(f)
                return data or {}
            except yaml.YAMLError as exc:
                self.get_logger().error(f"Error reading YAML file '{self.poses_file}': {exc}")
                return {}
            except Exception as exc:
                self.get_logger().error(f"Failed to open '{self.poses_file}': {exc}")
                return {}
        else:
            return {}

    def _write_yaml(self, data: Dict) -> bool:
        try:
            os.makedirs(os.path.dirname(self.poses_file), exist_ok=True)
        except Exception:
            pass  # directory may already exist or be read-only

        try:
            with open(self.poses_file, 'w') as f:
                yaml.safe_dump(data, f, sort_keys=True)
            return True
        except Exception as exc:
            self.get_logger().error(f"Failed writing poses to '{self.poses_file}': {exc}")
            return False


def main():
    rclpy.init()
    node = PoseManager()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
