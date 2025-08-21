#!/usr/bin/env python3

import os
import yaml

import rclpy
from rclpy.node import Node

from visualization_msgs.msg import Marker, MarkerArray
from geometry_msgs.msg import Point, Quaternion, Vector3
from std_msgs.msg import ColorRGBA
from ament_index_python.packages import get_package_share_directory


class StoredPointsVisualizer(Node):
    def __init__(self):
        super().__init__('stored_points_visualizer')

        # Publisher: MarkerArray for RViz
        self.marker_pub = self.create_publisher(MarkerArray, '/stored_points_markers', 10)

        # 1 Hz timer to refresh markers
        self.timer = self.create_timer(1.0, self.publish_markers)

        # Hardcoded relative path within the package
        pkg_share = get_package_share_directory('mirte_location_markers')
        self.poses_path = os.path.join(pkg_share, 'locations', 'stored_poses.yaml')

        self.previous_markers = set()

        self.get_logger().info(
            "Topic '/stored_points_markers' ready (MarkerArray). "
            f"Reading poses from: {self.poses_path}"
        )

    # ---------- YAML I/O ----------

    def load_locations(self):
        if not os.path.exists(self.poses_path):
            return {}
        try:
            with open(self.poses_path, 'r') as f:
                data = yaml.safe_load(f)
            return data or {}
        except Exception as e:
            self.get_logger().error(f"Failed to read '{self.poses_path}': {e}")
            return {}

    # ---------- Marker helpers ----------

    def create_marker(self, marker_type, id_, position, orientation, scale, color,
                      frame_id="map", action=Marker.ADD):
        marker = Marker()
        marker.header.frame_id = frame_id
        marker.header.stamp = self.get_clock().now().to_msg()
        marker.ns = "stored_points"
        marker.id = id_
        marker.type = marker_type
        marker.action = action
        marker.pose.position = position
        marker.pose.orientation = orientation
        marker.scale = scale
        marker.color = color
        return marker

    # ---------- Main loop ----------

    def publish_markers(self):
        locations_data = self.load_locations()

        marker_array = MarkerArray()
        current_marker_ids = set()

        # Expecting: { key: { position:{x,y,z}, orientation:{x?,y?,z,w}, ... }, ... }
        n = len(locations_data)
        for i, (key, location) in enumerate(locations_data.items()):
            pos = location['position']
            ori = location['orientation']

            position = Point(x=float(pos['x']), y=float(pos['y']), z=float(pos['z']))

            # Cylinder drawn upright at the position
            upright_quat = Quaternion(x=0.0, y=0.0, z=0.0, w=1.0)

            # Arrow uses stored orientation (x/y optional -> default 0.0)
            vector_orientation = Quaternion(
                x=float(ori.get('x', 0.0)),
                y=float(ori.get('y', 0.0)),
                z=float(ori['z']),
                w=float(ori['w'])
            )

            # Scales and colors (match original)
            scale_cylinder = Vector3(x=0.3, y=0.3, z=0.02)   # radius/diameter semantics per Marker: cylinder uses x,y as diameters
            scale_arrow    = Vector3(x=0.3, y=0.02, z=0.02)  # length, shaft diameter, head diameter-ish (RViz interprets)
            color_green    = ColorRGBA(r=0.0, g=1.0, b=0.0, a=1.0)

            cylinder_marker = self.create_marker(
                Marker.CYLINDER, i, position, upright_quat, scale_cylinder, color_green
            )
            arrow_marker = self.create_marker(
                Marker.ARROW, i + n, position, vector_orientation, scale_arrow, color_green
            )

            # Text slightly above the point
            text_position = Point(x=position.x, y=position.y, z=position.z + 0.2)
            scale_text = Vector3(x=0.0, y=0.0, z=0.2)  # text height in z
            color_black = ColorRGBA(r=0.0, g=0.0, b=0.0, a=1.0)
            text_marker = self.create_marker(
                Marker.TEXT_VIEW_FACING, i + 2 * n, text_position, upright_quat, scale_text, color_black
            )
            text_marker.text = location.get('label', f'{key}')

            current_marker_ids.update([i, i + n, i + 2 * n])

            marker_array.markers.extend([cylinder_marker, arrow_marker, text_marker])

        # Delete markers that no longer exist
        for marker_id in self.previous_markers - current_marker_ids:
            delete_marker = Marker()
            delete_marker.header.frame_id = "map"
            delete_marker.header.stamp = self.get_clock().now().to_msg()
            delete_marker.ns = "stored_points"
            delete_marker.id = marker_id
            delete_marker.action = Marker.DELETE
            marker_array.markers.append(delete_marker)

        self.marker_pub.publish(marker_array)
        self.previous_markers = current_marker_ids


def main():
    rclpy.init()
    node = StoredPointsVisualizer()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
