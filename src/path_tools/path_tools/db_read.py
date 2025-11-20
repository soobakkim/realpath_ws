import os
import sqlite3
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile
from nav_msgs.msg import Path
from geometry_msgs.msg import PoseStamped
from visualization_msgs.msg import Marker, MarkerArray


class PathDBViewer(Node):
    def __init__(self):
        super().__init__("path_db_viewer")
        self.get_logger().info("[1/4] PathDBViewer node starting")

        workspace_root = "/mnt/c/testpath_ws"
        db_dir = os.path.join(workspace_root, "data", "paths")
        self.db_path = os.path.join(db_dir, "gps_path_20251119.db")
        self.get_logger().info(f"[2/4] Using DB file: {self.db_path}")

        self.conn = sqlite3.connect(self.db_path)
        self.cursor = self.conn.cursor()

        self.path_msg, self.marker_array = self._load_from_db()

        qos = QoSProfile(depth=10)
        self.pub_path = self.create_publisher(Path, "/db_path", qos)
        self.pub_markers = self.create_publisher(MarkerArray, "/db_markers", qos)

        self.timer = self.create_timer(0.1, self._on_timer)
        self.get_logger().info("[3/4] Loaded path from DB, start publishing")

    def _load_from_db(self):
        path_msg = Path()
        path_msg.header.frame_id = "map"

        marker_array = MarkerArray()

        self.cursor.execute(
            "SELECT id, x, y, yaw FROM path_points ORDER BY id ASC"
        )
        rows = self.cursor.fetchall()
        self.get_logger().info(
            f"[PathDBViewer] Loaded {len(rows)} points from DB"
        )

        for i, (pid, x, y, yaw) in enumerate(rows):
            pose = PoseStamped()
            pose.header.frame_id = "map"
            pose.pose.position.x = x
            pose.pose.position.y = y
            pose.pose.position.z = 0.0
            pose.pose.orientation.w = 1.0
            path_msg.poses.append(pose)

            m = Marker()
            m.header.frame_id = "map"
            m.id = i
            m.type = Marker.SPHERE
            m.action = Marker.ADD
            m.pose = pose.pose
            m.scale.x = 0.3
            m.scale.y = 0.3
            m.scale.z = 0.3
            m.color.r = 0.0
            m.color.g = 1.0
            m.color.b = 0.0
            m.color.a = 1.0
            marker_array.markers.append(m)

        return path_msg, marker_array

    def _on_timer(self):
        stamp = self.get_clock().now().to_msg()
        self.path_msg.header.stamp = stamp
        for m in self.marker_array.markers:
            m.header.stamp = stamp
        self.pub_path.publish(self.path_msg)
        self.pub_markers.publish(self.marker_array)

    def destroy_node(self):
        self.get_logger().info("[PathDBViewer] Closing DB")
        self.conn.close()
        super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = PathDBViewer()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        node.get_logger().info("Interrupted by user")
    finally:
        node.destroy_node()
        rclpy.shutdown()
