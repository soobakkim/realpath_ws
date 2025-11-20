import os
import sqlite3
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile
from visualization_msgs.msg import Marker, MarkerArray
from geometry_msgs.msg import Point

WORKSPACE = "/mnt/c/testpath_ws"
DB_PATH = os.path.join(WORKSPACE, "data/paths/gps_path_20251119_split.db")


class SegmentViewer(Node):
    def __init__(self):
        super().__init__("segment_viewer_20251119")
        self.get_logger().info("[1/4] SegmentViewer 20251119 node starting")
        self.frame_id = "map"
        qos = QoSProfile(depth=10)
        self.pub_markers = self.create_publisher(
            MarkerArray, "segment_markers_20251119", qos
        )
        self.segments = self.load_segments()
        self.marker_array = self.build_markers()
        self.timer = self.create_timer(1.0, self.on_timer)
        self.get_logger().info("[4/4] SegmentViewer ready")

    def load_segments(self):
        self.get_logger().info(f"[2/4] Loading segments from DB: {DB_PATH}")
        if not os.path.exists(DB_PATH):
            self.get_logger().error("DB file not found")
            return {}
        conn = sqlite3.connect(DB_PATH)
        cur = conn.cursor()
        cur.execute(
            "SELECT path_id, idx, x, y, yaw, speed "
            "FROM Path ORDER BY path_id ASC, idx ASC"
        )
        segments = {}
        rows = cur.fetchall()
        for path_id, idx, x, y, yaw, speed in rows:
            if path_id not in segments:
                segments[path_id] = []
            segments[path_id].append((float(x), float(y)))
        conn.close()
        self.get_logger().info(
            f"[3/4] Loaded {len(segments)} segments: {list(segments.keys())}"
        )
        return segments

    def build_markers(self):
        marker_array = MarkerArray()

        color_map = {
            "A": (1.0, 0.0, 0.0),   # 빨강
            "B": (1.0, 0.5, 0.0),   # 주황
            "C": (1.0, 1.0, 0.0),   # 노랑
            "D": (0.0, 1.0, 0.0),   # 초록
            "E": (0.0, 1.0, 1.0),   # 하늘
            "F": (0.0, 0.0, 1.0),   # 파랑
            "G": (1.0, 0.0, 1.0),   # 분홍
        }
        default_color = (0.5, 0.5, 0.5)

        marker_id = 0
        for path_id, pts in self.segments.items():
            r, g, b = color_map.get(path_id, default_color)

            m = Marker()
            m.header.frame_id = self.frame_id
            m.ns = f"segment_{path_id}"
            m.id = marker_id
            m.type = Marker.LINE_STRIP
            m.action = Marker.ADD
            m.scale.x = 0.2
            m.scale.y = 0.0
            m.scale.z = 0.0
            m.color.r = float(r)
            m.color.g = float(g)
            m.color.b = float(b)
            m.color.a = 1.0

            for x, y in pts:
                p = Point()
                p.x = x
                p.y = y
                p.z = 0.0
                m.points.append(p)

            marker_array.markers.append(m)
            marker_id += 1

        return marker_array

    def on_timer(self):
        now = self.get_clock().now().to_msg()
        for m in self.marker_array.markers:
            m.header.stamp = now
        self.pub_markers.publish(self.marker_array)


def main(args=None):
    rclpy.init(args=args)
    node = SegmentViewer()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        node.get_logger().info("Interrupted by user")
    finally:
        node.destroy_node()
        rclpy.shutdown()
