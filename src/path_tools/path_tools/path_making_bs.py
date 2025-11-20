import os
import sqlite3
import math
import rclpy
from rclpy.node import Node
from nav_msgs.msg import Odometry
from tf_transformations import euler_from_quaternion


class PathDBWriter(Node):
    def __init__(self):
        super().__init__('path_db_writer')
        self.get_logger().info('[1/4] PathDBWriter node starting')

        workspace_root = '/mnt/c/testpath_ws'
        db_dir = os.path.join(workspace_root, 'data', 'paths')
        os.makedirs(db_dir, exist_ok=True)
        self.db_path = os.path.join(db_dir, 'gps_path_20251119.db')
        self.get_logger().info(f'[2/4] Using DB file: {self.db_path}')

        self.conn = sqlite3.connect(self.db_path)
        self.cursor = self.conn.cursor()
        self._init_db()

        self.sub = self.create_subscription(
            Odometry,
            "/odometry/global",
            self.callback,
            10,
        )

        self.distance_threshold = 0.2
        self.last_x = None
        self.last_y = None
        self.point_count = 0

        self.get_logger().info('[3/4] Subscribed to /odometry/global')
        self.get_logger().info('[4/4] PathDBWriter ready')

    def _init_db(self):
        self.cursor.execute(
            """
            CREATE TABLE IF NOT EXISTS path_points (
                id INTEGER PRIMARY KEY AUTOINCREMENT,
                x REAL,
                y REAL,
                yaw REAL
            )
            """
        )
        self.conn.commit()

    def callback(self, msg: Odometry):
        x = msg.pose.pose.position.x
        y = msg.pose.pose.position.y

        if self.last_x is not None:
            dx = x - self.last_x
            dy = y - self.last_y
            dist = math.hypot(dx, dy)
            if dist < self.distance_threshold:
                return
        
        q = msg.pose.pose.orientation
        yaw = euler_from_quaternion([q.x, q.y, q.z, q.w])[2]

        self.cursor.execute(
            "INSERT INTO path_points (x, y, yaw) VALUES (?, ?, ?)",
            (x, y, yaw),
        )
        self.conn.commit()

        self.last_x = x
        self.last_y = y
        self.point_count += 1

        if self.point_count % 50 == 0:
            self.get_logger().info(
                f"Inserted {self.point_count} points"
            )

    def destroy_node(self):
        self.get_logger().info(
            f"[4/4] Shutting down. Total points inserted: {self.point_count}"
        )
        self.conn.commit()
        self.conn.close()
        super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = PathDBWriter()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        node.get_logger().info("Interrupted by user")
    finally:
        node.destroy_node()
        rclpy.shutdown()
