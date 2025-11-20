import os
import sqlite3
import math

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile
from nav_msgs.msg import Odometry
from geometry_msgs.msg import Twist


class PathFollower(Node):
    def __init__(self):
        super().__init__("path_follower")
        self.get_logger().info("[1/7] PathFollower node starting")

        self.declare_parameter("lookahead_distance", 2.0)
        self.declare_parameter("cruise_speed", 0.5)
        self.declare_parameter("min_speed", 0.2)
        self.declare_parameter("max_angular", 0.3)
        self.declare_parameter("db_path", "/mnt/c/realpath_ws/data/paths/gps_path_20251119.db")
        self.declare_parameter("goal_tolerance", 0.5)
        self.declare_parameter("stop_after_goal", True)

        self.lookahead_distance = float(self.get_parameter("lookahead_distance").value)
        self.cruise_speed = float(self.get_parameter("cruise_speed").value)
        self.min_speed = float(self.get_parameter("min_speed").value)
        self.max_angular = float(self.get_parameter("max_angular").value)
        self.goal_tolerance = float(self.get_parameter("goal_tolerance").value)
        self.stop_after_goal = bool(self.get_parameter("stop_after_goal").value)
        db_path = str(self.get_parameter("db_path").value)

        self.get_logger().info(f"[2/7] Params: lookahead={self.lookahead_distance}, cruise_speed={self.cruise_speed}, min_speed={self.min_speed}, max_angular={self.max_angular}")
        self.get_logger().info(f"[2/7] DB path: {db_path}")

        if not os.path.exists(db_path):
            self.get_logger().error(f"DB file not found: {db_path}")
            raise SystemExit(1)

        self.path_points = self.load_path(db_path)
        if not self.path_points:
            self.get_logger().error("No path points loaded from DB")
            raise SystemExit(1)

        self.get_logger().info(f"[3/7] Loaded {len(self.path_points)} path points")

        self.current_x = None
        self.current_y = None
        self.current_yaw = None

        self.goal_reached = False
        self.goal_idx = len(self.path_points) - 1

        qos = QoSProfile(depth=10)
        self.sub_odom = self.create_subscription(
            Odometry,
            "/odometry/filtered",
            self.odom_callback,
            qos,
        )
        self.pub_cmd = self.create_publisher(Twist, "/cmd_vel", qos)

        self.control_timer = self.create_timer(0.05, self.control_loop)

        self.get_logger().info("[4/7] Subscribed to /odometry/filtered and publishing /cmd_vel")
        self.get_logger().info("[5/7] PathFollower ready")

    def load_path(self, db_path):
        conn = sqlite3.connect(db_path)
        cursor = conn.cursor()
        cursor.execute("SELECT id, x, y, yaw FROM path_points ORDER BY id ASC")
        rows = cursor.fetchall()
        conn.close()
        path = []
        for idx, x, y, yaw in rows:
            path.append((float(x), float(y), float(yaw)))
        return path

    def odom_callback(self, msg: Odometry):
        x = msg.pose.pose.position.x
        y = msg.pose.pose.position.y
        q = msg.pose.pose.orientation
        yaw = self.quat_to_yaw(q.x, q.y, q.z, q.w)
        self.current_x = x
        self.current_y = y
        self.current_yaw = yaw

    def control_loop(self):
        if self.current_x is None or self.current_y is None or self.current_yaw is None:
            return

        cmd = Twist()

        if self.goal_reached and self.stop_after_goal:
            self.pub_cmd.publish(cmd)
            return

        nearest_idx = self.find_nearest_index(self.current_x, self.current_y)

        gx, gy, _ = self.path_points[self.goal_idx]
        dxg = gx - self.current_x
        dyg = gy - self.current_y
        dist_to_goal = math.hypot(dxg, dyg)

        if len(self.path_points) <= 5:
            near_end = True
        else:
            near_end = nearest_idx >= (self.goal_idx - 5)

        if near_end and dist_to_goal <= self.goal_tolerance:
            self.goal_reached = True
            self.get_logger().info(f"[6/7] Goal reached: dist={dist_to_goal:.3f} m, idx={nearest_idx}/{self.goal_idx}")
            self.pub_cmd.publish(cmd)
            return

        target_idx = self.find_lookahead_index(nearest_idx)

        tx, ty, _ = self.path_points[target_idx]

        dx = tx - self.current_x
        dy = ty - self.current_y

        target_angle = math.atan2(dy, dx)
        alpha = self.normalize_angle(target_angle - self.current_yaw)

        dist_to_target = math.hypot(dx, dy)
        ld = max(self.lookahead_distance, dist_to_target)

        v = self.cruise_speed
        if dist_to_goal < 2.0:
            v = max(self.min_speed, self.cruise_speed * 0.5)

        kappa = 2.0 * math.sin(alpha) / ld
        omega = v * kappa

        if omega > self.max_angular:
            omega = self.max_angular
        if omega < -self.max_angular:
            omega = -self.max_angular

        cmd.linear.x = v
        cmd.angular.z = omega
        self.pub_cmd.publish(cmd)

    def find_nearest_index(self, x, y):
        min_dist = float("inf")
        min_idx = 0
        for i, (px, py, _) in enumerate(self.path_points):
            dx = px - x
            dy = py - y
            d = dx * dx + dy * dy
            if d < min_dist:
                min_dist = d
                min_idx = i
        return min_idx

    def find_lookahead_index(self, start_idx):
        accum_dist = 0.0
        last_x, last_y, _ = self.path_points[start_idx]
        for i in range(start_idx + 1, len(self.path_points)):
            px, py, _ = self.path_points[i]
            dx = px - last_x
            dy = py - last_y
            step = math.hypot(dx, dy)
            accum_dist += step
            last_x = px
            last_y = py
            if accum_dist >= self.lookahead_distance:
                return i
        return len(self.path_points) - 1

    def quat_to_yaw(self, x, y, z, w):
        siny_cosp = 2.0 * (w * z + x * y)
        cosy_cosp = 1.0 - 2.0 * (y * y + z * z)
        return math.atan2(siny_cosp, cosy_cosp)

    def normalize_angle(self, a):
        while a > math.pi:
            a -= 2.0 * math.pi
        while a < -math.pi:
            a += 2.0 * math.pi
        return a


def main(args=None):
    rclpy.init(args=args)
    node = PathFollower()
    node.get_logger().info("[7/7] Spinning PathFollower")
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        node.get_logger().info("Interrupted by user")
    finally:
        node.destroy_node()
        rclpy.shutdown()