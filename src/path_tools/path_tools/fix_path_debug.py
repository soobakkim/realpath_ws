import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import NavSatFix
from nav_msgs.msg import Path
from geometry_msgs.msg import PoseStamped

class FixPathDebug(Node):
    def __init__(self):
        super().__init__("fix_path_debug")
        self.sub = self.create_subscription(
            NavSatFix,
            "/fix",
            self.callback,
            qos_profile_sensor_data
        )
        self.pub = self.create_publisher(Path, "/fix_path", 10)
        self.path = Path()
        self.path.header.frame_id = "map"
        self.origin_lat = None
        self.origin_lon = None
        self.counter = 0
        self.get_logger().info("FixPathDebug node started")

    def callback(self, msg: NavSatFix):
        if self.origin_lat is None:
            self.origin_lat = msg.latitude
            self.origin_lon = msg.longitude
            self.get_logger().info(
                f"Origin set: lat={self.origin_lat}, lon={self.origin_lon}"
            )

        pose = PoseStamped()
        pose.header.stamp = msg.header.stamp
        pose.header.frame_id = "map"

        pose.pose.position.x = msg.longitude - self.origin_lon
        pose.pose.position.y = msg.latitude - self.origin_lat
        pose.pose.position.z = 0.0
        pose.pose.orientation.w = 1.0

        self.path.header.stamp = msg.header.stamp
        self.path.poses.append(pose)
        self.pub.publish(self.path)

        self.counter += 1
        if self.counter % 50 == 0:
            self.get_logger().info(f"Received {self.counter} /fix messages")

def main(args=None):
    rclpy.init(args=args)
    node = FixPathDebug()
    try:
        rclpy.spin(node)
    finally:
        node.destroy_node()
        rclpy.shutdown()

if __name__ == "__main__":
    main()