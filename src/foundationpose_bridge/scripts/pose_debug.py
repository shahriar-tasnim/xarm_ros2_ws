#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import PoseStamped

class PoseDebug(Node):
    def __init__(self):
        super().__init__('pose_debug')
        for i in [1, 2, 3]:
            topic = f'/Current_OBJ_position_{i}'
            self.create_subscription(PoseStamped, topic,
                                     lambda msg, i=i: self.cb(msg, i), 10)
            self.get_logger().info(f"Subscribed to {topic}")

    def cb(self, msg, i):
        self.get_logger().info(f"\nObject {i}: type(msg.pose)={type(msg.pose)}")
        if hasattr(msg.pose, 'pose'):
            self.get_logger().info(
                f"    Nested level 1: type(msg.pose.pose)={type(msg.pose.pose)}"
            )
        if hasattr(msg.pose, 'pose') and hasattr(msg.pose.pose, 'pose'):
            self.get_logger().info(
                f"    Nested level 2: type(msg.pose.pose.pose)={type(msg.pose.pose.pose)}"
            )

def main():
    rclpy.init()
    node = PoseDebug()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()
