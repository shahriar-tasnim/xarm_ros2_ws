#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from tf2_ros.static_transform_broadcaster import StaticTransformBroadcaster
from geometry_msgs.msg import TransformStamped

class StaticCameraToBase(Node):
    def __init__(self):
        super().__init__('static_camera_to_base')
        br = StaticTransformBroadcaster(self)
        t = TransformStamped()
        t.header.stamp = self.get_clock().now().to_msg()
        t.header.frame_id = 'link_base'
        t.child_frame_id = 'camera_color_optical_frame'
        t.transform.translation.x = 0.1
        t.transform.translation.y = 0.0
        t.transform.translation.z = 0.9
        t.transform.rotation.x = 0.0
        t.transform.rotation.y = 0.0
        t.transform.rotation.z = 0.0
        t.transform.rotation.w = 1.0
        br.sendTransform(t)
        self.get_logger().info('Published static transform link_base -> camera_color_optical_frame')

def main():
    rclpy.init()
    node = StaticCameraToBase()
    rclpy.spin(node)

if __name__ == '__main__':
    main()
