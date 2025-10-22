from launch import LaunchDescription
from launch_ros.actions import Node

def generate_launch_description():
    static_tf = Node(
        package='tf2_ros',
        executable='static_transform_publisher',
        name='camera_to_base_static_tf',
        arguments=[
            # translation x y z
            "0.06978035792908464",
            "0.035818571378670123",
            "0.01679021439600517",
            # rotation as quaternion qx qy qz qw
            "0.002053764557758081",
            "0.008549615327250404",
            "0.7181193669041934",
            "0.6958643984326385",
            # parent_frame child_frame
            "link_base",
            #"camera_color_optical_frame",
            "camera_link",
        ],
        output='screen',
    )

    return LaunchDescription([static_tf])
