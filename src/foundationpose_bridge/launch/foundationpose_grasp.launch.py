import os
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription, DeclareLaunchArgument, TimerAction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory

def generate_launch_description():
    robot_ip_arg = DeclareLaunchArgument('robot_ip', default_value='192.168.1.223', description='IP address of the xArm controller')
    robot_ip = LaunchConfiguration('robot_ip')

    static_tf_publisher = Node(
        package='tf2_ros',
        executable='static_transform_publisher',
        name='static_camera_tf_publisher',
        output='screen',
        arguments=[
            '0.05282033646772982', '0.04386802728228572', '-0.0017735993904100513',
            '-0.006035388725771069', '0.012037571533873415', '-0.7118858613870623', '0.7021660710342645',
            'link_eef', 'camera_color_optical_frame'
        ],
    )

    xarm_api_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(
            get_package_share_directory('xarm_api'),
            'launch',
            'xarm5_driver.launch.py'
        )),
        launch_arguments={
            'robot_ip': robot_ip,
            'report_type': 'rich',
            'dof': '5',
            'hw_ns': 'xarm',
            'add_gripper': 'true',
            'add_vacuum_gripper': 'true',
            'show_rviz': 'true',
        }.items()
    )

    delayed_bridge_node = TimerAction(
        period=15.0,
        actions=[
            Node(
                package='foundationpose_bridge',
                executable='foundationpose_grasp_bridge',
                name='foundationpose_grasp_bridge',
                output='screen',
                parameters=[{
                    'foundationpose_topics': [
                        '/Current_OBJ_position_1',
                        '/Current_OBJ_position_2',
                        '/Current_OBJ_position_3'
                    ],
                    'n_samples': 20,
                    'camera_frame': '/camera_color_optical_frame',
                    'robot_base_frame': 'link_base',
                    'publish_topic': '/transformed_detected_objects',
                    'robot_state_topic': '/xarm/xarm_states',
                    'use_xarm_clients': True,
                    'broadcast_rate_hz': 10.0,
                    'sample_timeout': 5.0,
                    'robot_ip': robot_ip,
                    'log_level': 'DEBUG'
                }],
                remappings=[
                    ('/xarm_gripper/gripper_action', '/xarm_driver/gripper_action'),
                ],
            )

        ]
    )

    return LaunchDescription([
        robot_ip_arg,
        xarm_api_launch,
        static_tf_publisher,
        delayed_bridge_node
    ])
