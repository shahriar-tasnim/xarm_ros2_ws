import os
from pathlib import Path
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription, DeclareLaunchArgument, TimerAction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory

def generate_launch_description():
    pkg_launch_dir = Path(__file__).resolve().parent

    robot_ip_arg = DeclareLaunchArgument(
        'robot_ip',
        default_value='192.168.1.223',
        description='IP address of the xArm controller'
    )
    robot_ip = LaunchConfiguration('robot_ip')

    # Static TF publisher
    join_camera = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(str(pkg_launch_dir / 'join_camera_to_robot_launch.py'))
    )

    # xArm driver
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
            'add_vacuum_gripper': 'False',
            'show_rviz': 'true',
        }.items()
    )

    # Bridge node (optionally delayed a few seconds)
    bridge_node = TimerAction(
        period=5.0,  # wait 5s to ensure TF and driver are up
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
                    'n_samples': 3,
                    #'camera_frame': 'camera_color_optical_frame',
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
        join_camera,
        bridge_node
    ])