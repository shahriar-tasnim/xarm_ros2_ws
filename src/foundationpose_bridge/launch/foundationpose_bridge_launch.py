import os
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare
from ament_index_python.packages import get_package_share_directory

def generate_launch_description():
    # Declare arguments
    robot_ip = LaunchConfiguration('robot_ip', default='192.168.1.223')  # Use your actual IP as default
    dof = LaunchConfiguration('dof', default='5')
    add_gripper = LaunchConfiguration('add_gripper', default='true')

    declare_robot_ip = DeclareLaunchArgument(
        'robot_ip',
        default_value='192.168.1.223',
        description='IP address of the xArm hardware'
    )

    declare_dof = DeclareLaunchArgument(
        'dof',
        default_value='5',
        description='Degrees of freedom for xArm (5 for xArm5)'
    )

    declare_add_gripper = DeclareLaunchArgument(
        'add_gripper',
        default_value='true',
        description='Whether to add gripper'
    )

    # # Include xArm MoveIt real move launch for xArm5
    # xarm_moveit_launch = IncludeLaunchDescription(
    #     PythonLaunchDescriptionSource([
    #         PathJoinSubstitution([FindPackageShare('xarm_moveit_config'), 'launch', 'xarm5_moveit_realmove.launch.py'])
    #     ]),
    #     launch_arguments={
    #         'robot_ip': robot_ip,
    #         'dof': dof,
    #         'add_gripper': add_gripper,
    #         # Add other params if needed, e.g., 'hw_ns': 'xarm', 'ros2_control_plugin': 'uf_robot_hardware/UFRobotSystemHardware'
    #     }.items()
    # )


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


    # Static TF publisher for camera to end-effector
    static_tf_publisher = Node(
        package='tf2_ros',
        executable='static_transform_publisher',
        name='camera_to_base_tf',
        arguments=[
            '0.069', '0.036', '0.016',
            '0.002', '0.008', '0.718', '0.696',
            'link_base', 'camera_link'
        ],
        output='screen'
    )

    # Custom node: fp_publish_detObjects_to_base_rpy
    det_objects_node = Node(
        package='foundationpose_bridge',  # Assume your package name; replace if different
        executable='fp_publish_detObjects_to_base_rpy',
        name='detObjects_to_base_rpy',
        output='screen'
    )

    # Custom node: fp_grasp_xarm_api
    grasp_api_node = Node(
        package='foundationpose_bridge',  # Assume your package name; replace if different
        executable='fp_grasp_xarm_api',
        name='foundationpose_grasp_xarm_api',
        output='screen'
    )

    return LaunchDescription([
        declare_robot_ip,
        declare_dof,
        declare_add_gripper,
        #xarm_moveit_launch,
        xarm_api_launch,
        static_tf_publisher,
        det_objects_node,
        grasp_api_node
    ])