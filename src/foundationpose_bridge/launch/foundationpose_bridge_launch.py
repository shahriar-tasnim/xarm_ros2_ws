import os
from launch import LaunchDescription
from launch.actions import TimerAction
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
    calib_filename = LaunchConfiguration('calib_filename', default='xarm_rs_on_hand_calibration')  # Updated: Without .calib extension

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

    # declare_add_gripper = DeclareLaunchArgument(
    #     'add_gripper',
    #     default_value='true',
    #     description='Whether to add gripper'
    # )

    declare_calib_filename = DeclareLaunchArgument(  # Updated: For calibration filename (basename without path or extension)
        'calib_filename',
        default_value='xarm_rs_on_hand_calibration',
        description='Basename of the hand-eye calibration file (without .calib extension; loaded from ~/.ros2/easy_handeye2/calibrations/)'
    )

    # # RealSense camera launch — delayed 20 seconds so FoundationPose can grab the camera first
    # rs_camera_launch = IncludeLaunchDescription(
    #     PythonLaunchDescriptionSource(
    #         PathJoinSubstitution([
    #             FindPackageShare('realsense2_camera'),
    #             'launch',
    #             'rs_launch.py'
    #         ])
    #     ),
    #     launch_arguments={
    #         'depth_module.profile': '640x480x30',
    #         'color_module.profile': '640x480x30',
    #         'align_depth.enable': 'true',
    #         'enable_color': 'true',
    #         'enable_depth': 'true',
    #         'enable_infra1': 'false',
    #         'enable_infra2': 'false',
    #         'publish_tf': 'true',           # This creates camera_link and all internal TFs
    #         'tf_publish_rate': '10.0',      # Reduces TF spam
    #         'pointcloud.enable': 'true',   # Optional: disable if you don't need it
    #     }.items()
    # )

    # # Delay the RealSense node by 20 seconds so FoundationPose can initialize the camera first
    # delayed_rs_launch = TimerAction(
    #     period=0.0,   # You can even bump to 25–30 sec if needed
    #     actions=[rs_camera_launch]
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

    # Updated: Include official hand-eye TF publisher (publishes correct end-effector -> camera_link TF)
    handeye_tf_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource([
            PathJoinSubstitution([
                FindPackageShare('d435i_xarm_setup'),
                'launch',
                'publish_handeye_tf.launch.py'
            ])
        ]),
        launch_arguments={
            'calib_filename': calib_filename  # Updated: Pass basename without path or .calib; node loads from default ~/.ros2/... location
        }.items()
    )



    # Custom node: fp_publish_detObjects_to_base_rpy
    det_objects_node = Node(
        package='foundationpose_bridge',  # Assume your package name; replace if different
        executable='fp_publish_detObjects_to_base_rpy',
        name='detObjects_to_base_rpy',
        remappings=[
        ('/camera/color/image_raw', '/camera/camera/color/image_raw'),
        ('/camera/depth/image_rect_raw', '/camera/camera/depth/image_rect_raw'),
        ('/camera/color/camera_info', '/camera/camera/color/camera_info'),
        ('/camera/depth/camera_info', '/camera/camera/depth/camera_info'),
    ],
        output='screen'
    )

    # Custom node: fp_grasp_xarm_api
    grasp_api_node = Node(
        package='foundationpose_bridge',  # Assume your package name; replace if different
        executable='fp_grasp_xarm_api',
        name='foundationpose_grasp_xarm_api',
        remappings=[
        ('/transformed_detected_objects', '/transformed_detected_objects'),
    ],
        output='screen'
    )

    # delay 3s before starting foundationpose nodes
    delay_fp_nodes = TimerAction(
        period=2.0,
        actions=[det_objects_node, grasp_api_node]
    )

    return LaunchDescription([
        declare_robot_ip,
        declare_dof,
        #declare_add_gripper,
        declare_calib_filename,  # Updated
        xarm_api_launch,
        handeye_tf_launch,  # Updated
        #static_tf_publisher,  # Commented out
        # det_objects_node,
        # grasp_api_node,
        #rs_camera_launch,
        #delayed_rs_launch,
        delay_fp_nodes
    ])