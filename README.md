


FoundationPose_ROS2: 

Termial -1 :

#Realsense camera driver

conda activate foundationpose_ros && \
source /opt/ros/humble/setup.bash && \
source ~/FoundationPoseROS2/install/setup.bash && \
source ~/xarm_ros2_ws/install/setup.bash && \
export ROS_DOMAIN_ID=0 && \
export FASTRTPS_DEFAULT_PROFILES_FILE=~/fastdds.xml && \
ros2 launch realsense2_camera rs_launch.py enable_rgbd:=true enable_sync:=true align_depth.enable:=true enable_color:=true enable_depth:=true pointcloud.enable:=true publish_tf:=true

Termial -2:

#Run FoundationPose multi‑object script

conda activate foundationpose_ros && \
source /opt/ros/humble/setup.bash && \
source ~/FoundationPoseROS2/install/setup.bash && \
source ~/xarm_ros2_ws/install/setup.bash && \
export ROS_DOMAIN_ID=0 && \
export FASTRTPS_DEFAULT_PROFILES_FILE=~/fastdds.xml && \
export PATH=/usr/local/cuda-12.8/bin:${PATH} && \
python ./foundationpose_ros_multi.py


For Robot_Bridge :

Terminal 1: 

#Publish_detObjects_to_base

conda activate foundationpose_ros && \
source /opt/ros/humble/setup.bash && \
source ~/FoundationPoseROS2/install/setup.bash && \
source ~/xarm_ros2_ws/install/setup.bash && \
export ROS_DOMAIN_ID=0 && \
export FASTRTPS_DEFAULT_PROFILES_FILE=~/fastdds.xml && \
ros2 run foundationpose_bridge fp_publish_detObjects_to_base_rpy

Terminal 2: 
#grasp_xarm

conda activate foundationpose_ros && \
source /opt/ros/humble/setup.bash && \
source ~/FoundationPoseROS2/install/setup.bash && \
source ~/xarm_ros2_ws/install/setup.bash && \
export ROS_DOMAIN_ID=0 && \
export FASTRTPS_DEFAULT_PROFILES_FILE=~/fastdds.xml && \
ros2 run foundationpose_bridge fp_grasp_xarm_api

Launch All(Optional) :


conda activate foundationpose_ros && \
source /opt/ros/humble/setup.bash && \
source ~/FoundationPoseROS2/install/setup.bash && \
source ~/xarm_ros2_ws/install/setup.bash && \
export ROS_DOMAIN_ID=0 && \
export FASTRTPS_DEFAULT_PROFILES_FILE=~/fastdds.xml && \
ros2 launch foundationpose_bridge foundationpose_bridge_launch.py robot_ip:=192.168.1.223




To kill Unnecessary background script :
ros2 daemon stop
