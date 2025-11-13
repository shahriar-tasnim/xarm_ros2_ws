# 🚀 FoundationPose ROS2 + RealSense + xArm5  
## Complete Run Instructions

====================================================
1. COMMON SETUP (run in every terminal)
====================================================

conda activate foundationpose_ros
source /opt/ros/humble/setup.bash
source ~/FoundationPoseROS2/install/setup.bash
source ~/xarm_ros2_ws/install/setup.bash
export ROS_DOMAIN_ID=0
export FASTRTPS_DEFAULT_PROFILES_FILE=~/fastdds.xml

# Only for FoundationPose Python script:
export PATH=/usr/local/cuda-12.8/bin:${PATH}


====================================================
2. START REALSENSE D435i (RGB-D + aligned depth)
====================================================

conda activate foundationpose_ros && \
source /opt/ros/humble/setup.bash && \
source ~/FoundationPoseROS2/install/setup.bash && \
source ~/xarm_ros2_ws/install/setup.bash && \
export ROS_DOMAIN_ID=0 && \
export FASTRTPS_DEFAULT_PROFILES_FILE=~/fastdds.xml && \
ros2 launch realsense2_camera rs_launch.py enable_rgbd:=true enable_sync:=true align_depth.enable:=true enable_color:=true enable_depth:=true pointcloud.enable:=true 


====================================================
3. RUN FOUNDATIONPOSE (multi-object)
====================================================


conda activate foundationpose_ros && \
source /opt/ros/humble/setup.bash && \
source ~/FoundationPoseROS2/install/setup.bash && \
source ~/xarm_ros2_ws/install/setup.bash && \
export ROS_DOMAIN_ID=0 && \
export FASTRTPS_DEFAULT_PROFILES_FILE=~/fastdds.xml && \
export PATH=/usr/local/cuda-12.8/bin:${PATH} && \
python ./foundationpose_ros_multi.py


====================================================
4. ROBOT BRIDGE (for grasping)
====================================================

# Terminal A — publish detected objects in /base frame
ros2 run foundationpose_bridge fp_publish_detObjects_to_base_rpy

# Terminal B — xArm5 grasp execution API
ros2 run foundationpose_bridge fp_grasp_xarm_api


====================================================
5. OPTIONAL: LAUNCH EVERYTHING
====================================================

ros2 launch foundationpose_bridge foundationpose_bridge_launch.py \
  robot_ip:=192.168.1.223


====================================================
6. KILL BACKGROUND ROS PROCESSES
====================================================

ros2 daemon stop
