

#!/usr/bin/env python3
# ROS2 Humble port of dope_publish_detObjects_to_base_rpy.py with minimal logic changes

#!/usr/bin/env python3
# ROS2 Humble port of dope_publish_detObjects_to_base_rpy.py with minimal logic changes

import rclpy
import math
import json
import tf2_ros
import tf2_geometry_msgs

from rclpy.node import Node
from rclpy.time import Time
from rclpy.duration import Duration
from rclpy.clock import Clock, ClockType
from tf_transformations import euler_from_quaternion
from geometry_msgs.msg import PoseStamped, TransformStamped, PoseArray
from vision_msgs.msg import Detection3DArray
from xarm_msgs.msg import RobotMsg

from collections import defaultdict
from std_msgs.msg import String


# Constants
TARGET_FRAME = 'link_base'
CAMERA_FRAME = 'camera_color_optical_frame'
N_SAMPLES = 10

class DetObjectsToBase(Node):
    def __init__(self):
        super().__init__('detObjects_to_base_rpy')

        # State
        self.prev_seq_n_det_objs = 0
        self.number_of_detected_objects = 0
        self.detected_objects = defaultdict(dict)
        self.transformed_detected_objects_to_base = defaultdict(dict)
        self.new_det_objects_pose_received = False
        self.are_new_det_objects_transformed_to_base = False
        self.det_objects_pose_available = False
        #self.last_msg_time = 0
        self.last_msg_time = Time(nanoseconds=0) 

        self.class_ids_to_obj_names = {
            1: "crazyflie",
            2: "multimeter",
            3: "hard_candy",
        }

        # In __init__
        self.is_robot_in_motion = False
        #self.last_msg_time = Time(nanoseconds=1764802380606764190)

        self.last_msg_time = self.get_clock().now()  # Better than Time(clock_type=ClockType.ROS_TIME) – uses node's clock directly
        self.time_out_duration = Duration(seconds=5.0)

        # TF2
        #self.tf_buffer = tf2_ros.Buffer() 
        self.tf_buffer = tf2_ros.Buffer(cache_time=Duration(seconds=10.0))
        self.tf_listener = tf2_ros.TransformListener(self.tf_buffer, self)
        self.tf_broadcaster = tf2_ros.TransformBroadcaster(self)

        # Subs
        self.create_subscription(Detection3DArray, '/pose_estimation/detected_objects',self.detected_objects_callback, 10)


        self.create_subscription(RobotMsg, '/xarm/robot_states', self.fp_xArm_status_callback, 10)

        # Pub
        self.pub = self.create_publisher(String, '/transformed_detected_objects', 10)

        # Timer (optional place to do periodic work if needed)
        # self.create_timer(0.5, self.check_timeout)  # disabled to match original behavior

        self.get_logger().info("detObjects_to_base_rpy node initialized")

    def fp_xArm_status_callback(self, msg: RobotMsg):
        # Replicates original semantics:
        # if msg.state != 2 => robot in motion; else idle

            # Correct xArm behaviour:
            # 3 = robot actually moving
            # 0 = idle/ready
            # 1 = teaching
            # 2 = error / stop
            # 4 = planning
        if msg.state == 3:
            self.is_robot_in_motion = True
            self.number_of_detected_objects = 0
            self.new_det_objects_pose_received = False
            self.det_objects_pose_available = False
            self.are_new_det_objects_transformed_to_base = False
            self.prev_seq_n_det_objs = 0
            self.detected_objects = defaultdict(dict)
            self.transformed_detected_objects_to_base = defaultdict(dict)
            #self.last_msg_time = Time.from_msg(msg.header.stamp)
            self.last_msg_time = self.get_clock().now()
        else:
            self.is_robot_in_motion = False

    def detected_objects_callback(self, msg: Detection3DArray):
        current_time = self.get_clock().now()
        if (current_time - self.last_msg_time) > self.time_out_duration:
            self.get_logger().warn("Timeout detected – using latest TF data.")
        if self.is_robot_in_motion:
            self.get_logger().info("Robot is in motion.")
            return

        # Gate by timeout as in original (msg.header.stamp.secs > last_msg_time + time_out_duration)
        msg_time = Time.from_msg(msg.header.stamp)
        #if (msg_time - self.last_msg_time) > Duration(seconds=self.time_out_duration):
        if msg_time <= self.last_msg_time:
            return

        det_objects_msg = msg
        self.number_of_detected_objects = len(det_objects_msg.detections)

        if self.number_of_detected_objects == 0:
            self.new_det_objects_pose_received = False
            self.det_objects_pose_available = False
            self.are_new_det_objects_transformed_to_base = False
            self.get_logger().info(f"No Objects Detected in frame '{det_objects_msg.header.frame_id}'")
            self.prev_seq_n_det_objs = 0
            self.detected_objects = defaultdict(dict)
            self.transformed_detected_objects_to_base = defaultdict(dict)
            return

        if self.number_of_detected_objects != self.prev_seq_n_det_objs:
            self.new_det_objects_pose_received = True
            self.det_objects_pose_available = False
            self.are_new_det_objects_transformed_to_base = False
            self.get_logger().info(f"Received {self.number_of_detected_objects} Objects in frame '{det_objects_msg.header.frame_id}'")
            self.prev_seq_n_det_objs = self.number_of_detected_objects

            # Initialize accumulation structures
            self.detected_objects = {
                f"Object_{i}": {
                    "Name": None,
                    "X": 0.0, "Y": 0.0, "Z": 0.0,
                    "dX": 0.0, "dY": 0.0, "dZ": 0.0, "dW": 0.0,
                    "samples_collected": 0
                }
                for i in range(1, self.number_of_detected_objects + 1)
            }

            self.transformed_detected_objects_to_base = {
                f"Object_{i}": {
                    "Name": None,
                    "X": 0.0, "Y": 0.0, "Z": 0.0,
                    "dX": 0.0, "dY": 0.0, "dZ": 0.0, "dW": 0.0,
                    "Roll": 0.0, "Pitch": 0.0, "Yaw": 0.0, "Grasp": False
                }
                for i in range(1, self.number_of_detected_objects + 1)
            }
            return

        # Continue accumulating samples until N_SAMPLES
        if self.new_det_objects_pose_received:
            for i, det in enumerate(det_objects_msg.detections):
                obj_key = f"Object_{i+1}"
                # Map DOPE class id to name
                #obj_name = self.class_ids_to_obj_names.get(det.results[0].id, f"Class_{det.results[0].id}")
                obj_name = self.class_ids_to_obj_names.get(int(det.results[0].hypothesis.class_id), f"Class_{det.results[0].hypothesis.class_id}")
                self.detected_objects[obj_key]["Name"] = obj_name

                pose = det.results[0].pose.pose
                self.detected_objects[obj_key]["X"] += pose.position.x
                self.detected_objects[obj_key]["Y"] += pose.position.y
                self.detected_objects[obj_key]["Z"] += pose.position.z

                self.detected_objects[obj_key]["dX"] += pose.orientation.x
                self.detected_objects[obj_key]["dY"] += pose.orientation.y
                self.detected_objects[obj_key]["dZ"] += pose.orientation.z
                self.detected_objects[obj_key]["dW"] += pose.orientation.w

                self.detected_objects[obj_key]["samples_collected"] = \
                    self.detected_objects[obj_key].get("samples_collected", 0) + 1

            # Compute per-object averages when ready
            ready_count = 0
            for i in range(self.number_of_detected_objects):
                obj_key = f"Object_{i+1}"
                if self.detected_objects[obj_key]["samples_collected"] >= N_SAMPLES:
                    samples = self.detected_objects[obj_key]["samples_collected"]
                    for key in ["X", "Y", "Z", "dX", "dY", "dZ", "dW"]:
                        self.detected_objects[obj_key][key] /= samples
                    self.get_logger().info(f"{obj_key}: {self.detected_objects[obj_key]}")
                    ready_count += 1

            # When all averaged, mark available
            if ready_count == self.number_of_detected_objects:
                self.new_det_objects_pose_received = False
                self.det_objects_pose_available = True

        # Once averaged, perform TF transform and publish/broadcast
        if self.det_objects_pose_available:
            try:
                # Use latest common time between frames (ROS2 tf2 semantics)
                # We will transform PoseStamped directly using buffer.transform
                for i in range(1, self.number_of_detected_objects + 1):
                    obj_key = f"Object_{i}"
                    # Build PoseStamped in camera frame
                    ps = PoseStamped()
                    ps.header.frame_id = CAMERA_FRAME
                    ps.header.stamp = Time().to_msg()  # Use latest to avoid extrapolation
                    #ps.header.stamp = self.get_clock().now().to_msg()
                    ps.pose.position.x = self.detected_objects[obj_key]["X"]
                    ps.pose.position.y = self.detected_objects[obj_key]["Y"]
                    ps.pose.position.z = self.detected_objects[obj_key]["Z"]
                    ps.pose.orientation.x = self.detected_objects[obj_key]["dX"]
                    ps.pose.orientation.y = self.detected_objects[obj_key]["dY"]
                    ps.pose.orientation.z = self.detected_objects[obj_key]["dZ"]
                    ps.pose.orientation.w = self.detected_objects[obj_key]["dW"]


                    # # Check if transform available at stamp; fallback to latest if not
                    # transform_time = Time.from_msg(ps.header.stamp)
                    # #transform_time = self.get_clock().now()

                    # if not self.tf_buffer.can_transform(TARGET_FRAME, CAMERA_FRAME, transform_time, timeout=Duration(seconds=0.0)):
                    #     self.get_logger().warn(f"Transform not ready at {transform_time}. Falling back to latest.")
                    #     ps.header.stamp = Time().to_msg()  # Empty Time() means latest available
                    #     #ps.header.stamp = rclpy.time.Time().to_msg()
                    #     #ps.header.stamp = self.get_clock().now().to_msg()   # use 0 → latest TF



                    # Wait a short time for transform to be available
                    # In ROS2, lookup_transform is typically used; here we transform pose directly
                    object_pose_base = self.tf_buffer.transform(
                        ps,
                        TARGET_FRAME,
                        timeout=rclpy.duration.Duration(seconds=0.05)

                    )

                    # Fill transformed dict
                    self.transformed_detected_objects_to_base[obj_key]["Name"] = self.detected_objects[obj_key]["Name"]
                    self.transformed_detected_objects_to_base[obj_key]["X"] = object_pose_base.pose.position.x
                    self.transformed_detected_objects_to_base[obj_key]["Y"] = object_pose_base.pose.position.y
                    self.transformed_detected_objects_to_base[obj_key]["Z"] = object_pose_base.pose.position.z

                    self.transformed_detected_objects_to_base[obj_key]["dX"] = object_pose_base.pose.orientation.x
                    self.transformed_detected_objects_to_base[obj_key]["dY"] = object_pose_base.pose.orientation.y
                    self.transformed_detected_objects_to_base[obj_key]["dZ"] = object_pose_base.pose.orientation.z
                    self.transformed_detected_objects_to_base[obj_key]["dW"] = object_pose_base.pose.orientation.w

                    roll_rad, pitch_rad, yaw_rad = euler_from_quaternion([
                        self.transformed_detected_objects_to_base[obj_key]["dX"],
                        self.transformed_detected_objects_to_base[obj_key]["dY"],
                        self.transformed_detected_objects_to_base[obj_key]["dZ"],
                        self.transformed_detected_objects_to_base[obj_key]["dW"]
                    ])

                    self.transformed_detected_objects_to_base[obj_key]["Roll"] = math.degrees(roll_rad)
                    self.transformed_detected_objects_to_base[obj_key]["Pitch"] = math.degrees(pitch_rad)
                    self.transformed_detected_objects_to_base[obj_key]["Yaw"] = math.degrees(yaw_rad)

                    # Grasp logic (preserved)
                    # roll_deg = self.transformed_detected_objects_to_base[obj_key]["Roll"]
                    # grasp = False
                    # if roll_deg > 170 or roll_deg < -170:
                    #     grasp = True
                    # elif 0 < roll_deg < 10:
                    #     self.transformed_detected_objects_to_base[obj_key]["Roll"] = 180 - roll_deg
                    #     grasp = True
                    # elif -10 < roll_deg < 0:
                    #     self.transformed_detected_objects_to_base[obj_key]["Roll"] = 180 + roll_deg
                    #     grasp = True
                    # self.transformed_detected_objects_to_base[obj_key]["Grasp"] = grasp

                    # Expanded grasp logic
                    roll_deg = self.transformed_detected_objects_to_base[obj_key]["Roll"]
                    pitch_deg = self.transformed_detected_objects_to_base[obj_key]["Pitch"]
                    yaw_deg   = self.transformed_detected_objects_to_base[obj_key]["Yaw"]

                    grasp = False

                    # Condition 1: Flat orientations (roll near ±180°)
                    if roll_deg > 170 or roll_deg < -170:
                        grasp = True

                    # Condition 2: Flat orientations (roll near 0°, adjusted to near 180°)
                    elif 0 <= roll_deg <= 10:
                        self.transformed_detected_objects_to_base[obj_key]["Roll"] = 180 - roll_deg
                        grasp = True

                    # Condition 3: Flat orientations (roll near 0°, adjusted to near 180°)
                    elif -10 <= roll_deg <= 0:
                        self.transformed_detected_objects_to_base[obj_key]["Roll"] = 180 + roll_deg
                        grasp = True

                    # Condition 4: High pitch angles (object is vertical/upright)
                    # Adjust Roll to 180° for proper gripper approach
                    elif abs(pitch_deg) >= 80:
                        self.transformed_detected_objects_to_base[obj_key]["Roll"] = 180.0
                        grasp = True
                        self.get_logger().info(f"{obj_key}: Grasp condition met - vertical object (Roll adjusted to 180°, Pitch={pitch_deg:.1f}°)")

                    self.transformed_detected_objects_to_base[obj_key]["Grasp"] = grasp

                    if grasp:
                        self.get_logger().info(f"{obj_key}: GRASPABLE - Roll={self.transformed_detected_objects_to_base[obj_key]['Roll']:.1f}°, Pitch={pitch_deg:.1f}°, Yaw={yaw_deg:.1f}°")
                    # (Optional) add pitch/yaw constraints if needed
                    # e.g., only grasp if pitch is near ±90 too:
                    # if grasp and abs(pitch_deg) > 80:
                    #     grasp = True

                self.are_new_det_objects_transformed_to_base = True

                # Broadcast TFs and publish JSON
                if self.are_new_det_objects_transformed_to_base:
                    now = self.get_clock().now().to_msg()
                    for i in range(1, self.number_of_detected_objects + 1):
                        obj_key = f"Object_{i}"
                        # Broadcast transform
                        t = TransformStamped()
                        t.header.stamp = now
                        t.header.frame_id = TARGET_FRAME
                        t.child_frame_id = f"Object_{i}_{self.transformed_detected_objects_to_base[obj_key]['Name']}"
                        t.transform.translation.x = self.transformed_detected_objects_to_base[obj_key]["X"]
                        t.transform.translation.y = self.transformed_detected_objects_to_base[obj_key]["Y"]
                        t.transform.translation.z = self.transformed_detected_objects_to_base[obj_key]["Z"]
                        t.transform.rotation.x = self.transformed_detected_objects_to_base[obj_key]["dX"]
                        t.transform.rotation.y = self.transformed_detected_objects_to_base[obj_key]["dY"]
                        t.transform.rotation.z = self.transformed_detected_objects_to_base[obj_key]["dZ"]
                        t.transform.rotation.w = self.transformed_detected_objects_to_base[obj_key]["dW"]
                        self.tf_broadcaster.sendTransform(t)

                    # Publish the entire JSON once per cycle (same topic as original)
                    self.pub.publish(String(data=json.dumps(self.transformed_detected_objects_to_base)))



                # Update last_msg_time after successful processing
                self.last_msg_time = current_time

            except Exception as e:
                self.get_logger().warn(f"TF transform failed: {str(e)}")
                # Continue gracefully

    # Optional timeout handler (left disabled to match original commented-out behavior)
    # def check_timeout(self):
    #     pass

def main():
    rclpy.init()
    node = DetObjectsToBase()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()