#!/usr/bin/env python3
"""
FIXED VERSION v2 - fp_publish_detObjects_to_base_rpy.py
Key fixes:
1. Fixed clock type mismatch: Use None initially, set from node's clock on first callback
2. Use float seconds for time comparison instead of Duration object
3. Continue processing after init (don't skip first sample)
4. Proper synchronization with grasp node via is_robot_in_motion
"""

import rclpy
import math
import json
import tf2_ros
import tf2_geometry_msgs

from rclpy.node import Node
from rclpy.time import Time
from rclpy.duration import Duration
from tf_transformations import euler_from_quaternion
from geometry_msgs.msg import PoseStamped, TransformStamped
from vision_msgs.msg import Detection3DArray
from xarm_msgs.msg import RobotMsg
from collections import defaultdict
from std_msgs.msg import String


# Constants
TARGET_FRAME = 'link_base'
CAMERA_FRAME = 'camera_color_optical_frame'
N_SAMPLES = 20


class DetObjectsToBase(Node):
    def __init__(self):
        super().__init__('detObjects_to_base_rpy')

        # State variables
        self.prev_seq_n_det_objs = 0
        self.number_of_detected_objects = 0
        self.detected_objects = defaultdict(dict)
        self.transformed_detected_objects_to_base = defaultdict(dict)
        
        # State machine flags
        self.new_det_objects_pose_received = False
        self.are_new_det_objects_transformed_to_base = False
        self.det_objects_pose_available = False
        
        # Robot motion tracking
        self.is_robot_in_motion = False
        
        # FIX: Initialize to None instead of Time(nanoseconds=0)
        # This avoids the clock type mismatch error when comparing times
        # Will be set to node's clock time on first robot status callback
        self.last_robot_motion_time = None
        self.time_out_duration_sec = 5.0  # Use float seconds for comparison

        self.class_ids_to_obj_names = {
            1: "cylinder" ,
            2: "rectangle" ,
            3: "square" ,
            }

        # TF2
        self.tf_buffer = tf2_ros.Buffer(cache_time=Duration(seconds=10.0))
        self.tf_listener = tf2_ros.TransformListener(self.tf_buffer, self)
        self.tf_broadcaster = tf2_ros.TransformBroadcaster(self)

        # Subscriptions
        self.create_subscription(
            Detection3DArray, 
            '/pose_estimation/detected_objects',
            self.detected_objects_callback, 
            10
        )
        self.create_subscription(
            RobotMsg, 
            '/xarm/robot_states', 
            self.fp_xArm_status_callback, 
            10
        )

        # Publisher
        self.pub = self.create_publisher(String, '/transformed_detected_objects', 10)

        # Timer for continuous TF broadcasting (like ROS1 version)
        self.broadcast_timer = self.create_timer(0.1, self.broadcast_transforms)

        self.get_logger().info("detObjects_to_base_rpy node initialized (FIXED v2)")

    def fp_xArm_status_callback(self, msg: RobotMsg):
        """
        Track robot motion state.
        When robot starts moving, reset all detection state.
        When robot stops, allow new detections after timeout.
        
        xArm ROS2 states:
        - 0 = idle/ready
        - 1 = teaching
        - 2 = error/stop  
        - 3 = moving
        - 4 = planning
        """
        if msg.state == 3:  # Robot is moving
            if not self.is_robot_in_motion:
                # Just started moving - reset everything
                self.get_logger().info("Robot started moving - resetting detection state")
                self.is_robot_in_motion = True
                self._reset_detection_state()
                # FIX: Use node's clock to ensure same clock type
                self.last_robot_motion_time = self.get_clock().now()
        else:
            if self.is_robot_in_motion:
                # Just stopped moving
                self.get_logger().info("Robot stopped moving - will accept detections after timeout")
                # FIX: Update time when robot stops too
                self.last_robot_motion_time = self.get_clock().now()
            self.is_robot_in_motion = False

    def _reset_detection_state(self):
        """Reset all detection-related state variables"""
        self.number_of_detected_objects = 0
        self.new_det_objects_pose_received = False
        self.det_objects_pose_available = False
        self.are_new_det_objects_transformed_to_base = False
        self.prev_seq_n_det_objs = 0
        self.detected_objects = defaultdict(dict)
        self.transformed_detected_objects_to_base = defaultdict(dict)

    def detected_objects_callback(self, msg: Detection3DArray):
        """
        Process detected objects from FoundationPose.
        Accumulates N_SAMPLES samples, averages them, transforms to base frame.
        """
        # Don't process while robot is moving
        if self.is_robot_in_motion:
            return

        # FIX: Handle time comparison properly
        # If last_robot_motion_time is None, this is first run - allow processing
        if self.last_robot_motion_time is not None:
            current_time = self.get_clock().now()
            # FIX: Convert to float seconds to avoid Duration comparison issues
            time_since_motion_sec = (current_time - self.last_robot_motion_time).nanoseconds / 1e9
            
            if time_since_motion_sec < self.time_out_duration_sec:
                # Still within timeout period after robot motion
                return

        det_objects_msg = msg
        num_detected = len(det_objects_msg.detections)

        # Handle case: No objects detected
        if num_detected == 0:
            if self.number_of_detected_objects > 0:
                self.get_logger().info(f"No Objects Detected in frame '{det_objects_msg.header.frame_id}'")
            self._reset_detection_state()
            return

        # Handle case: Number of objects changed - reinitialize
        if num_detected != self.prev_seq_n_det_objs:
            self.get_logger().info(
                f"Received {num_detected} Objects in frame '{det_objects_msg.header.frame_id}'"
            )
            self.prev_seq_n_det_objs = num_detected
            self.number_of_detected_objects = num_detected
            self.new_det_objects_pose_received = True
            self.det_objects_pose_available = False
            self.are_new_det_objects_transformed_to_base = False

            # Initialize accumulation structures
            self.detected_objects = {
                f"Object_{i}": {
                    "Name": None,
                    "X": 0.0, "Y": 0.0, "Z": 0.0,
                    "dX": 0.0, "dY": 0.0, "dZ": 0.0, "dW": 0.0,
                    "samples_collected": 0
                }
                for i in range(1, num_detected + 1)
            }

            self.transformed_detected_objects_to_base = {
                f"Object_{i}": {
                    "Name": None,
                    "X": 0.0, "Y": 0.0, "Z": 0.0,
                    "dX": 0.0, "dY": 0.0, "dZ": 0.0, "dW": 0.0,
                    "Roll": 0.0, "Pitch": 0.0, "Yaw": 0.0, "Grasp": False
                }
                for i in range(1, num_detected + 1)
            }
            # FIX: Don't return here - continue to collect first sample
            # (The original code had a return here that was skipping the first sample)

        # Accumulate samples
        if self.new_det_objects_pose_received and not self.det_objects_pose_available:
            for i, det in enumerate(det_objects_msg.detections):
                obj_key = f"Object_{i+1}"
                
                # Get object name from class ID
                class_id = int(det.results[0].hypothesis.class_id)
                obj_name = self.class_ids_to_obj_names.get(class_id, f"Class_{class_id}")
                self.detected_objects[obj_key]["Name"] = obj_name

                # Accumulate pose data
                pose = det.results[0].pose.pose
                self.detected_objects[obj_key]["X"] += pose.position.x
                self.detected_objects[obj_key]["Y"] += pose.position.y
                self.detected_objects[obj_key]["Z"] += pose.position.z
                self.detected_objects[obj_key]["dX"] += pose.orientation.x
                self.detected_objects[obj_key]["dY"] += pose.orientation.y
                self.detected_objects[obj_key]["dZ"] += pose.orientation.z
                self.detected_objects[obj_key]["dW"] += pose.orientation.w
                self.detected_objects[obj_key]["samples_collected"] += 1

            # Check if all objects have enough samples
            all_ready = True
            for i in range(1, self.number_of_detected_objects + 1):
                obj_key = f"Object_{i}"
                samples = self.detected_objects[obj_key]["samples_collected"]
                if samples < N_SAMPLES:
                    all_ready = False
                    break

            # Compute averages when all objects have enough samples
            if all_ready:
                for i in range(1, self.number_of_detected_objects + 1):
                    obj_key = f"Object_{i}"
                    samples = self.detected_objects[obj_key]["samples_collected"]
                    
                    for key in ["X", "Y", "Z", "dX", "dY", "dZ", "dW"]:
                        self.detected_objects[obj_key][key] /= samples
                    
                    self.get_logger().info(
                        f"{obj_key} ({self.detected_objects[obj_key]['Name']}): "
                        f"Averaged {samples} samples"
                    )

                self.new_det_objects_pose_received = False
                self.det_objects_pose_available = True
                
                # Now perform TF transform
                self._transform_to_base_frame()

    def _transform_to_base_frame(self):
        """Transform all detected objects from camera frame to base frame"""
        if not self.det_objects_pose_available:
            return

        try:
            for i in range(1, self.number_of_detected_objects + 1):
                obj_key = f"Object_{i}"
                
                # Build PoseStamped in camera frame
                ps = PoseStamped()
                ps.header.frame_id = CAMERA_FRAME
                ps.header.stamp = Time().to_msg()  # Use time 0 for latest TF
                ps.pose.position.x = self.detected_objects[obj_key]["X"]
                ps.pose.position.y = self.detected_objects[obj_key]["Y"]
                ps.pose.position.z = self.detected_objects[obj_key]["Z"]
                ps.pose.orientation.x = self.detected_objects[obj_key]["dX"]
                ps.pose.orientation.y = self.detected_objects[obj_key]["dY"]
                ps.pose.orientation.z = self.detected_objects[obj_key]["dZ"]
                ps.pose.orientation.w = self.detected_objects[obj_key]["dW"]

                # Transform to base frame
                object_pose_base = self.tf_buffer.transform(
                    ps,
                    TARGET_FRAME,
                    timeout=Duration(seconds=0.5)
                )

                # Store transformed pose
                self.transformed_detected_objects_to_base[obj_key]["Name"] = \
                    self.detected_objects[obj_key]["Name"]
                self.transformed_detected_objects_to_base[obj_key]["X"] = \
                    object_pose_base.pose.position.x
                self.transformed_detected_objects_to_base[obj_key]["Y"] = \
                    object_pose_base.pose.position.y
                self.transformed_detected_objects_to_base[obj_key]["Z"] = \
                    object_pose_base.pose.position.z
                self.transformed_detected_objects_to_base[obj_key]["dX"] = \
                    object_pose_base.pose.orientation.x
                self.transformed_detected_objects_to_base[obj_key]["dY"] = \
                    object_pose_base.pose.orientation.y
                self.transformed_detected_objects_to_base[obj_key]["dZ"] = \
                    object_pose_base.pose.orientation.z
                self.transformed_detected_objects_to_base[obj_key]["dW"] = \
                    object_pose_base.pose.orientation.w

                # Convert quaternion to Euler angles
                roll_rad, pitch_rad, yaw_rad = euler_from_quaternion([
                    self.transformed_detected_objects_to_base[obj_key]["dX"],
                    self.transformed_detected_objects_to_base[obj_key]["dY"],
                    self.transformed_detected_objects_to_base[obj_key]["dZ"],
                    self.transformed_detected_objects_to_base[obj_key]["dW"]
                ])

                roll_deg = math.degrees(roll_rad)
                pitch_deg = math.degrees(pitch_rad)
                yaw_deg = math.degrees(yaw_rad)

                self.transformed_detected_objects_to_base[obj_key]["Roll"] = roll_deg
                self.transformed_detected_objects_to_base[obj_key]["Pitch"] = pitch_deg
                self.transformed_detected_objects_to_base[obj_key]["Yaw"] = yaw_deg

                # Determine grasp feasibility
                grasp = self._check_grasp_feasibility(obj_key, roll_deg, pitch_deg, yaw_deg)
                self.transformed_detected_objects_to_base[obj_key]["Grasp"] = grasp

                if grasp:
                    self.get_logger().info(
                        f"{obj_key}: GRASPABLE - "
                        f"Roll={self.transformed_detected_objects_to_base[obj_key]['Roll']:.1f}°, "
                        f"Pitch={pitch_deg:.1f}°, Yaw={yaw_deg:.1f}°"
                    )
                else:
                    self.get_logger().warn(
                        f"{obj_key}: NOT GRASPABLE - "
                        f"Roll={roll_deg:.1f}°, Pitch={pitch_deg:.1f}°, Yaw={yaw_deg:.1f}°"
                    )

            self.are_new_det_objects_transformed_to_base = True
            
            # Publish the transformed objects ONCE
            self._publish_transformed_objects()

        except Exception as e:
            self.get_logger().warn(f"TF transform failed: {str(e)}")

    def _check_grasp_feasibility(self, obj_key, roll_deg, pitch_deg, yaw_deg):
        """
        Determine if object can be grasped based on orientation.
        Matches original ROS1 logic with extensions for vertical objects.
        """
        grasp = False

        # Condition 1: Flat orientation (roll near ±180°) - gripper pointing down
        if roll_deg > 170 or roll_deg < -170:
            grasp = True

        # Condition 2: Flat orientation (roll near 0°, adjust to ~180°)
        elif 0 <= roll_deg <= 10:
            self.transformed_detected_objects_to_base[obj_key]["Roll"] = 180 - roll_deg
            grasp = True

        # Condition 3: Flat orientation (roll near 0° from negative side)
        elif -10 <= roll_deg < 0:
            self.transformed_detected_objects_to_base[obj_key]["Roll"] = 180 + roll_deg
            grasp = True

        # Condition 4: Vertical object (high pitch angle)
        elif abs(pitch_deg) >= 80:
            self.transformed_detected_objects_to_base[obj_key]["Roll"] = 180.0
            grasp = True
            self.get_logger().info(
                f"{obj_key}: Grasp condition met - vertical object "
                f"(Roll adjusted to 180°, Pitch={pitch_deg:.1f}°)"
            )
        # Condition 5: Flat object with roll near ±90° (like square lying flat)
        elif (80 <= roll_deg <= 100) or (-100 <= roll_deg <= -80):
            if abs(pitch_deg) <= 15:  # Confirm it's flat, not tilted
                self.transformed_detected_objects_to_base[obj_key]["Roll"] = 180.0
                grasp = True
                self.get_logger().info(
                    f"{obj_key}: Grasp condition met - flat object with 90° roll "
                    f"(Roll adjusted to 180°, Pitch={pitch_deg:.1f}°)"
                )

        return grasp

    def _publish_transformed_objects(self):
        """Publish transformed objects as JSON string"""
        if self.are_new_det_objects_transformed_to_base:
            json_data = json.dumps(self.transformed_detected_objects_to_base)
            self.pub.publish(String(data=json_data))
            self.get_logger().info(
                f"Published {self.number_of_detected_objects} transformed objects"
            )

    def broadcast_transforms(self):
        """
        Timer callback to continuously broadcast TF transforms.
        This matches the ROS1 behavior where transforms are broadcast in the main loop.
        """
        if not self.are_new_det_objects_transformed_to_base:
            return

        now = self.get_clock().now().to_msg()
        
        for i in range(1, self.number_of_detected_objects + 1):
            obj_key = f"Object_{i}"
            obj_data = self.transformed_detected_objects_to_base.get(obj_key)
            
            if obj_data is None or obj_data.get("Name") is None:
                continue

            t = TransformStamped()
            t.header.stamp = now
            t.header.frame_id = TARGET_FRAME
            t.child_frame_id = f"Object_{i}_{obj_data['Name']}"
            t.transform.translation.x = obj_data["X"]
            t.transform.translation.y = obj_data["Y"]
            t.transform.translation.z = obj_data["Z"]
            t.transform.rotation.x = obj_data["dX"]
            t.transform.rotation.y = obj_data["dY"]
            t.transform.rotation.z = obj_data["dZ"]
            t.transform.rotation.w = obj_data["dW"]
            
            self.tf_broadcaster.sendTransform(t)


def main():
    rclpy.init()
    node = DetObjectsToBase()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()