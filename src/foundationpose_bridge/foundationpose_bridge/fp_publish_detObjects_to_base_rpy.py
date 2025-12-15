#!/usr/bin/env python3
"""
MODIFIED VERSION - fp_publish_detObjects_to_base_rpy.py
Changes for Anomaly Detection Continuous Loop:
1. Added class_id 99 for anomaly objects
2. Pass through anomaly score from detection
3. Track IsAnomaly flag in transformed objects
4. Forward anomaly result to grasp node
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
from std_msgs.msg import String, Bool, Float32  # ADDED Bool, Float32


# Constants
TARGET_FRAME = 'link_base'
CAMERA_FRAME = 'camera_color_optical_frame'
N_SAMPLES = 50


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
        
        self.last_robot_motion_time = None
        self.time_out_duration_sec = 5.0

        # ============ MODIFIED: Added class_id 99 for anomaly ============
        self.class_ids_to_obj_names = {
            1: "square",
            2: "rectangle",
            3: "multimeter",
            99: "anomaly",  # NEW: Anomaly/defective objects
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
        
        # ============ NEW: Subscribe to robot ready signal ============
        self.create_subscription(
            Bool,
            '/robot/ready_for_detection',
            self.robot_ready_callback,
            10
        )

        # Publisher
        self.pub = self.create_publisher(String, '/transformed_detected_objects', 10)
        
        # ============ NEW: Forward anomaly result to grasp node ============
        # (This passes through the anomaly classification)
        self.anomaly_result_pub = self.create_publisher(String, '/anomaly_detection/result_forwarded', 10)

        # Timer for continuous TF broadcasting
        self.broadcast_timer = self.create_timer(0.1, self.broadcast_transforms)
        
        # ============ NEW: Anomaly tracking variables ============
        self.current_anomaly_score = 0.0
        self.current_is_anomaly = False
        self.robot_ready_for_detection = True

        self.get_logger().info("detObjects_to_base_rpy node initialized (with anomaly support)")

    # ============ NEW: Robot ready callback ============
    def robot_ready_callback(self, msg: Bool):
        """Track when robot is ready for new detection"""
        if msg.data:
            self.robot_ready_for_detection = True
            self.get_logger().info("Robot ready - accepting new detections")
            # Reset state for new detection cycle
            self._reset_detection_state()

    def fp_xArm_status_callback(self, msg: RobotMsg):
        """Track robot motion state."""
        if msg.state == 3:  # Robot is moving
            if not self.is_robot_in_motion:
                self.get_logger().info("Robot started moving - resetting detection state")
                self.is_robot_in_motion = True
                self._reset_detection_state()
                self.last_robot_motion_time = self.get_clock().now()
        else:
            if self.is_robot_in_motion:
                self.get_logger().info("Robot stopped moving - will accept detections after timeout")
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
        # Reset anomaly tracking
        self.current_anomaly_score = 0.0
        self.current_is_anomaly = False

    def detected_objects_callback(self, msg: Detection3DArray):
        """Process detected objects from FoundationPose."""
        # Don't process while robot is moving
        if self.is_robot_in_motion:
            return

        # Handle time comparison properly
        if self.last_robot_motion_time is not None:
            current_time = self.get_clock().now()
            time_since_motion_sec = (current_time - self.last_robot_motion_time).nanoseconds / 1e9
            
            if time_since_motion_sec < self.time_out_duration_sec:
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
            # ============ MODIFIED: Added anomaly tracking fields ============
            self.detected_objects = {
                f"Object_{i}": {
                    "Name": None,
                    "X": 0.0, "Y": 0.0, "Z": 0.0,
                    "dX": 0.0, "dY": 0.0, "dZ": 0.0, "dW": 0.0,
                    "samples_collected": 0,
                    "class_id": 0,  # NEW: Track class_id
                    "anomaly_score": 0.0,  # NEW: Track anomaly score
                    "is_anomaly": False,  # NEW: Track anomaly flag
                }
                for i in range(1, num_detected + 1)
            }

            self.transformed_detected_objects_to_base = {
                f"Object_{i}": {
                    "Name": None,
                    "X": 0.0, "Y": 0.0, "Z": 0.0,
                    "dX": 0.0, "dY": 0.0, "dZ": 0.0, "dW": 0.0,
                    "Roll": 0.0, "Pitch": 0.0, "Yaw": 0.0, 
                    "Grasp": False,
                    "IsAnomaly": False,  # NEW: Anomaly flag
                    "AnomalyScore": 0.0,  # NEW: Anomaly score
                }
                for i in range(1, num_detected + 1)
            }

        # Accumulate samples
        if self.new_det_objects_pose_received and not self.det_objects_pose_available:
            for i, det in enumerate(det_objects_msg.detections):
                obj_key = f"Object_{i+1}"
                
                # Get object name from class ID
                class_id = int(det.results[0].hypothesis.class_id)
                obj_name = self.class_ids_to_obj_names.get(class_id, f"Class_{class_id}")
                self.detected_objects[obj_key]["Name"] = obj_name
                
                # ============ NEW: Track class_id and anomaly score ============
                self.detected_objects[obj_key]["class_id"] = class_id
                self.detected_objects[obj_key]["is_anomaly"] = (class_id == 99)
                
                # Get anomaly score from hypothesis.score
                anomaly_score = float(det.results[0].hypothesis.score)
                self.detected_objects[obj_key]["anomaly_score"] = anomaly_score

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
                    
                    # ============ NEW: Log anomaly status ============
                    is_anomaly = self.detected_objects[obj_key]["is_anomaly"]
                    score = self.detected_objects[obj_key]["anomaly_score"]
                    status = "ANOMALY" if is_anomaly else "GOOD"
                    
                    self.get_logger().info(
                        f"{obj_key} ({self.detected_objects[obj_key]['Name']}): "
                        f"Averaged {samples} samples - {status} (score: {score:.3f})"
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
                ps.header.stamp = Time().to_msg()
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

                # ============ NEW: Add anomaly information ============
                self.transformed_detected_objects_to_base[obj_key]["IsAnomaly"] = \
                    self.detected_objects[obj_key]["is_anomaly"]
                self.transformed_detected_objects_to_base[obj_key]["AnomalyScore"] = \
                    self.detected_objects[obj_key]["anomaly_score"]

                # Log with anomaly status
                is_anomaly = self.detected_objects[obj_key]["is_anomaly"]
                anomaly_status = "ANOMALY" if is_anomaly else "GOOD"
                
                if grasp:
                    self.get_logger().info(
                        f"{obj_key}: GRASPABLE [{anomaly_status}] - "
                        f"Roll={self.transformed_detected_objects_to_base[obj_key]['Roll']:.1f}°, "
                        f"Pitch={pitch_deg:.1f}°, Yaw={yaw_deg:.1f}°"
                    )
                else:
                    self.get_logger().warn(
                        f"{obj_key}: NOT GRASPABLE [{anomaly_status}] - "
                        f"Roll={roll_deg:.1f}°, Pitch={pitch_deg:.1f}°, Yaw={yaw_deg:.1f}°"
                    )

            self.are_new_det_objects_transformed_to_base = True
            
            # Publish the transformed objects
            self._publish_transformed_objects()

        except Exception as e:
            self.get_logger().warn(f"TF transform failed: {str(e)}")

    def _check_grasp_feasibility(self, obj_key, roll_deg, pitch_deg, yaw_deg):
        """Determine if object can be grasped based on orientation."""
        grasp = False

        # Condition 1: Flat orientation (roll near ±180°)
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

        return grasp

    def _publish_transformed_objects(self):
        """Publish transformed objects as JSON string"""
        if self.are_new_det_objects_transformed_to_base:
            json_data = json.dumps(self.transformed_detected_objects_to_base)
            self.pub.publish(String(data=json_data))
            
            # ============ NEW: Log anomaly summary ============
            anomaly_count = sum(
                1 for i in range(1, self.number_of_detected_objects + 1)
                if self.transformed_detected_objects_to_base[f"Object_{i}"]["IsAnomaly"]
            )
            good_count = self.number_of_detected_objects - anomaly_count
            
            self.get_logger().info(
                f"Published {self.number_of_detected_objects} transformed objects "
                f"(Good: {good_count}, Anomaly: {anomaly_count})"
            )

    def broadcast_transforms(self):
        """Timer callback to continuously broadcast TF transforms."""
        if not self.are_new_det_objects_transformed_to_base:
            return

        now = self.get_clock().now().to_msg()
        
        for i in range(1, self.number_of_detected_objects + 1):
            obj_key = f"Object_{i}"
            obj_data = self.transformed_detected_objects_to_base.get(obj_key)
            
            if obj_data is None or obj_data.get("Name") is None:
                continue

            # ============ MODIFIED: Include anomaly status in frame name ============
            anomaly_suffix = "_ANOMALY" if obj_data.get("IsAnomaly", False) else "_GOOD"
            
            t = TransformStamped()
            t.header.stamp = now
            t.header.frame_id = TARGET_FRAME
            t.child_frame_id = f"Object_{i}_{obj_data['Name']}{anomaly_suffix}"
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