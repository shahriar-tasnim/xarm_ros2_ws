#!/usr/bin/env python3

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
import tf2_geometry_msgs
from xarm_msgs.msg import RobotMsg
from collections import defaultdict
from std_msgs.msg import String



class FoundationPosePublishDetObjectsToBaseRpy(Node):
    def __init__(self):
        super().__init__('fp_publish_detObjects_to_base_rpy')

        # Constants
        self.TARGET_FRAME = "/link_base"
        self.CAMERA_FRAME = "/camera_color_optical_frame"
        self.N_SAMPLES = 10

        # Global variables as class attributes
        self.prev_seq_n_det_objs = 0
        self.number_of_detected_objects = 0
        self.detected_objects = defaultdict(dict)
        self.transformed_detected_objects_to_base = defaultdict(dict)
        self.new_det_objects_pose_received = False
        self.are_new_det_objects_transformed_to_base = False
        self.det_objects_pose_available = False
        #self.class_ids_to_obj_names = {1: "crazyflie", 2: "multimeter", 3: "hard_candy"}

        self.declare_parameter('object_order', 
            ['crazyflie','multimeter', 'hard_candy']
        )
        self.object_order = self.get_parameter('object_order').value

        self.is_robot_in_motion = False
        #self.last_msg_time = Time(seconds=1743184407)
        self.last_msg_time = Time(clock_type=ClockType.ROS_TIME)
        self.time_out_duration = 5.0

        # TF setup
        self.tf_buffer = tf2_ros.Buffer()
        self.tf_listener = tf2_ros.TransformListener(self.tf_buffer, self)
        self.tf_broadcaster = tf2_ros.TransformBroadcaster(self)

        # Subscribers
        # self.detected_objects_sub = self.create_subscription(
        #     PoseArray,
        #     '/Current_OBJ_position_1',
        #     self.detected_objects_callback,
        #     10
        # )

        for idx, name in enumerate(self.object_order, start=1):
            topic = f"/Current_OBJ_position_{idx}"
            self.create_subscription(
                PoseStamped,
                topic,
                lambda msg, obj_key=name: self.detected_objects_callback(msg, obj_key),
                10
            )

        self.xarm_status_sub = self.create_subscription(
            RobotMsg,
            '/xarm/xarm_states',
            self.foundationpose_xArm_status_callback,
            10
        )

        self.pub = self.create_publisher(String, '/transformed_detected_objects', 10) 
        self.new_transformed = False  # Add flag for changes

        self.timer = self.create_timer(0.1, self.main_callback)


    def foundationpose_xArm_status_callback(self, msg):
        if msg.state != 2:
            self.is_robot_in_motion = True
            self.number_of_detected_objects = 0
            self.new_det_objects_pose_received = False
            self.det_objects_pose_available = False
            self.are_new_det_objects_transformed_to_base = False
            self.prev_seq_n_det_objs = 0
            self.detected_objects = defaultdict(dict)
            self.transformed_detected_objects_to_base = defaultdict(dict)
            self.last_msg_time = msg.header.stamp
        else:
            self.is_robot_in_motion = False

    def detected_objects_callback(self, msg: PoseStamped, obj_key: str):
        """Callback function to receive a single Detected Object pose from PoseStamped topic"""
        if not self.is_robot_in_motion:
            # Only process if enough time has passed since last message
            msg_time = Time.from_msg(msg.header.stamp)
            if (msg_time - self.last_msg_time) > Duration(seconds=self.time_out_duration):
                self.last_msg_time = msg_time
                #self.number_of_detected_objects = max(self.number_of_detected_objects, int(obj_key.split("_")[1]))
                self.number_of_detected_objects = len(self.detected_objects)

                # Initialize dicts if first time seeing this object
                if obj_key not in self.detected_objects:
                    self.new_det_objects_pose_received = True
                    self.det_objects_pose_available = False
                    self.are_new_det_objects_transformed_to_base = False
                    self.get_logger().info(f"Received new object in frame '{msg.header.frame_id}'")
                    self.detected_objects[obj_key] = {
                        "Name": None,
                        "X": 0.0, "Y": 0.0, "Z": 0.0,
                        "dX": 0.0, "dY": 0.0, "dZ": 0.0, "dW": 0.0,
                        "samples_collected": 0
                    }
                    self.transformed_detected_objects_to_base[obj_key] = {
                        "Name": None,
                        "X": 0.0, "Y": 0.0, "Z": 0.0,
                        "dX": 0.0, "dY": 0.0, "dZ": 0.0, "dW": 0.0,
                        "Roll": 0.0, "Pitch": 0.0, "Yaw": 0.0, "Grasp": False
                    }

                # Accumulate samples
                self.detected_objects[obj_key]["Name"] = obj_key
                self.detected_objects[obj_key]["X"] += msg.pose.position.x
                self.detected_objects[obj_key]["Y"] += msg.pose.position.y
                self.detected_objects[obj_key]["Z"] += msg.pose.position.z
                self.detected_objects[obj_key]["dX"] += msg.pose.orientation.x
                self.detected_objects[obj_key]["dY"] += msg.pose.orientation.y
                self.detected_objects[obj_key]["dZ"] += msg.pose.orientation.z
                self.detected_objects[obj_key]["dW"] += msg.pose.orientation.w
                self.detected_objects[obj_key]["samples_collected"] += 1
                self.get_logger().debug(f"{obj_key} sample {self.detected_objects[obj_key]['samples_collected']}")


                # Average once enough samples collected
                if self.detected_objects[obj_key]["samples_collected"] >= self.N_SAMPLES:
                    samples = self.detected_objects[obj_key]["samples_collected"]
                    for key in ["X", "Y", "Z", "dX", "dY", "dZ", "dW"]:
                        self.detected_objects[obj_key][key] /= samples
                    self.get_logger().info(f"{obj_key}: {self.detected_objects[obj_key]}")
                    self.new_det_objects_pose_received = False
                    self.det_objects_pose_available = True

        else:
            self.get_logger().info("Robot is in motion.")


    def main_callback(self):
        if self.det_objects_pose_available:
            self.new_transformed = False
            try:
                if not self.are_new_det_objects_transformed_to_base:
                    # Check if transform is available (wait up to 0.5 seconds)
                    if not self.tf_buffer.can_transform(
                        self.TARGET_FRAME, self.CAMERA_FRAME, rclpy.time.Time(seconds=0, nanoseconds=0),
                        timeout=Duration(seconds=10.0)):
                        self.get_logger().warn(
                            f"Transform not available yet between {self.TARGET_FRAME} and {self.CAMERA_FRAME}. Waiting..."
                        )
                        return

                    # Get the latest transform
                    trans = self.tf_buffer.lookup_transform(self.TARGET_FRAME, self.CAMERA_FRAME, rclpy.time.Time(seconds=0, nanoseconds=0))

                    # Iterate over each detected object (crazyflie, multimeter, hard_candy)
                    for obj_key, obj_data in self.detected_objects.items():
                        if self.detected_objects[obj_key]["samples_collected"] >= self.N_SAMPLES:
                            transform_msg = PoseStamped()
                            transform_msg.header.frame_id = self.CAMERA_FRAME
                            transform_msg.header.stamp = trans.header.stamp
                            transform_msg.pose.position.x = obj_data["X"]
                            transform_msg.pose.position.y = obj_data["Y"]
                            transform_msg.pose.position.z = obj_data["Z"]
                            transform_msg.pose.orientation.x = obj_data["dX"]
                            transform_msg.pose.orientation.y = obj_data["dY"]
                            transform_msg.pose.orientation.z = obj_data["dZ"]
                            transform_msg.pose.orientation.w = obj_data["dW"]


                            # Transform the pose to target frame
                            object_pose_base = tf2_geometry_msgs.do_transform_pose(transform_msg, trans)

                            # Store transformed values
                            self.transformed_detected_objects_to_base[obj_key]["Name"] = obj_data["Name"]
                            self.transformed_detected_objects_to_base[obj_key]["X"] = object_pose_base.pose.position.x
                            self.transformed_detected_objects_to_base[obj_key]["Y"] = object_pose_base.pose.position.y
                            self.transformed_detected_objects_to_base[obj_key]["Z"] = object_pose_base.pose.position.z
                            self.transformed_detected_objects_to_base[obj_key]["dX"] = object_pose_base.pose.orientation.x
                            self.transformed_detected_objects_to_base[obj_key]["dY"] = object_pose_base.pose.orientation.y
                            self.transformed_detected_objects_to_base[obj_key]["dZ"] = object_pose_base.pose.orientation.z
                            self.transformed_detected_objects_to_base[obj_key]["dW"] = object_pose_base.pose.orientation.w

                            # Convert quaternion to roll/pitch/yaw
                            roll_rad, pitch_rad, yaw_rad = euler_from_quaternion([
                                self.transformed_detected_objects_to_base[obj_key]["dX"],
                                self.transformed_detected_objects_to_base[obj_key]["dY"],
                                self.transformed_detected_objects_to_base[obj_key]["dZ"],
                                self.transformed_detected_objects_to_base[obj_key]["dW"]
                            ])
                            self.transformed_detected_objects_to_base[obj_key]["Roll"] = math.degrees(roll_rad)
                            self.transformed_detected_objects_to_base[obj_key]["Pitch"] = math.degrees(pitch_rad)
                            self.transformed_detected_objects_to_base[obj_key]["Yaw"] = math.degrees(yaw_rad)
                            self.new_transformed = True  # Mark change
                            # Grasp logic (unchanged)
                            if self.transformed_detected_objects_to_base[obj_key]["Roll"] > 170 \
                                or self.transformed_detected_objects_to_base[obj_key]["Roll"] < -170:
                                self.transformed_detected_objects_to_base[obj_key]["Grasp"] = True
                            elif 0 < self.transformed_detected_objects_to_base[obj_key]["Roll"] < 10:
                                self.transformed_detected_objects_to_base[obj_key]["Roll"] = 180 - self.transformed_detected_objects_to_base[obj_key]["Roll"]
                                self.transformed_detected_objects_to_base[obj_key]["Grasp"] = True
                            elif -10 < self.transformed_detected_objects_to_base[obj_key]["Roll"] < 0:
                                self.transformed_detected_objects_to_base[obj_key]["Roll"] = 180 + self.transformed_detected_objects_to_base[obj_key]["Roll"]
                                self.transformed_detected_objects_to_base[obj_key]["Grasp"] = True

                            self.get_logger().info(f"{obj_key}: {self.transformed_detected_objects_to_base[obj_key]}")

                    self.are_new_det_objects_transformed_to_base = True

                if self.are_new_det_objects_transformed_to_base and self.new_transformed:
                    for obj_key, obj_data in self.transformed_detected_objects_to_base.items():
                        transform_stamped = TransformStamped()
                        transform_stamped.header.stamp = self.get_clock().now().to_msg()
                        transform_stamped.header.frame_id = self.TARGET_FRAME
                        transform_stamped.child_frame_id = "/" + obj_key + "_" + obj_data["Name"]

                        transform_stamped.transform.translation.x = obj_data["X"]
                        transform_stamped.transform.translation.y = obj_data["Y"]
                        transform_stamped.transform.translation.z = obj_data["Z"]
                        transform_stamped.transform.rotation.x = obj_data["dX"]
                        transform_stamped.transform.rotation.y = obj_data["dY"]
                        transform_stamped.transform.rotation.z = obj_data["dZ"]
                        transform_stamped.transform.rotation.w = obj_data["dW"]

                        self.tf_broadcaster.send_transform(transform_stamped)

                    # Publish JSON string of all transformed objects (remapped to "Object_{i}" keys)
                    transformed_json = {}
                    for i, obj_key in enumerate(sorted(self.transformed_detected_objects_to_base.keys()), 1):
                        transformed_json[f"Object_{i}"] = self.transformed_detected_objects_to_base[obj_key]
                    self.pub.publish(String(data=json.dumps(transformed_json)))
                    self.get_logger().info(f"Published transformed objects: {transformed_json}")

            except (tf2_ros.LookupException, tf2_ros.ConnectivityException, tf2_ros.ExtrapolationException) as e:
                self.get_logger().warn(
                    f"Failed to lookup or apply transform from {self.CAMERA_FRAME} to {self.TARGET_FRAME}: {str(e)}. Will retry in next cycle."
                )


def main(args=None):
    rclpy.init(args=args)
    node = FoundationPosePublishDetObjectsToBaseRpy()
    rclpy.spin(node)
    rclpy.shutdown()

if __name__ == '__main__':
    main()