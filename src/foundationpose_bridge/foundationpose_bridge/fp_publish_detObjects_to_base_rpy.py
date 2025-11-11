#!/usr/bin/env python3

import rclpy
from rclpy.node import Node
from rclpy.duration import Duration
from rclpy.time import Time
import tf2_ros
from tf_transformations import euler_from_quaternion
from geometry_msgs.msg import PoseStamped, TransformStamped, PoseArray
import tf2_geometry_msgs
from xarm_msgs.msg import RobotMsg
from collections import defaultdict
import math
from std_msgs.msg import String
import json

class FoundationPosePublishDetObjectsToBaseRpy(Node):
    def __init__(self):
        super().__init__('detObjects_to_base_rpy')

        # Constants
        self.TARGET_FRAME = '/link_base'
        self.CAMERA_FRAME = '/camera_color_optical_frame'
        self.N_SAMPLES = 50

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
        self.last_msg_time = Time(seconds=1743184407)  # Initial placeholder from original code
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


        self.obj1_sub = self.create_subscription(
            PoseStamped,
            '/Current_OBJ_position_1',
            lambda msg: self.detected_objects_callback(msg, "crazyflie"),
            10
        )

        self.obj2_sub = self.create_subscription(
            PoseStamped,
            '/Current_OBJ_position_2',
            lambda msg: self.detected_objects_callback(msg, "multimeter"),
            10
        )

        self.obj3_sub = self.create_subscription(
            PoseStamped,
            '/Current_OBJ_position_3',
            lambda msg: self.detected_objects_callback(msg, "hard_candy"),
            10
        )

                self.xarm_status_sub = self.create_subscription(
            RobotMsg,
            '/xarm/xarm_states',
            self.foundationpose_xArm_status_callback,
            10
        )

        # Publisher
        self.pub = self.create_publisher(String, '/transformed_detected_objects', 10)

        # Timer for main loop (10 Hz)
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

    #def detected_objects_callback(self, msg):
    def detected_objects_callback(self, msg: PoseStamped, obj_key: str):

        """Callback function to receive the Detected Objects pose from the topic"""
        if not self.is_robot_in_motion:
            if msg.header.stamp > self.last_msg_time + Duration(seconds=self.time_out_duration):
                self.number_of_detected_objects = len(msg.poses)

                if self.number_of_detected_objects == 0:
                    self.new_det_objects_pose_received = False
                    self.det_objects_pose_available = False
                    self.are_new_det_objects_transformed_to_base = False
                    self.get_logger().info(f"No Objects Detected in frame '{msg.header.frame_id}'")
                    self.prev_seq_n_det_objs = 0
                    self.detected_objects = defaultdict(dict)
                    self.transformed_detected_objects_to_base = defaultdict(dict)

                else:
                    if self.number_of_detected_objects != self.prev_seq_n_det_objs:
                        self.new_det_objects_pose_received = True
                        self.det_objects_pose_available = False
                        self.are_new_det_objects_transformed_to_base = False
                        self.get_logger().info(f"Received {self.number_of_detected_objects} Objects in frame '{msg.header.frame_id}'")
                        self.prev_seq_n_det_objs = self.number_of_detected_objects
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

                    else:
                        if self.new_det_objects_pose_received:
                            for i, pose in enumerate(msg.poses):
                                # Assuming class IDs correspond to index + 1; adjust if FoundationPose provides IDs differently
                                #self.detected_objects[f"Object_{i+1}"]["Name"] = self.class_ids_to_obj_names[i+1]
                                self.detected_objects[f"Object_{i+1}"]["Name"] = self.object_order[i]
                                self.detected_objects[f"Object_{i+1}"]["X"] += pose.position.x
                                self.detected_objects[f"Object_{i+1}"]["Y"] += pose.position.y
                                self.detected_objects[f"Object_{i+1}"]["Z"] += pose.position.z

                                self.detected_objects[f"Object_{i+1}"]["dX"] += pose.orientation.x
                                self.detected_objects[f"Object_{i+1}"]["dY"] += pose.orientation.y
                                self.detected_objects[f"Object_{i+1}"]["dZ"] += pose.orientation.z
                                self.detected_objects[f"Object_{i+1}"]["dW"] += pose.orientation.w
                                self.detected_objects[f"Object_{i+1}"]["samples_collected"] = self.detected_objects[f"Object_{i+1}"].get("samples_collected", 0) + 1

                            all_samples_collected = True
                            for i in range(self.number_of_detected_objects):
                                if self.detected_objects[f"Object_{i+1}"]["samples_collected"] >= self.N_SAMPLES:
                                    # Calculate averages for this object
                                    samples = self.detected_objects[f"Object_{i+1}"]["samples_collected"]
                                    for key in ["X", "Y", "Z", "dX", "dY", "dZ", "dW"]:
                                        self.detected_objects[f"Object_{i+1}"][key] /= samples

                                    self.get_logger().info(f"Object_{str(i+1)}: {self.detected_objects['Object_'+str(i+1)]}")
                                else:
                                    all_samples_collected = False

                            if all_samples_collected:
                                self.new_det_objects_pose_received = False
                                self.det_objects_pose_available = True
        elif self.is_robot_in_motion:
            self.get_logger().info("Robot is in motion.")

    def main_callback(self):
        if self.det_objects_pose_available:
            try:
                if not self.are_new_det_objects_transformed_to_base:
                    # Check if transform is available (wait up to 0.5 seconds)
                    if not self.tf_buffer.can_transform(self.TARGET_FRAME, self.CAMERA_FRAME, Time(), timeout=Duration(seconds=0.5)):
                        self.get_logger().warn("Transform not available yet between {} and {}. Waiting...".format(self.TARGET_FRAME, self.CAMERA_FRAME))
                        return

                    # Get the latest transform
                    trans = self.tf_buffer.lookup_transform(self.TARGET_FRAME, self.CAMERA_FRAME, Time())

                    for i in range(1, self.number_of_detected_objects + 1):
                        transform_msg = PoseStamped()
                        transform_msg.header.frame_id = self.CAMERA_FRAME
                        transform_msg.header.stamp = trans.header.stamp  # Use the transform's timestamp for consistency
                        transform_msg.pose.position.x = self.detected_objects[f"Object_{i}"]["X"]
                        transform_msg.pose.position.y = self.detected_objects[f"Object_{i}"]["Y"]
                        transform_msg.pose.position.z = self.detected_objects[f"Object_{i}"]["Z"]

                        transform_msg.pose.orientation.x = self.detected_objects[f"Object_{i}"]["dX"]
                        transform_msg.pose.orientation.y = self.detected_objects[f"Object_{i}"]["dY"]
                        transform_msg.pose.orientation.z = self.detected_objects[f"Object_{i}"]["dZ"]
                        transform_msg.pose.orientation.w = self.detected_objects[f"Object_{i}"]["dW"]

                        # Transform the pose to target frame
                        object_pose_base = tf2_geometry_msgs.do_transform_pose(transform_msg, trans)

                        self.transformed_detected_objects_to_base[f"Object_{i}"]["Name"] = self.detected_objects[f"Object_{i}"]["Name"]
                        self.transformed_detected_objects_to_base[f"Object_{i}"]["X"] = object_pose_base.pose.position.x
                        self.transformed_detected_objects_to_base[f"Object_{i}"]["Y"] = object_pose_base.pose.position.y
                        self.transformed_detected_objects_to_base[f"Object_{i}"]["Z"] = object_pose_base.pose.position.z

                        self.transformed_detected_objects_to_base[f"Object_{i}"]["dX"] = object_pose_base.pose.orientation.x
                        self.transformed_detected_objects_to_base[f"Object_{i}"]["dY"] = object_pose_base.pose.orientation.y
                        self.transformed_detected_objects_to_base[f"Object_{i}"]["dZ"] = object_pose_base.pose.orientation.z
                        self.transformed_detected_objects_to_base[f"Object_{i}"]["dW"] = object_pose_base.pose.orientation.w

                        roll_rad, pitch_rad, yaw_rad = euler_from_quaternion([
                            self.transformed_detected_objects_to_base[f"Object_{i}"]["dX"],
                            self.transformed_detected_objects_to_base[f"Object_{i}"]["dY"],
                            self.transformed_detected_objects_to_base[f"Object_{i}"]["dZ"],
                            self.transformed_detected_objects_to_base[f"Object_{i}"]["dW"]
                        ])

                        self.transformed_detected_objects_to_base[f"Object_{i}"]["Roll"] = math.degrees(roll_rad)
                        self.transformed_detected_objects_to_base[f"Object_{i}"]["Pitch"] = math.degrees(pitch_rad)
                        self.transformed_detected_objects_to_base[f"Object_{i}"]["Yaw"] = math.degrees(yaw_rad)

                        if self.transformed_detected_objects_to_base[f"Object_{i}"]["Roll"] > 170 \
                            or self.transformed_detected_objects_to_base[f"Object_{i}"]["Roll"] < -170:
                            self.transformed_detected_objects_to_base[f"Object_{i}"]["Grasp"] = True
                        elif 0 < self.transformed_detected_objects_to_base[f"Object_{i}"]["Roll"] < 10:
                            self.transformed_detected_objects_to_base[f"Object_{i}"]["Roll"] = 180 - self.transformed_detected_objects_to_base[f"Object_{i}"]["Roll"]
                            self.transformed_detected_objects_to_base[f"Object_{i}"]["Grasp"] = True
                        elif -10 < self.transformed_detected_objects_to_base[f"Object_{i}"]["Roll"] < 0:
                            self.transformed_detected_objects_to_base[f"Object_{i}"]["Roll"] = 180 + self.transformed_detected_objects_to_base[f"Object_{i}"]["Roll"]
                            self.transformed_detected_objects_to_base[f"Object_{i}"]["Grasp"] = True

                        self.get_logger().info(f"Object_{str(i)}: {self.transformed_detected_objects_to_base['Object_'+str(i)]}")

                    self.are_new_det_objects_transformed_to_base = True

                if self.are_new_det_objects_transformed_to_base:
                    for i in range(1, self.number_of_detected_objects + 1):
                        transform_stamped = TransformStamped()
                        transform_stamped.header.stamp = self.get_clock().now()
                        transform_stamped.header.frame_id = self.TARGET_FRAME
                        transform_stamped.child_frame_id = "/" + "Object_" + str(i) + "_" + self.transformed_detected_objects_to_base[f"Object_{i}"]["Name"]

                        transform_stamped.transform.translation.x = self.transformed_detected_objects_to_base[f"Object_{i}"]["X"]
                        transform_stamped.transform.translation.y = self.transformed_detected_objects_to_base[f"Object_{i}"]["Y"]
                        transform_stamped.transform.translation.z = self.transformed_detected_objects_to_base[f"Object_{i}"]["Z"]

                        transform_stamped.transform.rotation.x = self.transformed_detected_objects_to_base[f"Object_{i}"]["dX"]
                        transform_stamped.transform.rotation.y = self.transformed_detected_objects_to_base[f"Object_{i}"]["dY"]
                        transform_stamped.transform.rotation.z = self.transformed_detected_objects_to_base[f"Object_{i}"]["dZ"]
                        transform_stamped.transform.rotation.w = self.transformed_detected_objects_to_base[f"Object_{i}"]["dW"]

                        self.tf_broadcaster.send_transform(transform_stamped)

                    self.pub.publish(String(data=json.dumps(self.transformed_detected_objects_to_base)))

            except (tf2_ros.LookupException, tf2_ros.ConnectivityException, tf2_ros.ExtrapolationException) as e:
                self.get_logger().warn(f"Failed to lookup or apply transform from {self.CAMERA_FRAME} to {self.TARGET_FRAME}: {str(e)}. Will retry in next cycle.")

def main(args=None):
    rclpy.init(args=args)
    node = FoundationPosePublishDetObjectsToBaseRpy()
    rclpy.spin(node)
    rclpy.shutdown()

if __name__ == '__main__':
    main()