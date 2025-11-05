#!/usr/bin/env python3
"""
foundationpose_grasp_bridge.py

Robust foundationpose_grasp_bridge for ROS2 Humble with parameterized
motion poses and gripper constants exposed as node attributes.
"""
from __future__ import annotations
import copy
import json
import math
import time
from typing import Dict, Optional, Sequence, List

import rclpy
from rclpy.node import Node
from rclpy.time import Time as RclpyTime
from rclpy.duration import Duration
from rclpy.logging import LoggingSeverity

from geometry_msgs.msg import Pose, PoseStamped, TransformStamped
from std_msgs.msg import String
from xarm_msgs.msg import RobotMsg
from tf_transformations import euler_from_quaternion
from tf2_ros import Buffer, TransformListener, TransformBroadcaster, TransformException, LookupException, ConnectivityException, ExtrapolationException
from tf2_geometry_msgs import do_transform_pose

DEFAULT_INSPECTION_POSE = [0.100155762, -0.017557951, 0.319199799, 3.048767003, -0.504771996, 0.016627996]
DEFAULT_PARALLEL_POSE = [0.298326263, -0.043865643, 0.403236969, -3.121592654, -0.000306009, -0.709524006]
DEFAULT_DROP_BOX_PRE_POSE = [0.002136130, -0.244775543, 0.229525467, 3.121592654, -0.113416993, -1.539234002]
DEFAULT_DROP_BOX_POSE = [0.016955828, -0.346687164, 0.172459763, 3.121592654, -0.099458006, -1.499124992]
DEFAULT_SAFE_TRAVEL_POSE = [0.365, -0.164, 0.175, 3.142, 0.000, 0.677]
DEFAULT_GRIPPER_OPEN = 0.085
DEFAULT_GRIPPER_CLOSE = 0.046

class FoundationPoseGraspBridge(Node):
    def __init__(self):
        super().__init__('foundationpose_grasp_bridge')

        # TF
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        self.tf_broadcaster = TransformBroadcaster(self)

        # Core params (existing)
        self.declare_parameter('foundationpose_topics', ['/Current_OBJ_position_1', '/Current_OBJ_position_2', '/Current_OBJ_position_3'])
        self.declare_parameter('camera_frame_candidates', ['camera_color_optical_frame', 'camera_depth_optical_frame', 'camera_color_frame', 'camera_link'])
        self.declare_parameter('camera_frame', 'camera_link')
        self.declare_parameter('robot_base_frame', 'link_base')
        self.declare_parameter('publish_topic', '/transformed_detected_objects')
        self.declare_parameter('robot_state_topic', '/xarm/xarm_states')
        self.declare_parameter('n_samples', 2)
        self.declare_parameter('sample_timeout', 5.0)
        self.declare_parameter('broadcast_rate_hz', 10.0)
        self.declare_parameter('pre_grasp_distance_m', 0.10)
        self.declare_parameter('log_level', 'INFO')

        self.is_robot_in_motion = False
        self.last_robot_msg_time = None

        broadcast_rate = self.get_parameter('broadcast_rate_hz').value
        if broadcast_rate <= 0.0:
            broadcast_rate = 5.0  # sensible fallback

        # Periodic timer
        self.timer = self.create_timer(1.0 / broadcast_rate, self._timer_cb)

        # New motion / gripper params declared here with defaults
        self.declare_parameter('inspection_pose', DEFAULT_INSPECTION_POSE)
        self.declare_parameter('parallel_pose', DEFAULT_PARALLEL_POSE)
        self.declare_parameter('drop_box_pre_pose', DEFAULT_DROP_BOX_PRE_POSE)
        self.declare_parameter('drop_box_pose', DEFAULT_DROP_BOX_POSE)
        self.declare_parameter('safe_travel_pose', DEFAULT_SAFE_TRAVEL_POSE)
        self.declare_parameter('gripper_open_meters', float(DEFAULT_GRIPPER_OPEN))
        self.declare_parameter('gripper_close_meters', float(DEFAULT_GRIPPER_CLOSE))

        # Read parameters
        self.foundationpose_topics = self._read_string_list_param('foundationpose_topics', ['/Current_OBJ_position_1','/Current_OBJ_position_2','/Current_OBJ_position_3'])
        self.camera_frame_candidates = self.get_parameter('camera_frame_candidates').get_parameter_value().string_array_value
        self.camera_frame = self._read_param_str('camera_frame', 'camera_link').lstrip('/')
        self.robot_base_frame = self._read_param_str('robot_base_frame', 'link_base').lstrip('/')
        self.publish_topic = self._read_param_str('publish_topic', '/transformed_detected_objects')
        self.robot_state_topic = self._read_param_str('robot_state_topic', '/xarm/xarm_states')
        self.N_SAMPLES = int(self.get_parameter('n_samples').get_parameter_value().integer_value)
        self.sample_timeout = float(self.get_parameter('sample_timeout').get_parameter_value().double_value)
        self.broadcast_rate_hz = float(self.get_parameter('broadcast_rate_hz').get_parameter_value().double_value)
        self.pre_grasp_distance = float(self.get_parameter('pre_grasp_distance_m').get_parameter_value().double_value)

        # Read motion/gripper params into attributes
        self.inspection_pose = self._read_pose_param('inspection_pose', DEFAULT_INSPECTION_POSE)
        self.parallel_pose = self._read_pose_param('parallel_pose', DEFAULT_PARALLEL_POSE)
        self.drop_box_pre_pose = self._read_pose_param('drop_box_pre_pose', DEFAULT_DROP_BOX_PRE_POSE)
        self.drop_box_pose = self._read_pose_param('drop_box_pose', DEFAULT_DROP_BOX_POSE)
        self.safe_travel_pose = self._read_pose_param('safe_travel_pose', DEFAULT_SAFE_TRAVEL_POSE)
        self.gripper_open_meters = self._read_float_param('gripper_open_meters', DEFAULT_GRIPPER_OPEN)
        self.gripper_close_meters = self._read_float_param('gripper_close_meters', DEFAULT_GRIPPER_CLOSE)

        # Logger level
        level = self.get_parameter('log_level').get_parameter_value().string_value.upper()
        level_map = {'DEBUG': LoggingSeverity.DEBUG, 'INFO': LoggingSeverity.INFO, 'WARN': LoggingSeverity.WARN, 'ERROR': LoggingSeverity.ERROR, 'FATAL': LoggingSeverity.FATAL}
        self.get_logger().set_level(level_map.get(level, LoggingSeverity.INFO))

        # State
        self.accumulators: Dict[int, Dict] = {}
        self.averaged_ready: Dict[int, bool] = {}
        self.averaged_pose: Dict[int, Optional[Pose]] = {}
        self.transformed_to_base: Dict[int, Optional[Dict]] = {}
        self.is_robot_in_motion = False
        self.last_robot_msg_time = None

        self.get_logger().info(f"Started with camera_candidates={self.camera_frame_candidates} base={self.robot_base_frame} N_SAMPLES={self.N_SAMPLES}")
        self.get_logger().info(f"Loaded poses: inspection={self.inspection_pose}, parallel={self.parallel_pose}, drop_box={self.drop_box_pose}, safe_travel={self.safe_travel_pose}")
        self.get_logger().info(f"Gripper: open={self.gripper_open_meters} close={self.gripper_close_meters}")



        # Initialize accumulators
        for idx, topic in enumerate(self.foundationpose_topics, start=1):
            object_id = self._extract_object_id(topic) or idx
            self._init_accumulator(object_id)

        # Publishers/subscribers
        self.pub = self.create_publisher(String, self.publish_topic, 10)
        self.grasp_pub = self.create_publisher(PoseStamped, '/foundationpose_grasp/grasp_base', 10)
        self.pre_grasp_pub = self.create_publisher(PoseStamped, '/foundationpose_grasp/pre_grasp_base', 10)
        self.create_subscription(RobotMsg, self.robot_state_topic, self.robot_state_callback, 10)

        # Subscribe to detection topics (dynamic type detection)
        available_topics = dict(self.get_topic_names_and_types())
        for idx, topic in enumerate(self.foundationpose_topics, start=1):
            object_id = self._extract_object_id(topic) or idx
            types = available_topics.get(topic, [])
            try:
                if 'geometry_msgs/msg/PoseStamped' in types:
                    self.create_subscription(PoseStamped, topic, lambda msg, oid=object_id: self._pose_msg_cb(oid, msg), 10)
                    self.get_logger().info(f"Subscribing to {topic} as PoseStamped -> object_id {object_id}")
                else:
                    self.create_subscription(Pose, topic, lambda msg, oid=object_id: self._pose_msg_cb(oid, msg), 10)
                    self.get_logger().info(f"Subscribing to {topic} as Pose -> object_id {object_id}")
            except Exception as e:
                self.get_logger().error(f"Failed to subscribe to {topic}: {e}")

        # Start timer
        self.create_timer(1.0 / max(0.1, self.broadcast_rate_hz), self._timer_cb)
        self.get_logger().info("foundationpose_grasp_bridge node started and ready")

    # ---------- parameter helpers ----------
    def _read_pose_param(self, name: str, default: Sequence[float]) -> List[float]:
        try:
            pv = self.get_parameter(name).get_parameter_value()
            # prefer double_array_value if present
            if hasattr(pv, 'double_array_value') and pv.double_array_value:
                return list(pv.double_array_value)
            if hasattr(pv, 'string_array_value') and pv.string_array_value:
                return [float(x) for x in pv.string_array_value]
        except Exception:
            pass
        return list(default)

    def _read_float_param(self, name: str, default: float) -> float:
        try:
            return float(self.get_parameter(name).get_parameter_value().double_value)
        except Exception:
            return float(default)

    def _read_string_list_param(self, name: str, default: Sequence[str]) -> list:
        try:
            pv = self.get_parameter(name).get_parameter_value()
            if hasattr(pv, 'string_array_value') and pv.string_array_value:
                return pv.string_array_value
            if hasattr(pv, 'string_value') and pv.string_value:
                return [pv.string_value]
        except Exception:
            pass
        return list(default)

    def _read_param_str(self, name: str, default: str) -> str:
        try:
            return self.get_parameter(name).get_parameter_value().string_value
        except Exception:
            self.get_logger().warn(f"Parameter {name} missing or wrong type; using default {default}")
            return default

    def _averaged_poses_ready(self) -> bool:
        # True if any object has an averaged pose ready
        return any(self.averaged_ready.values()) if self.averaged_ready else False
    # ---------- existing helpers and logic below remain unchanged ----------
    def _extract_object_id(self, topic: str) -> Optional[int]:
        try:
            candidate = topic.rstrip('/').split('_')[-1]
            return int(candidate)
        except Exception:
            return None

    def _init_accumulator(self, object_id: int):
        self.accumulators[object_id] = {"Name": f"Object_{object_id}", "X": 0.0, "Y": 0.0, "Z": 0.0, "dX": 0.0, "dY": 0.0, "dZ": 0.0, "dW": 0.0, "samples_collected": 0, "first_sample_time": None}
        self.averaged_ready[object_id] = False
        self.averaged_pose[object_id] = None
        self.transformed_to_base[object_id] = None

    def _pose_msg_cb(self, object_id: int, msg):
        # same averaging logic as before (unchanged)
        if self.is_robot_in_motion:
            self.get_logger().debug(f"Ignoring incoming detection for {object_id} while robot moving")
            return

        if hasattr(msg, 'pose') and hasattr(msg, 'header'):
            pose = msg.pose
        else:
            pose = msg

        slot = self.accumulators.get(object_id)
        if slot is None:
            self.get_logger().warn(f"Received pose for unknown object_id {object_id}")
            return

        try:
            if slot.get("samples_collected", 0) == 0:
                slot["first_sample_time"] = self.get_clock().now()

            slot["X"] += float(pose.position.x)
            slot["Y"] += float(pose.position.y)
            slot["Z"] += float(pose.position.z)
            slot["dX"] += float(pose.orientation.x)
            slot["dY"] += float(pose.orientation.y)
            slot["dZ"] += float(pose.orientation.z)
            slot["dW"] += float(pose.orientation.w)
            slot["samples_collected"] = slot.get("samples_collected", 0) + 1

            remaining = max(0, self.N_SAMPLES - slot["samples_collected"])
            self.get_logger().debug(f"Object {object_id} accumulated samples={slot['samples_collected']} (remaining {remaining} to reach N_SAMPLES={self.N_SAMPLES})")
        except Exception as e:
            self.get_logger().warn(f"Malformed pose message for object {object_id}: {e}")
            return

        if slot["samples_collected"] >= self.N_SAMPLES:
            try:
                s = float(slot["samples_collected"])
                avg = Pose()
                avg.position.x = slot["X"] / s
                avg.position.y = slot["Y"] / s
                avg.position.z = slot["Z"] / s
                avg.orientation.x = slot["dX"] / s
                avg.orientation.y = slot["dY"] / s
                avg.orientation.z = slot["dZ"] / s
                avg.orientation.w = slot["dW"] / s
                self.averaged_pose[object_id] = avg
                self.averaged_ready[object_id] = True
                self.get_logger().info(f"Averaged pose ready for object_id {object_id} (collected {int(s)} samples)")
            finally:
                slot.update({"X": 0.0, "Y": 0.0, "Z": 0.0, "dX": 0.0, "dY": 0.0, "dZ": 0.0, "dW": 0.0, "samples_collected": 0, "first_sample_time": None})

    def robot_state_callback(self, msg: RobotMsg):
        self.last_robot_msg_time = self.get_clock().now()
        state = getattr(msg, 'state', 2)
        if state != 2:
            if not self.is_robot_in_motion:
                self.get_logger().info(f"Robot state changed to moving (state={state}); clearing buffers")
            self.is_robot_in_motion = True
            for oid in self.accumulators.keys():
                self.accumulators[oid].update({"X": 0.0, "Y": 0.0, "Z": 0.0, "dX": 0.0, "dY": 0.0, "dZ": 0.0, "dW": 0.0, "samples_collected": 0, "first_sample_time": None})
                self.averaged_ready[oid] = False
                self.averaged_pose[oid] = None
        else:
            if self.is_robot_in_motion:
                self.get_logger().info("Robot returned to idle state; resuming detection collection")
            self.is_robot_in_motion = False
            #self.is_robot_in_motion = msg.in_motion

    def _choose_camera_frame_for_transform(self, now_time: RclpyTime) -> Optional[str]:
        candidates = [self.camera_frame] + [c for c in self.camera_frame_candidates if c != self.camera_frame]
        for c in candidates:
            try:
                if self.tf_buffer.can_transform(self.robot_base_frame, c.lstrip('/'), now_time, timeout=Duration(seconds=0.1)):
                    return c.lstrip('/')
            except Exception:
                continue
        return None

    def _timer_cb(self):
        # unchanged transform/averaging/publish logic from previous improved version
        if self.is_robot_in_motion:
            self.get_logger().debug("Skipping timer work while robot in motion")
            return

        now_time = self.get_clock().now()
        now_msg = now_time.to_msg()
        payload: Dict[str, dict] = {}

        if not self._averaged_poses_ready():
            self.get_logger().debug("No averaged poses ready; skipping transform step")
            return

        # Timeout-based averaging and processing (same as earlier implementation)
        for object_id, slot in list(self.accumulators.items()):
            samples = slot.get("samples_collected", 0)
            first_t = slot.get("first_sample_time")
            if samples > 0 and first_t is not None:
                try:
                    elapsed = (now_time - first_t).nanoseconds / 1e9
                except Exception:
                    elapsed = 0.0
                if elapsed >= float(self.sample_timeout):
                    s = float(samples)
                    avg = Pose()
                    avg.position.x = slot["X"] / s
                    avg.position.y = slot["Y"] / s
                    avg.position.z = slot["Z"] / s
                    avg.orientation.x = slot["dX"] / s
                    avg.orientation.y = slot["dY"] / s
                    avg.orientation.z = slot["dZ"] / s
                    avg.orientation.w = slot["dW"] / s
                    self.averaged_pose[object_id] = avg
                    self.averaged_ready[object_id] = True
                    self.get_logger().warn(f"Averaged pose ready for object_id {object_id} by timeout (collected {int(s)} samples)")
                    slot.update({"X": 0.0, "Y": 0.0, "Z": 0.0, "dX": 0.0, "dY": 0.0, "dZ": 0.0, "dW": 0.0, "samples_collected": 0, "first_sample_time": None})

        ready_objects = [oid for oid, ready in self.averaged_ready.items() if ready]
        if not ready_objects:
            self.get_logger().debug("No averaged poses ready; skipping transform step")
            return

        chosen_camera = self._choose_camera_frame_for_transform(now_time)
        if chosen_camera is None:
            self.get_logger().warn("No available camera frame candidate for transform; retrying later")
            return

        for object_id in ready_objects:
            avg_pose = self.averaged_pose.get(object_id)
            if avg_pose is None:
                self.get_logger().warn(f"averaged_ready True but averaged_pose None for {object_id}")
                self.averaged_ready[object_id] = False
                continue

            pstamped = PoseStamped()
            pstamped.header.frame_id = chosen_camera
            pstamped.header.stamp = now_msg
            pstamped.pose = copy.deepcopy(avg_pose)

            transformed = None
            try:
                for attempt in range(2):
                    try:
                        transformed = self.tf_buffer.transform(pstamped, self.robot_base_frame, timeout=Duration(seconds=0.5))
                        break
                    except (LookupException, ExtrapolationException, ConnectivityException, TransformException) as ex:
                        self.get_logger().warning(f"Transform attempt {attempt+1} failed for object {object_id}: {ex}")
                        if attempt == 0:
                            pstamped.header.stamp = RclpyTime(seconds=0).to_msg()
                            continue
                        raise
            except Exception as ex:
                self.get_logger().warn(f"Final TF transform failed for object {object_id}: {ex}")
                continue

            tx = transformed.pose.position.x
            ty = transformed.pose.position.y
            tz = transformed.pose.position.z
            qx = transformed.pose.orientation.x
            qy = transformed.pose.orientation.y
            qz = transformed.pose.orientation.z
            qw = transformed.pose.orientation.w

            if not all(math.isfinite(v) for v in [tx, ty, tz, qx, qy, qz, qw]):
                self.get_logger().warn(f"Non-finite transform for object {object_id}; skipping")
                continue

            try:
                roll_rad, pitch_rad, yaw_rad = euler_from_quaternion([qx, qy, qz, qw])
                roll_deg = math.degrees(roll_rad)
                pitch_deg = math.degrees(pitch_rad)
                yaw_deg = math.degrees(yaw_rad)
            except Exception:
                roll_deg = pitch_deg = yaw_deg = 0.0

            graspable = False
            roll_for_publish = roll_deg
            if roll_deg > 170 or roll_deg < -170:
                graspable = True
            elif 0 < roll_deg < 10:
                roll_for_publish = 180 - roll_deg
                graspable = True
            elif -10 < roll_deg < 0:
                roll_for_publish = 180 + roll_deg
                graspable = True

            name = self.accumulators.get(object_id, {}).get("Name", f"Object_{object_id}")
            obj_dict = {"Name": name, "X": tx, "Y": ty, "Z": tz, "dX": qx, "dY": qy, "dZ": qz, "dW": qw, "Roll": roll_for_publish, "Pitch": pitch_deg, "Yaw": yaw_deg, "Grasp": bool(graspable)}
            self.transformed_to_base[object_id] = obj_dict
            payload[f"object_{object_id}"] = obj_dict

            t = TransformStamped()
            t.header.stamp = self.get_clock().now().to_msg()
            t.header.frame_id = self.robot_base_frame
            t.child_frame_id = f"object_{object_id}"
            t.transform.translation.x = float(tx)
            t.transform.translation.y = float(ty)
            t.transform.translation.z = float(tz)
            t.transform.rotation.x = float(qx)
            t.transform.rotation.y = float(qy)
            t.transform.rotation.z = float(qz)
            t.transform.rotation.w = float(qw)
            try:
                self.tf_broadcaster.sendTransform(t)
                self.get_logger().debug(f"Sent TF {t.child_frame_id} parent={t.header.frame_id}")
            except Exception as ex:
                self.get_logger().warn(f"Failed broadcasting TF for {t.child_frame_id}: {ex}")

            # Publish grasp and pre-grasp PoseStamped in base frame for planner/MoveIt
            grasp_ps = PoseStamped()
            grasp_ps.header.frame_id = self.robot_base_frame
            grasp_ps.header.stamp = self.get_clock().now().to_msg()
            grasp_ps.pose = copy.deepcopy(transformed.pose)

            pre_grasp_ps = PoseStamped()
            pre_grasp_ps.header.frame_id = self.robot_base_frame
            pre_grasp_ps.header.stamp = self.get_clock().now().to_msg()
            pre_grasp_ps.pose = copy.deepcopy(transformed.pose)
            pre_grasp_ps.pose.position.z += self.pre_grasp_distance

            try:
                self.pre_grasp_pub.publish(pre_grasp_ps)
                self.grasp_pub.publish(grasp_ps)
                self.get_logger().debug(f"Published pre-grasp and grasp for object_{object_id} in {self.robot_base_frame}")
            except Exception as ex:
                self.get_logger().warn(f"Failed to publish grasp/pre-grasp for object_{object_id}: {ex}")

            self.averaged_ready[object_id] = False
            self.averaged_pose[object_id] = None

        if payload:
            try:
                msg = String()
                msg.data = json.dumps(payload)
                self.pub.publish(msg)
                self.get_logger().info(f"Published transformed_detected_objects JSON with {len(payload)} object(s)")
            except Exception as ex:
                self.get_logger().error(f"Failed to publish JSON: {ex}")

    # ---------- simple accessors for execution node ----------
    def get_inspection_pose(self) -> List[float]:
        return list(self.inspection_pose)

    def get_parallel_pose(self) -> List[float]:
        return list(self.parallel_pose)

    def get_drop_box_pre_pose(self) -> List[float]:
        return list(self.drop_box_pre_pose)

    def get_drop_box_pose(self) -> List[float]:
        return list(self.drop_box_pose)

    def get_safe_travel_pose(self) -> List[float]:
        return list(self.safe_travel_pose)

    def get_gripper_open(self) -> float:
        return float(self.gripper_open_meters)

    def get_gripper_close(self) -> float:
        return float(self.gripper_close_meters)


def main(args=None):
    rclpy.init(args=args)
    node = FoundationPoseGraspBridge()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        try:
            node.destroy_node()
        except Exception:
            pass
        rclpy.shutdown()
