#!/usr/bin/env python3
"""
foundationpose_grasp_bridge.py

ROS2 Humble node with timeout-based averaging and improved error handling.
"""
from __future__ import annotations
import importlib
import functools
import json
import math
import time
from typing import Dict, Optional
import rclpy
from rclpy.node import Node
from rclpy.time import Time
from rclpy.duration import Duration
from rclpy.logging import LoggingSeverity
from tf2_geometry_msgs import do_transform_pose_stamped
from std_msgs.msg import String
from geometry_msgs.msg import Pose, PoseStamped, TransformStamped
from xarm_msgs.msg import RobotMsg
from tf_transformations import euler_from_quaternion
from tf2_ros import Buffer, TransformListener, TransformException, TransformBroadcaster, LookupException, ConnectivityException, ExtrapolationException


# Robot poses and gripper constants (optional helpers)
SAFE_TRAVEL_POSE = [0.365, -0.164, 0.175, 3.142, 0.000, 0.677]
INSPECTION_POSE = [0.100155762, -0.017557951, 0.319199799, 3.048767003, -0.504771996, 0.016627996]
PARALLEL_POSE = [0.298326263, -0.043865643, 0.403236969, -3.121592654, -0.000306009, -0.709524006]
DROP_BOX_PRE_POSE = [0.002136130, -0.244775543, 0.229525467, 3.121592654, -0.113416993, -1.539234002]
DROP_BOX_POSE = [0.016955828, -0.346687164, 0.172459763, 3.121592654, -0.099458006, -1.499124992]
GRIPPER_OPEN_METERS = 0.085
GRIPPER_CLOSE_METERS = 0.046

class FoundationPoseGraspBridge(Node):
    def __init__(self):
        super().__init__("foundationpose_grasp_bridge")

        # tf2 buffer/listener/broadcaster (single initialization)
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        self.tf_broadcaster = TransformBroadcaster(self)

        # Frames and config defaults
        self.camera_frame = "camera_link"
        self.robot_base_frame = "link_base"

        # Pose accumulation per object_id
        self.accumulators: Dict[int, Dict] = {}
        self.averaged_ready: Dict[int, bool] = {}
        self.averaged_pose: Dict[int, Optional[Pose]] = {}
        self.transformed_to_base: Dict[int, Optional[Dict]] = {}

        # Robot motion guard
        self.is_robot_in_motion = False
        self.last_robot_msg_time = None

        # runtime single-target helpers (not required for multi-target flow)
        self.active_object_id = None

        # Declare parameters with defaults
        self.declare_parameter('foundationpose_topics', ['/Current_OBJ_position_1', '/Current_OBJ_position_2', '/Current_OBJ_position_3'])
        self.declare_parameter('camera_frame', '/camera_link')
        self.declare_parameter('robot_base_frame', 'link_base')
        self.declare_parameter('publish_topic', '/transformed_detected_objects')
        self.declare_parameter('robot_state_topic', '/xarm/xarm_states')
        self.declare_parameter('n_samples', 3)
        self.declare_parameter('sample_timeout', 5.0)
        self.declare_parameter('broadcast_rate_hz', 10.0)
        self.declare_parameter('use_xarm_clients', True)
        self.declare_parameter('log_level', 'INFO')

        # Read parameters robustly (handles single string or string array)
        self.foundationpose_topics = self._read_string_list_param('foundationpose_topics',
                                                                  ['/Current_OBJ_position_1','/Current_OBJ_position_2','/Current_OBJ_position_3'])
        self.camera_frame = self._read_param_str('camera_frame', 'camera_link').lstrip('/')
        self.robot_base_frame = self._read_param_str('robot_base_frame', 'link_base').lstrip('/')
        self.publish_topic = self._read_param_str('publish_topic', '/transformed_detected_objects')
        self.robot_state_topic = self._read_param_str('robot_state_topic', '/xarm/xarm_states')
        self.N_SAMPLES = int(self.get_parameter('n_samples').get_parameter_value().integer_value)
        self.sample_timeout = float(self.get_parameter('sample_timeout').get_parameter_value().double_value)
        self.broadcast_rate_hz = float(self.get_parameter('broadcast_rate_hz').get_parameter_value().double_value)
        self.use_xarm_clients = bool(self.get_parameter('use_xarm_clients').get_parameter_value().bool_value)

        # Logger level
        level = self.get_parameter('log_level').get_parameter_value().string_value.upper()
        level_map = {
            'DEBUG': LoggingSeverity.DEBUG,
            'INFO': LoggingSeverity.INFO,
            'WARN': LoggingSeverity.WARN,
            'ERROR': LoggingSeverity.ERROR,
            'FATAL': LoggingSeverity.FATAL
        }
        self.get_logger().set_level(level_map.get(level, LoggingSeverity.INFO))
        self.get_logger().info(f"Starting with topics={self.foundationpose_topics}, camera_frame={self.camera_frame}, robot_base_frame={self.robot_base_frame}, N_SAMPLES={self.N_SAMPLES}, sample_timeout={self.sample_timeout}, use_xarm_clients={self.use_xarm_clients}")

        # check TF availability once on startup
        self._check_tf_ready(self.camera_frame, self.robot_base_frame)

        # initialize accumulators for all topics
        for idx, topic in enumerate(self.foundationpose_topics, start=1):
            object_id = self._extract_object_id(topic) or idx
            self._init_accumulator(object_id)

        # publisher for JSON summary
        self.pub = self.create_publisher(String, self.publish_topic, 10)

        # robot state subscriber
        self.create_subscription(RobotMsg, self.robot_state_topic, self.robot_state_callback, 10)

        # runtime detect topic message types and subscribe accordingly
        available_topics = dict(self.get_topic_names_and_types())
        for idx, topic in enumerate(self.foundationpose_topics, start=1):
            object_id = self._extract_object_id(topic) or idx
            types = available_topics.get(topic, [])
            try:
                if 'geometry_msgs/msg/PoseStamped' in types:
                    self.create_subscription(PoseStamped, topic, functools.partial(self._pose_msg_cb, object_id), 10)
                    self.get_logger().info(f"Subscribing to {topic} as PoseStamped -> object_id {object_id}")
                elif 'geometry_msgs/msg/Pose' in types:
                    self.create_subscription(Pose, topic, functools.partial(self._pose_msg_cb, object_id), 10)
                    self.get_logger().info(f"Subscribing to {topic} as Pose -> object_id {object_id}")
                else:
                    self.create_subscription(Pose, topic, functools.partial(self._pose_msg_cb, object_id), 10)
                    self.get_logger().warn(f"Topic {topic} not found or has unknown types {types}; subscribing as Pose -> object_id {object_id}")
            except Exception as e:
                self.get_logger().error(f"Failed to subscribe to {topic}: {e}")

        # xArm clients
        self.xarm_clients_ready = False
        if self.use_xarm_clients:
            self._init_xarm_clients()

        # timer to process averaged poses and timeout-based averaging
        self.create_timer(1.0 / max(0.1, self.broadcast_rate_hz), self._timer_cb)
        self.get_logger().info("foundationpose_grasp_bridge node started and ready")

    def _check_tf_ready(self, src, dst, timeout_sec: float = 2.0) -> bool:
        start = time.time()
        while time.time() - start < timeout_sec:
            try:
                _ = self.tf_buffer.lookup_transform(dst, src, rclpy.time.Time())
                self.get_logger().info(f"TF ready: {src} -> {dst}")
                return True
            except (LookupException, ConnectivityException, ExtrapolationException):
                time.sleep(0.1)
        self.get_logger().warning(f"TF NOT ready after {timeout_sec}s: {src} -> {dst}")
        return False

    # ---------- helpers ----------
    def _read_string_list_param(self, name: str, default: list) -> list:
        try:
            pv = self.get_parameter(name).get_parameter_value()
            if hasattr(pv, 'string_array_value') and pv.string_array_value:
                return pv.string_array_value
            if hasattr(pv, 'string_value') and pv.string_value:
                return [pv.string_value]
        except Exception:
            pass
        return default

    def _read_param_str(self, name: str, default: str) -> str:
        try:
            return self.get_parameter(name).get_parameter_value().string_value
        except Exception:
            self.get_logger().warn(f"Parameter {name} missing or wrong type; using default {default}")
            return default

    def _extract_object_id(self, topic: str) -> Optional[int]:
        try:
            candidate = topic.rstrip('/').split('_')[-1]
            return int(candidate)
        except Exception:
            return None

    def _init_accumulator(self, object_id: int):
        self.accumulators[object_id] = {
            "Name": f"Object_{object_id}",
            "X": 0.0, "Y": 0.0, "Z": 0.0,
            "dX": 0.0, "dY": 0.0, "dZ": 0.0, "dW": 0.0,
            "samples_collected": 0,
            "first_sample_time": None
        }
        self.averaged_ready[object_id] = False
        self.averaged_pose[object_id] = None
        self.transformed_to_base[object_id] = None

    # Unified runtime callback for Pose and PoseStamped
    def _pose_msg_cb(self, object_id: int, msg):
        # handle both Pose and PoseStamped
        if self.is_robot_in_motion:
            self.get_logger().debug(f"Ignoring incoming detection for {object_id} while robot moving")
            return

        if hasattr(msg, 'pose') and hasattr(msg, 'header'):
            # PoseStamped
            pose = msg.pose
        else:
            # Pose only
            pose = msg

        slot = self.accumulators.get(object_id)
        if slot is None:
            self.get_logger().warn(f"Received pose for unknown object_id {object_id}")
            return

        try:
            # set first_sample_time if this is the first sample in the current accumulation window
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

        # If we've reached N_SAMPLES, compute average now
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
                # reset accumulator for next window
                slot.update({"X": 0.0, "Y": 0.0, "Z": 0.0, "dX": 0.0, "dY": 0.0, "dZ": 0.0, "dW": 0.0, "samples_collected": 0, "first_sample_time": None})

    def robot_state_callback(self, msg: RobotMsg):
        self.last_robot_msg_time = self.get_clock().now()
        state = getattr(msg, 'state', 2)
        if state != 2:
            if not self.is_robot_in_motion:
                self.get_logger().info(f"Robot state changed to moving (state={state}); clearing buffers")
            self.is_robot_in_motion = True
            for oid in self.accumulators.keys():
                self.accumulators[oid].update({
                    "X": 0.0, "Y": 0.0, "Z": 0.0,
                    "dX": 0.0, "dY": 0.0, "dZ": 0.0, "dW": 0.0,
                    "samples_collected": 0,
                    "first_sample_time": None
                })
                self.averaged_ready[oid] = False
                self.averaged_pose[oid] = None
        else:
            if self.is_robot_in_motion:
                self.get_logger().info("Robot returned to idle state; resuming detection collection")
            self.is_robot_in_motion = False

    def _timer_cb(self):
        # Skip while robot is moving
        if self.is_robot_in_motion:
            self.get_logger().debug("Skipping timer work while robot in motion")
            return

        # Use a single consistent 'now' for stamps and TF queries
        now_time = self.get_clock().now()
        now_msg = now_time.to_msg()
        payload: Dict[str, dict] = {}

        # ---------- timeout-based averaging (unchanged logic, but clearer) ----------
        for object_id, slot in list(self.accumulators.items()):
            try:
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
                        self.get_logger().warn(
                            f"Averaged pose ready for object_id {object_id} by timeout (collected {int(s)} samples, timeout={self.sample_timeout}s)"
                        )
                        slot.update({
                            "X": 0.0, "Y": 0.0, "Z": 0.0,
                            "dX": 0.0, "dY": 0.0, "dZ": 0.0, "dW": 0.0,
                            "samples_collected": 0, "first_sample_time": None
                        })
            except Exception as e:
                self.get_logger().warn(f"Error during timeout averaging for object {object_id}: {e}")
                continue

        # ---------- process averaged poses ----------
        ready_objects = [oid for oid, ready in self.averaged_ready.items() if ready]
        if not ready_objects:
            self.get_logger().debug("No averaged poses ready; skipping transform step")
            return

        for object_id in ready_objects:
            avg_pose = self.averaged_pose.get(object_id)
            if avg_pose is None:
                self.get_logger().warn(f"averaged_ready True but averaged_pose None for {object_id}")
                self.averaged_ready[object_id] = False
                continue

            # Build a stamped pose in camera frame using the consistent now_msg
            pstamped = PoseStamped()
            pstamped.header.frame_id = self.camera_frame.lstrip('/')
            pstamped.header.stamp = now_msg
            pstamped.pose = avg_pose

            # Use the same now_time when asking TF (avoid Time() mismatches)
            try:
                can_tf = self.tf_buffer.can_transform(
                    self.robot_base_frame, pstamped.header.frame_id, now_time, timeout=Duration(seconds=0.5)
                )
            except Exception as e:
                self.get_logger().warn(f"can_transform check failed for {object_id}: {e}")
                can_tf = False

            if not can_tf:
                self.get_logger().warn(
                    f"TF not available: {pstamped.header.frame_id} → {self.robot_base_frame} for object {object_id}; will retry later"
                )
                continue

            try:
                transformed = self.tf_buffer.transform(pstamped, self.robot_base_frame, timeout=Duration(seconds=0.5))
            except TransformException as ex:
                self.get_logger().warn(f"TF transform failed for object {object_id}: {ex}")
                continue
            except Exception as ex:
                self.get_logger().warn(f"Unexpected TF transform error for object {object_id}: {ex}")
                continue

            tx = transformed.pose.position.x
            ty = transformed.pose.position.y
            tz = transformed.pose.position.z
            qx = transformed.pose.orientation.x
            qy = transformed.pose.orientation.y
            qz = transformed.pose.orientation.z
            qw = transformed.pose.orientation.w

            # validate numeric results
            if not all(math.isfinite(v) for v in [tx, ty, tz, qx, qy, qz, qw]):
                self.get_logger().warn(f"Non-finite transform for object {object_id}; skipping")
                # leave averaged_ready True so it can be retried later
                continue

            # Euler in degrees
            try:
                roll_rad, pitch_rad, yaw_rad = euler_from_quaternion([qx, qy, qz, qw])
                roll_deg = math.degrees(roll_rad)
                pitch_deg = math.degrees(pitch_rad)
                yaw_deg = math.degrees(yaw_rad)
            except Exception:
                roll_deg = 0.0
                pitch_deg = 0.0
                yaw_deg = 0.0

            # simple roll heuristic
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
            obj_dict = {
                "Name": name, "X": tx, "Y": ty, "Z": tz,
                "dX": qx, "dY": qy, "dZ": qz, "dW": qw,
                "Roll": roll_for_publish, "Pitch": pitch_deg, "Yaw": yaw_deg,
                "Grasp": bool(graspable)
            }
            self.transformed_to_base[object_id] = obj_dict

            # add to payload (build payload before attempting publish)
            try:
                payload[f"object_{object_id}"] = obj_dict
            except Exception as e:
                self.get_logger().error(f"Failed building payload for {object_id}: {e}")
                # do not reset averaged flags so we can retry later
                continue

            # publish TF for visualization (use same now_msg for stamp)
            t = TransformStamped()
            t.header.stamp = now_msg
            t.header.frame_id = self.robot_base_frame.lstrip('/')
            t.child_frame_id = f"object_{object_id}"
            t.transform.translation.x = float(tx)
            t.transform.translation.y = float(ty)
            t.transform.translation.z = float(tz)
            t.transform.rotation.x = float(qx)
            t.transform.rotation.y = float(qy)
            t.transform.rotation.z = float(qz)
            t.transform.rotation.w = float(qw)

            try:
                self.get_logger().debug(f"Sending TF {t.child_frame_id} parent={t.header.frame_id} stamp={t.header.stamp.sec}.{t.header.stamp.nanosec}")
                self.tf_broadcaster.sendTransform(t)
                self.get_logger().debug(f"Sent TF {t.child_frame_id}")
            except Exception as ex:
                self.get_logger().warn(f"Failed broadcasting TF for {t.child_frame_id}: {ex}")

            # reset ready flag after successful processing
            self.averaged_ready[object_id] = False
            self.averaged_pose[object_id] = None

        # publish summary once per timer run
        if payload:
            try:
                msg = String()
                msg.data = json.dumps(payload)
                self.pub.publish(msg)
                self.get_logger().info(f"Published transformed_detected_objects JSON with {len(payload)} object(s)")
            except Exception as ex:
                self.get_logger().error(f"Failed to publish JSON: {ex}")

    # ---------- robust xArm client init (same approach as before) ----------
    def _init_xarm_clients(self):
        try:
            xarm_srv = importlib.import_module('xarm_msgs.srv')
        except Exception as e:
            self.get_logger().warn(f"xarm_msgs.srv import failed: {e}; disabling xArm clients")
            self.use_xarm_clients = False
            self.xarm_clients_ready = False
            return

        available = sorted([n for n in dir(xarm_srv) if not n.startswith('_')])
        self.get_logger().debug(f"xarm_msgs.srv members: {available}")

        srv_map = {
            'SetInt16': 'SetInt16',
            'SetInt16ById': 'SetInt16ById',
            'MoveCartesian': 'MoveCartesian',
            'MoveJoint': 'MoveJoint',
            'GripperMove': 'GripperMove',
            'GripperConfig': 'GripperConfig'
        }

        srv_types = {}
        missing = []
        for key, sym in srv_map.items():
            if hasattr(xarm_srv, sym):
                srv_types[key] = getattr(xarm_srv, sym)
            else:
                missing.append(sym)

        self.get_logger().info(f"xarm_msgs.srv available: {[k for k in srv_types.keys()]}; missing: {missing}")

        try:
            if 'SetInt16ById' in srv_types:
                self.cli_motion_enable = self.create_client(srv_types['SetInt16ById'], '/xarm/motion_enable')
            if 'SetInt16' in srv_types:
                self.cli_set_mode = self.create_client(srv_types['SetInt16'], '/xarm/set_mode')
                self.cli_set_state = self.create_client(srv_types['SetInt16'], '/xarm/set_state')
            if 'MoveCartesian' in srv_types:
                self.cli_set_position = self.create_client(srv_types['MoveCartesian'], '/xarm/set_position')
            if 'MoveJoint' in srv_types:
                self.cli_set_servo_angle = self.create_client(srv_types['MoveJoint'], '/xarm/set_servo_angle')
            if 'GripperMove' in srv_types:
                self.cli_gripper_move = self.create_client(srv_types['GripperMove'], '/xarm/gripper_move')
            if 'GripperConfig' in srv_types:
                self.cli_gripper_config = self.create_client(srv_types['GripperConfig'], '/xarm/gripper_config')
                # Defensive check: only keep it if the service is really there
                if not self.cli_gripper_config.wait_for_service(timeout_sec=2.0):
                    self.get_logger().warn(
                        "GripperConfig service not available in this driver build. "
                        "Proceeding with GripperMove only."
                    )
                    self.cli_gripper_config = None

            core_present = any(hasattr(self, name) for name in ['cli_set_mode', 'cli_set_state', 'cli_set_position', 'cli_set_servo_angle'])
            if core_present:
                self.xarm_clients_ready = True
                self.get_logger().info("Initialized xArm service clients (partial OK)")
            else:
                self.xarm_clients_ready = False
                self.use_xarm_clients = False
                self.get_logger().warn("No core xArm service clients available; xArm client functionality disabled")
        except Exception as e:
            self.get_logger().error(f"Exception while creating xArm clients: {e}")
            self.use_xarm_clients = False
            self.xarm_clients_ready = False

    # Example guarded call wrapper (set_position)
    def call_set_position(self, pose_list, speed: int = 50, acc: int = 500, mvtime: int = 0, timeout: float = 5.0):
        if not getattr(self, 'cli_set_position', None):
            self.get_logger().error("set_position client not available; skipping call")
            return None
        req = self.cli_set_position.srv_type.Request()
        for field, value in [('pose', pose_list), ('speed', int(speed)), ('acc', int(acc)), ('mvtime', int(mvtime))]:
            if hasattr(req, field):
                try:
                    setattr(req, field, value)
                except Exception:
                    self.get_logger().debug(f"Could not set field '{field}' on set_position request")
        fut = self.cli_set_position.call_async(req)
        rclpy.spin_until_future_complete(self, fut, timeout)
        if fut.done():
            self.get_logger().debug(f"set_position response: {fut.result()}")
            return fut.result()
        self.get_logger().warn("set_position call timed out")
        return None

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
