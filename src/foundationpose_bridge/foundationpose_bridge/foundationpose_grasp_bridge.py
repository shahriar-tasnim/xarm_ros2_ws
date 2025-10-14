#!/usr/bin/env python3

import math
import rclpy
import numpy as np
from rclpy.node import Node
import tf2_ros
import time
import geometry_msgs.msg
from rclpy.time import Time
from tf2_ros import TransformException
from tf2_geometry_msgs import do_transform_pose
from geometry_msgs.msg import PoseStamped , PoseArray , Pose
from xarm_msgs.srv import SetInt16, SetInt16ById, MoveCartesian
from rclpy.action import ActionClient 
from rclpy.duration import Duration
from control_msgs.action import GripperCommand
from xarm_msgs.msg import RobotMsg
from scipy.spatial.transform import Rotation as R
from threading import Lock, Thread
from rclpy.executors import MultiThreadedExecutor 

from tf_transformations import quaternion_multiply, quaternion_from_euler

# Constants for robot positions (in meters and radians)
SAFE_TRAVEL_POSE = [0.365, -0.164, 0.175, 3.142, 0.000, 0.677]
INSPECTION_POSE = [ 0.100155762, -0.017557951, 0.319199799, 3.048767003, -0.504771996, 0.016627996 ]
PARALLEL_POSE   = [ 0.298326263, -0.043865643, 0.403236969, -3.121592654, -0.000306009, -0.709524006 ]
DROP_BOX_PRE_POSE = [ 0.002136130, -0.244775543, 0.229525467, 3.121592654, -0.113416993, -1.539234002 ]
DROP_BOX_POSE = [ 0.016955828, -0.346687164, 0.172459763, 3.121592654, -0.099458006, -1.499124992 ]

# Gripper positions IN METERS
GRIPPER_OPEN_METERS = 0.085
GRIPPER_CLOSE_METERS = 0.046


# Object-specific grasp configurations
OBJ_CONFIGS = {
    "DEFAULT": {
        "x_offset": 0.0,
        "y_offset": 0.0,
        "z_pre_grasp": 0.1,
        "z_grasp": 0.02,
        "gripper_width": GRIPPER_CLOSE_METERS
    }
}

class FoundationPoseGraspBridge(Node):
    def _extract_pose(self, maybe_pose) -> "geometry_msgs.msg.Pose | None":
        """Safely return a geometry_msgs.msg.Pose from a variety of inputs.

        Accepts: Pose, PoseStamped, objects with a .pose attribute (which may itself be
        a Pose or PoseStamped). Logs clear errors and returns None on unexpected types.
        """
        from geometry_msgs.msg import Pose, PoseStamped

        if maybe_pose is None:
            self.get_logger().warning("_extract_pose: got None")
            return None

        # Direct Pose
        if isinstance(maybe_pose, Pose):
            return maybe_pose

        # PoseStamped -> return inner Pose (if valid)
        if isinstance(maybe_pose, PoseStamped):
            inner = getattr(maybe_pose, "pose", None)
            if isinstance(inner, Pose):
                return inner
            # Defensive: handle nested/malformed cases
            if isinstance(inner, PoseStamped):
                return inner.pose
            self.get_logger().error(
                f"_extract_pose: PoseStamped.pose is not a Pose (got {type(inner)})"
            )
            return None

        # Duck-typed: object has .pose (try to extract recursively)
        if hasattr(maybe_pose, "pose"):
            inner = getattr(maybe_pose, "pose")
            # If inner is Pose, done
            if isinstance(inner, Pose):
                return inner
            # If inner is PoseStamped or has a .pose, recurse once more
            if isinstance(inner, PoseStamped) or hasattr(inner, "pose"):
                return self._extract_pose(inner)
            self.get_logger().error(
                f"_extract_pose: .pose attribute exists but is not a Pose or PoseStamped (got {type(inner)})"
            )
            return None

        # Final fallback: unexpected type
        self.get_logger().error(f"_extract_pose: unexpected type {type(maybe_pose)}")
        return None
        
    def __init__(self):
        super().__init__('foundationpose_grasp_bridge')
        self.get_logger().info("🚀 Initializing FoundationPose Grasp Bridge...")




        # Declare and get parameters
        self.declare_parameter('foundationpose_topics', ['/Current_OBJ_position_1', '/Current_OBJ_position_2', '/Current_OBJ_position_3'])
        self.declare_parameter('n_samples', 20)
        self.declare_parameter('robot_base_frame', 'link_base')
        self.foundationpose_topics = self.get_parameter('foundationpose_topics').get_parameter_value().string_array_value
        self.n_samples = self.get_parameter('n_samples').get_parameter_value().integer_value
        self.robot_base_frame = self.get_parameter('robot_base_frame').get_parameter_value().string_value

        # TF and state variables setup
        self.tf_buffer = tf2_ros.Buffer()
        self.tf_listener = tf2_ros.TransformListener(self.tf_buffer, self)
        self.object_samples = {}
        self.robot_is_moving = False
        self.state_lock = Lock()
        self.target_grasp_pose = None

        # Create clients and actions (no blocking waits here)
        self.get_logger().info("Connecting to xArm services and actions...")
        self.motion_enable_client = self.create_client(SetInt16ById, "/xarm/motion_enable")
        self.set_mode_client = self.create_client(SetInt16, "/xarm/set_mode")
        self.set_state_client = self.create_client(SetInt16, "/xarm/set_state")
        self.move_line_client = self.create_client(MoveCartesian, "/xarm/set_position")
        self.gripper_action_client = ActionClient(self, GripperCommand, '/xarm_gripper/gripper_action')

        # Log that clients were created so you can see progress in logs
        self.get_logger().debug("Created xArm clients and action client (not waiting for servers)")

        # Create subscriptions (use helper to bind object_id to avoid late-binding lambda bug)
        self.create_subscription(RobotMsg, '/xarm/robot_states', self.robot_state_callback, 10)

        def _make_pose_cb(obj_id):
            return lambda msg, obj_id=obj_id: self.pose_callback(msg, obj_id)

        for i, topic in enumerate(self.foundationpose_topics):
            object_id = i + 1
            self.create_subscription(PoseStamped, topic, _make_pose_cb(object_id), 10)
            self.get_logger().info(f"Subscribed to '{topic}' for Object ID {object_id}")

        self.pa_pub = self.create_publisher(PoseArray, '/aggregated_poses', 10)

        # Single subscriptions for Current_OBJ_position_N (use same helper)
        self.current_poses = {}
        self.subs = []
        for obj_id in [1, 2, 3]:  # adjust IDs as needed
            topic = f'/Current_OBJ_position_{obj_id}'
            cb = _make_pose_cb(obj_id)
            self.subs.append(self.create_subscription(PoseStamped, topic, cb, 10))
            self.get_logger().debug(f"Subscribed to {topic} for id {obj_id}")

        self.get_logger().info("Initialization complete, creating timers and spinning")
        # Timer to republish PoseArray at 10 Hz
        self.create_timer(0.1, self.publish_array)

        # Small non-blocking probe to surface client/action availability (optional)
        self._clients_ready = {
            'motion_enable': False,
            'set_mode': False,
            'set_state': False,
            'move_line': False,
            'gripper_action': False,
        }
        self._client_probe_timer = self.create_timer(1.0, self._probe_clients)

    def _probe_clients(self):
        try:
            if not self._clients_ready['motion_enable']:
                self._clients_ready['motion_enable'] = self.motion_enable_client.wait_for_service(timeout_sec=0.5)
            if not self._clients_ready['set_mode']:
                self._clients_ready['set_mode'] = self.set_mode_client.wait_for_service(timeout_sec=0.5)
            if not self._clients_ready['set_state']:
                self._clients_ready['set_state'] = self.set_state_client.wait_for_service(timeout_sec=0.5)
            if not self._clients_ready['move_line']:
                self._clients_ready['move_line'] = self.move_line_client.wait_for_service(timeout_sec=0.5)
            if not self._clients_ready['gripper_action']:
                self._clients_ready['gripper_action'] = self.gripper_action_client.wait_for_server(timeout_sec=0.5)
        except Exception as e:
            self.get_logger().debug(f"Client probe error: {e}")

        if all(self._clients_ready.values()):
            self.get_logger().info("All xArm clients/actions ready")
            self._client_probe_timer.cancel()
            self._on_clients_ready()

    def _on_clients_ready(self):
        """One-time, non-blocking setup after xArm clients/actions become available."""
        self.get_logger().info("Performing one-time setup after clients are ready")
        # Optional: perform any small actions that must run when services/actions are available.
        # Keep this short and non-blocking. Example safe checks:
        try:
            # Example: query state or log service presence; do not block here
            self.get_logger().debug(f"Clients ready state: {self._clients_ready}")
        except Exception as e:
            self.get_logger().error(f"_on_clients_ready error: {e}")



    def _stop_and_capture(self, samples: int = None, settle_secs: float = 0.2, inter_frame_s: float = 0.02):
        if samples is None:
            samples = getattr(self, 'n_samples', 5)
        # Best-effort stop without raising
        try:
            self.controller.stop_motion()
        except Exception:
            try:
                self.controller.set_joint_velocity([0.0] * getattr(self.controller, 'n_joints', 6))
            except Exception:
                self.get_logger().warn("_stop_and_capture: controller stop attempt failed")
        # Non-blocking short sleep is acceptable but keep small
        time.sleep(settle_secs)
        frames = []
        for _ in range(samples):
            try:
                frames.append(self.detection_buffer.get_latest())
            except Exception:
                frames.append(None)
            time.sleep(inter_frame_s)
        return frames



    def _lookup_latest_transform(self, target_frame: str, source_frame: str, timeout_s: float = 0.5):
        now_zero = Time()
        timeout = Duration(seconds=timeout_s)
        try:
            if not self.tf_buffer.can_transform(target_frame, source_frame, now_zero, timeout=timeout):
                raise RuntimeError(f"cannot transform {source_frame} -> {target_frame} within {timeout_s}s")
            return self.tf_buffer.lookup_transform(target_frame, source_frame, now_zero, timeout=timeout)
        except Exception as e:
            self.get_logger().error(f"_lookup_latest_transform failed: {e}")
            raise

    def pose_cb(self, msg: PoseStamped, object_id: int):
        # thread-safe store of latest pose for object_id
        try:
            with getattr(self, 'state_lock'):
                self.current_poses[object_id] = msg
        except Exception:
            # fallback when lock not set (avoid crashing)
            self.current_poses[object_id] = msg


    def publish_array(self):
        if not self.current_poses:
            return  # nothing to publish yet

        pa = PoseArray()
        # stamp and frame must match your poses
        first = next(iter(self.current_poses.values()))
        pa.header.frame_id = first.header.frame_id
        pa.header.stamp = first.header.stamp

        # fill the array with the latest poses
        pa.poses = [ps.pose for ps in self.current_poses.values()]
        self.pa_pub.publish(pa)

    def robot_state_callback(self, msg: RobotMsg):
        with self.state_lock:
            if msg.err != 0:
                self.get_logger().warn(f"Robot is in error state! Code: {msg.err}")


    def pose_callback(self, msg: PoseStamped, object_id: int):
        samples = []
        try:
            # Defensive type check (optional)
            if not isinstance(msg, PoseStamped):
                self.get_logger().error(
                    f"pose_callback got unexpected type {type(msg)} for object {object_id}"
                )
                return

            # Store latest pose
            self.current_poses[object_id] = msg

            # Stamp to now (but preserve original if needed)
            stamped_msg = PoseStamped()
            stamped_msg.header = msg.header
            stamped_msg.pose = msg.pose
            stamped_msg.header.stamp = self.get_clock().now().to_msg()

            with self.state_lock:
                # Early return if robot busy or target already locked
                if getattr(self, "robot_is_moving", False) or getattr(self, "target_grasp_pose", None) is not None:
                    return

                # Ensure sample storage exists
                if object_id not in self.object_samples:
                    self.object_samples[object_id] = []

                # Append the new sample
                self.object_samples[object_id].append(stamped_msg)

                # Trigger processing when enough samples are collected
                if len(self.object_samples[object_id]) >= getattr(self, "n_samples", 5):
                    samples = list(self.object_samples[object_id])
                    self.object_samples[object_id].clear()

            # Process outside the lock to avoid blocking other callbacks
            if len(samples) > 0:
                self.get_logger().info(
                    f"Collected {len(samples)} samples for Object ID {object_id}. Processing..."
                )
                self.process_and_transform_pose(object_id, samples)

        except Exception as e:
            import traceback
            self.get_logger().error(
                f"pose_callback error for id {object_id}: {e}\n{traceback.format_exc()}"
            )

            #self.get_logger().error(f"pose_callback error for id {object_id}: {e}", exc_info=True)




    def process_and_transform_pose(self, object_id: int, samples: list[PoseStamped]):
        try:
            # average_poses returns a PoseStamped or None
            avg_pose = self.average_poses(samples)
            if avg_pose is None:
                self.get_logger().debug(f"average_poses returned None for object {object_id}")
                return

            if not getattr(avg_pose, "header", None) or not avg_pose.header.frame_id:
                self.get_logger().warning(
                    f"avg_pose missing header/frame for object {object_id}; skipping"
                )
                return

            # Debug after avg_pose exists
            self.get_logger().debug(
                f"Before transform: avg_pose={type(avg_pose)}, pose={avg_pose.pose}"
            )

            # TF lookup: use can_transform with bounded timeout before lookup_transform
            from rclpy.time import Time
            from rclpy.duration import Duration
            from tf2_ros import TransformException
            from tf2_geometry_msgs import do_transform_pose
            from geometry_msgs.msg import PoseStamped

            now = Time()
            timeout = Duration(seconds=0.5)
            try:
                if not self.tf_buffer.can_transform(self.robot_base_frame, avg_pose.header.frame_id, now, timeout=timeout):
                    self.get_logger().warning(
                        f"TF not available: {avg_pose.header.frame_id} -> {self.robot_base_frame}; skipping object {object_id}"
                    )
                    return

                transform = self.tf_buffer.lookup_transform(self.robot_base_frame, avg_pose.header.frame_id, now, timeout=timeout)
            except TransformException as ex:
                self.get_logger().warning(f"TF lookup failed for object {object_id}: {ex}")
                return
            except Exception as e:
                self.get_logger().error(f"Unexpected TF error for object {object_id}: {e}")
                return

            # Build a PoseStamped to pass into do_transform_pose (ensure correct types)
            try:
                stamped = PoseStamped()
                stamped.header = avg_pose.header
                stamped.pose = avg_pose.pose
                pose_in_base_frame_stamped = do_transform_pose(stamped, transform)                  #pose_stamped_in_base = do_transform_pose(stamped, transform)
                pose_in_base_frame = pose_in_base_frame_stamped.pose

            except Exception as e:
                self.get_logger().error(f"do_transform_pose failed for object {object_id}: {e}")
                return

            # Extract Pose (Pose object) from the resulting PoseStamped
            pose_in_base_frame = self._extract_pose(pose_in_base_frame_stamped)
            if pose_in_base_frame is None:
                self.get_logger().error(f"Failed to extract pose after transform for object {object_id}")
                return

            # Normalize quaternion to avoid downstream IK failures
            try:
                qx = float(pose_in_base_frame.orientation.x)
                qy = float(pose_in_base_frame.orientation.y)
                qz = float(pose_in_base_frame.orientation.z)
                qw = float(pose_in_base_frame.orientation.w)
                norm = math.sqrt(qx * qx + qy * qy + qz * qz + qw * qw)
                if norm < 1e-9:
                    self.get_logger().warning(f"Transformed quaternion has near-zero norm for object {object_id}; skipping")
                    return
                pose_in_base_frame.orientation.x = qx / norm
                pose_in_base_frame.orientation.y = qy / norm
                pose_in_base_frame.orientation.z = qz / norm
                pose_in_base_frame.orientation.w = qw / norm
            except Exception as e:
                self.get_logger().error(f"Quaternion normalization failed for object {object_id}: {e}")
                return

            # Final graspability check expects a Pose object
            try:
                if self.is_graspable(pose_in_base_frame):
                    self.get_logger().info(f"✅ Object ID {object_id} is graspable. Locking as target.")
                    base_frame_pose_stamped = PoseStamped()
                    base_frame_pose_stamped.header.frame_id = self.robot_base_frame
                    base_frame_pose_stamped.header.stamp = self.get_clock().now().to_msg()
                    base_frame_pose_stamped.pose = pose_in_base_frame
                    with self.state_lock:
                        self.target_grasp_pose = base_frame_pose_stamped
                    return
                else:
                    self.get_logger().warning(f"❌ Object ID {object_id} is NOT graspable (is_graspable returned False).")
                    return
            except Exception as e:
                self.get_logger().error(f"is_graspable check failed for object {object_id}: {e}")
                return

        except Exception as e:
            self.get_logger().error(f"Error processing pose for object {object_id}: {e}")
            return




    def average_poses(self, samples: list[PoseStamped]) -> PoseStamped | None:
        """Average a list of PoseStamped samples into one PoseStamped or return None if invalid."""
        import numpy as np
        from scipy.spatial.transform import Rotation as R
        from geometry_msgs.msg import PoseStamped, Pose

        if not samples:
            return None

        # Keep only PoseStamped-like samples with a non-empty frame_id
        filtered = [s for s in samples if isinstance(s, PoseStamped) and getattr(s.header, "frame_id", "")]
        if not filtered:
            return None

        # Positions average
        pos_arr = np.array([[s.pose.position.x, s.pose.position.y, s.pose.position.z] for s in filtered], dtype=float)
        avg_pos = pos_arr.mean(axis=0)

        # Helper to safely normalize a quaternion list-like [x,y,z,w]
        def _safe_normalize_quat(q):
            arr = np.array(q, dtype=float)
            norm = np.linalg.norm(arr)
            if norm < 1e-9:
                raise ValueError("degenerate quaternion")
            return (arr / norm).tolist()

        # Build list of normalized quaternions, skipping invalid entries
        quats = []
        for s in filtered:
            q = [s.pose.orientation.x, s.pose.orientation.y, s.pose.orientation.z, s.pose.orientation.w]
            try:
                quats.append(_safe_normalize_quat(q))
            except Exception:
                self.get_logger().warning("Skipping invalid quaternion in average_poses")

        # Compute average quaternion robustly when possible
        if quats:
            try:
                rot = R.from_quat(np.array(quats))
                avg_quat = rot.mean().as_quat().tolist()  # [x, y, z, w]
            except Exception as e:
                self.get_logger().warning(f"Quaternion averaging failed: {e}; falling back to first valid quat")
                avg_quat = quats[0]
        else:
            self.get_logger().warning("No valid quaternions; using identity quaternion")
            avg_quat = [0.0, 0.0, 0.0, 1.0]

        # Build PoseStamped result using header from first filtered sample
        avg_pose = PoseStamped()
        avg_pose.header = filtered[0].header
        avg_pose.header.stamp = self.get_clock().now().to_msg()
        p = Pose()
        p.position.x = float(avg_pos[0])
        p.position.y = float(avg_pos[1])
        p.position.z = float(avg_pos[2])
        p.orientation.x = float(avg_quat[0])
        p.orientation.y = float(avg_quat[1])
        p.orientation.z = float(avg_quat[2])
        p.orientation.w = float(avg_quat[3])
        avg_pose.pose = p

        self.get_logger().debug(
            f"average_poses: frames in samples: {', '.join({s.header.frame_id for s in filtered})}"
        )
        self.get_logger().debug(
            f"average_poses: valid sample count={len(filtered)}; avg_pos={avg_pos.tolist()}; avg_quat={avg_quat}"
        )

        return avg_pose



    def is_graspable(self, pose: 'geometry_msgs.msg.Pose') -> bool:
        """Evaluate whether the pose (Pose) is graspable. Expects a Pose, not PoseStamped."""
        q = pose.orientation
        q_list = [q.x, q.y, q.z, q.w]
        try:
            _, pitch, roll = R.from_quat(q_list).as_euler('zyx', degrees=True)
        except Exception:
            self.get_logger().error("Invalid quaternion in is_graspable")
            return False
        return abs(roll) < 45



    def call_service(self, client, request, service_name, timeout=20.0):
        """Call a ROS2 service client safely. Returns response or None on failure."""
        # Wait for service (use caller timeout but reserve some time for RPC)
        wait_ok = client.wait_for_service(timeout_sec=min(5.0, timeout))
        if not wait_ok:
            self.get_logger().error(f"Service '{service_name}' not available. Aborting call.")
            return None

        future = client.call_async(request)
        start = time.time()
        try:
            while not future.done():
                if time.time() - start > timeout:
                    self.get_logger().error(f"Service {service_name} timed out")
                    return None
                time.sleep(0.05)
            result = future.result()
        except Exception as e:
            self.get_logger().error(f"Service {service_name} call exception: {e}")
            return None

            #     except KeyboardInterrupt:
            # try:
            #     future.cancel()
            # except Exception:
            #     pass
            # self.get_logger().error("Service call interrupted by user.")
            # return None

        # future completed: handle result safely
        try:
            result = future.result()
        except Exception as e:
            self.get_logger().error(f"Service '{service_name}' raised: {e}")
            return None

        # Prefer explicit known fields
        if hasattr(result, 'success'):
            if not result.success:
                msg = getattr(result, 'message', '<no message>')
                self.get_logger().error(f"Service '{service_name}' failed: {msg}")
                return None
        elif hasattr(result, 'ret'):
            if result.ret != 0:
                msg = getattr(result, 'message', '<no message>')
                self.get_logger().error(f"Service '{service_name}' failed with code {result.ret}: {msg}")
                return None
        # else: unknown schema — log attrs and continue
        else:
            self.get_logger().debug(f"Service '{service_name}' returned unknown schema: {dir(result)}")
            return result



    def move_robot_line(self, pose_in_meters, speed=80.0, acc=500.0):
        pose_in_mm = [p * 1000.0 if i < 3 else p for i, p in enumerate(pose_in_meters)]
        req = MoveCartesian.Request()
        req.pose = pose_in_mm
        req.speed = float(speed)
        req.acc = float(acc)
        return self.call_service(self.move_line_client, req, 'set_position', timeout=30.0)

    def move_gripper(self, width_meters, wait_for_result=True):
        # validate and clamp width_meters
        try:
            width_val = float(width_meters)
        except Exception:
            self.get_logger().error(f"Invalid width_meters value: {width_meters!r}")
            return False

        GRIPPER_MIN = 0.0
        GRIPPER_MAX = 0.085
        clamped = max(GRIPPER_MIN, min(GRIPPER_MAX, width_val))
        if clamped != width_val:
            self.get_logger().warning(f"width_meters {width_val:.3f} clamped to {clamped:.3f}")

        self.get_logger().info(f"Sending gripper goal: set width to {clamped * 1000:.1f} mm...")
        if not self.gripper_action_client.wait_for_server(timeout_sec=5.0):
            self.get_logger().error("Gripper action server not available.")
            return False

        goal_msg = GripperCommand.Goal()
        goal_msg.command.position = clamped
        goal_msg.command.max_effort = 100.0

        send_goal_future = self.gripper_action_client.send_goal_async(goal_msg)
        while not send_goal_future.done():
            time.sleep(0.1)
        goal_handle = send_goal_future.result()
        if not goal_handle.accepted:
            self.get_logger().error("Gripper goal rejected.")
            return False

        if wait_for_result:
            self.get_logger().info("Gripper goal accepted, waiting for result...")
            result_future = goal_handle.get_result_async()
            while not result_future.done():
                time.sleep(0.1)
            self.get_logger().info("Gripper action finished.")
        else:
            self.get_logger().info("Gripper goal sent.")
        return True


    def execute_grasp_sequence(self):
        with self.state_lock:
            if self.target_grasp_pose is None:
                return
            self.robot_is_moving = True
            pose_to_grasp = self.target_grasp_pose
            self.target_grasp_pose = None

        self.get_logger().info("=== STARTING GRASP SEQUENCE ===")
        config = OBJ_CONFIGS.get("DEFAULT")
        p = pose_to_grasp.pose.position
        q = pose_to_grasp.pose.orientation
        rpy_rad = R.from_quat([q.x, q.y, q.z, q.w]).as_euler('zyx')
        base_orientation = [math.pi, 0.0, rpy_rad[0]]

        pre_grasp_pose = [p.x + config['x_offset'], p.y + config['y_offset'], p.z + config['z_pre_grasp']] + base_orientation
        grasp_pose = [p.x + config['x_offset'], p.y + config['y_offset'], p.z + config['z_grasp']] + base_orientation

        sequence = [
            ("Opening gripper before approach", lambda: self.move_gripper(GRIPPER_OPEN_METERS)),
            ("Moving to pre-grasp pose", lambda: self.move_robot_line(pre_grasp_pose)),
            ("Moving to grasp pose", lambda: self.move_robot_line(grasp_pose, speed=0.1)),
            ("Closing gripper", lambda: self.move_gripper(config['gripper_width'])),
            ("Retreating to pre-grasp pose", lambda: self.move_robot_line(pre_grasp_pose)),
            ("Moving to drop-off pre-pose", lambda: self.move_robot_line(DROP_BOX_PRE_POSE)),
            ("Moving to drop-off pose", lambda: self.move_robot_line(DROP_BOX_POSE)),
            ("Opening gripper to release", lambda: self.move_gripper(GRIPPER_OPEN_METERS)),
            ("Retreating from drop box", lambda: self.move_robot_line(DROP_BOX_PRE_POSE)),
            ("Returning to inspection pose", lambda: self.move_robot_line(INSPECTION_POSE))
        ]

        success = True
        for name, action in sequence:
            self.get_logger().info(f"Executing: {name}...")
            if not action():
                self.get_logger().error(f"Failed step: {name}. Aborting grasp sequence.")
                success = False
                break

        if success:
            self.get_logger().info("✅ Grasp sequence complete.")
        else:
            self.get_logger().error("❌ Grasp sequence failed. Returning to a safe pose.")
            self.move_robot_line(SAFE_TRAVEL_POSE)

        with self.state_lock:
            self.robot_is_moving = False
            self.get_logger().info("Robot is ready. Listening for new objects...")

    def run_setup_and_main_loop(self):
        self.get_logger().info("Waiting for essential services and action servers...")
        servers_to_wait = {
            "Motion Enable Service": self.motion_enable_client,
            "Set Mode Service": self.set_mode_client,
            "Set State Service": self.set_state_client,
            "Move Cartesian Service": self.move_line_client,
        }
        for name, client in servers_to_wait.items():
            if not client.wait_for_service(timeout_sec=15.0):
                self.get_logger().error(f"'{name}' not available. Shutting down.")
                rclpy.shutdown()
                return

        if not self.gripper_action_client.wait_for_server(timeout_sec=15.0):
            self.get_logger().error("Gripper Action Server not available. Shutting down.")
            rclpy.shutdown()
            return

        self.get_logger().info("All services and actions are ready. ✅")

        self.get_logger().info("Setting up robot state...")
        if not self.call_service(self.motion_enable_client, SetInt16ById.Request(id=8, data=1), 'motion_enable'):
            self.get_logger().error("Failed to enable motion. Aborting.")
            return
        if not self.call_service(self.set_mode_client, SetInt16.Request(data=0), 'set_mode'):
            self.get_logger().error("Failed to set mode. Aborting.")
            return
        if not self.call_service(self.set_state_client, SetInt16.Request(data=0), 'set_state'):
            self.get_logger().error("Failed to set state. Aborting.")
            return

        self.get_logger().info("Opening gripper and moving to start pose...")
        self.move_gripper(GRIPPER_OPEN_METERS)

        if not self.move_robot_line(SAFE_TRAVEL_POSE):
            self.get_logger().error("Failed to move to SAFE_TRAVEL_POSE. Aborting setup.")
            return

        if not self.move_robot_line(INSPECTION_POSE):
            self.get_logger().error("Failed to move to INSPECTION_POSE. Aborting setup.")
            return

        with self.state_lock:
            self.robot_is_moving = False
        self.get_logger().info("🤖 Robot setup complete. Listening for objects...")

        self.create_timer(1.0, self.execute_grasp_sequence)

def main(args=None):
    rclpy.init(args=args)
    node = FoundationPoseGraspBridge()
    
    ## --- FIX ---: Use a MultiThreadedExecutor to handle callbacks and futures safely.
    executor = MultiThreadedExecutor()
    executor.add_node(node)

    # Run the setup in a separate thread.
    # setup_thread = Thread(target=node.run_setup_and_main_loop, daemon=True)
    # setup_thread.start()

    try:
        # Spin the executor instead of the node directly.
        executor.spin()
    except KeyboardInterrupt:
        pass
    finally:
        executor.shutdown()
        node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()