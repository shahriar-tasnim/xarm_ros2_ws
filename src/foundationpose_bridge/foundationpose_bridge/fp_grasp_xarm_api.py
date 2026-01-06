#!/usr/bin/env python3
"""
CONTINUOUS LOOP VERSION - fp_grasp_xarm_api_continuous.py

Changes from original:
1. After grasp sequence completes, automatically resets and signals for new detection
2. Publishes '/grasp_cycle/status' topic to coordinate with FoundationPose node
3. Implements state machine: IDLE -> GRASPING -> RESETTING -> WAITING_FOR_DETECTION -> IDLE
4. Continuous operation - never stops, keeps processing new objects
"""

import rclpy
from rclpy.node import Node
from rclpy.callback_groups import ReentrantCallbackGroup, MutuallyExclusiveCallbackGroup
from rclpy.executors import MultiThreadedExecutor
import math
from xarm_msgs.srv import GetFloat32List, GripperMove, MoveCartesian, SetInt16, SetFloat32, SetInt16ById, Call
from std_msgs.msg import String, Bool
from control_msgs.action import GripperCommand
from rclpy.action import ActionClient
import json
from collections import defaultdict
import time
import threading
from enum import Enum


class GraspState(Enum):
    """State machine states for continuous operation"""
    IDLE = "IDLE"                           # Waiting, ready to receive objects
    GRASPING = "GRASPING"                   # Currently executing grasp sequence
    RESETTING = "RESETTING"                 # Returning to inspection position
    WAITING_FOR_DETECTION = "WAITING"       # Signaled for new detection, waiting


class FoundationPoseGraspXarmApiContinuous(Node):
    def __init__(self):
        super().__init__('foundationpose_grasp_xarm_api_continuous')

        self.get_logger().info("Initializing XArm5 Grasp Planner (CONTINUOUS MODE)...")

        # Create callback groups for concurrent execution
        self.service_cb_group = MutuallyExclusiveCallbackGroup()
        self.timer_cb_group = MutuallyExclusiveCallbackGroup()
        self.subscription_cb_group = MutuallyExclusiveCallbackGroup()

        # Object configurations - adjusted for xArm5
        self.OBJConfigs = {
            "cylinder": {
                "x_offset": 0.0,
                "y_offset": 10.0,
                "Z": 50.0,
                "GRASP": 500.0
            },
            "rectangle": {
                "x_offset": 0.0,
                "y_offset": 0.0,
                "Z": 20.0,
                "GRASP": 500.0
            },
            "cube": {
                "x_offset": 0.0,
                "y_offset": 0.0,
                "Z": 35.0,
                "GRASP": 500.0
            },
        }

        # Predefined positions for xArm5
        self.INSPECTION_POSITION = [
            200.0, 0.0, 400.0,
            math.radians(180), 0.0, 0.0
        ]
        
        self.PARALLEL_POSITION = [
            450.0, 0.0, 400.0,
            math.radians(180), 0.0, 0.0
        ]
        
        self.DROP_BOX_POSITION_STATE_1 = [
            100.0, -300.0, 400.0,
            math.radians(180), 0.0, math.radians(-90)
        ]
        
        self.DROP_BOX_POSITION_STATE_2 = [
            100.0, -300.0, 200.0,
            math.radians(180), 0.0, math.radians(-90)
        ]

        # Variables
        self.number_of_detected_objects = 0
        self.transformed_detected_objects_to_base = defaultdict(dict)
        self.grspbl_dtObjs = defaultdict(dict)
        self.ready_to_grasp = False
        self.is_robot_in_motion = False
        self.num_objs_to_grasp = 0
        self.last_msg_time = None
        self.time_out_duration = 20000.0
        
        # State machine for continuous operation
        self.current_state = GraspState.IDLE
        self.cycle_count = 0
        
        # Thread lock for grasp sequence
        self.grasp_lock = threading.Lock()
        self.grasp_thread = None

        # =============================================
        # NEW: Publisher for cycle status coordination
        # =============================================
        self.cycle_status_pub = self.create_publisher(
            String, '/grasp_cycle/status', 10
        )
        self.reset_detection_pub = self.create_publisher(
            Bool, '/grasp_cycle/reset_detection', 10
        )

        # Clients - assign to service callback group
        self.motion_ctrl_client = self.create_client(
            SetInt16ById, '/xarm/motion_enable',
            callback_group=self.service_cb_group
        )
        self.set_mode_client = self.create_client(
            SetInt16, '/xarm/set_mode',
            callback_group=self.service_cb_group
        )
        self.set_state_client = self.create_client(
            SetInt16, '/xarm/set_state',
            callback_group=self.service_cb_group
        )
        self.move_line_client = self.create_client(
            MoveCartesian, '/xarm/set_position',
            callback_group=self.service_cb_group
        )
        self.gripper_config_client = self.create_client(
            SetFloat32, '/xarm/set_gripper_speed',
            callback_group=self.service_cb_group
        )
        self.gripper_action_client = ActionClient(
            self, GripperCommand, '/xarm_gripper/gripper_action'
        )
        self.get_servo_angle_client = self.create_client(
            GetFloat32List, '/xarm/get_servo_angle',
            callback_group=self.service_cb_group
        )
        self.clear_error_client = self.create_client(
            Call, '/xarm/clean_error',
            callback_group=self.service_cb_group
        )
        self.set_collision_sensitivity_client = self.create_client(
            SetInt16, '/xarm/set_collision_sensitivity',
            callback_group=self.service_cb_group
        )
        self.gripper_enable_client = self.create_client(
            SetInt16, '/xarm/set_gripper_enable',
            callback_group=self.service_cb_group
        )
        self.gripper_mode_client = self.create_client(
            SetInt16, '/xarm/set_gripper_mode',
            callback_group=self.service_cb_group
        )
        self.gripper_position_client = self.create_client(
            GripperMove, '/xarm/set_gripper_position',
            callback_group=self.service_cb_group
        )
        self.gripper_speed_client = self.create_client(
            SetFloat32, '/xarm/set_gripper_speed',
            callback_group=self.service_cb_group
        )

        # Wait for all services to be available
        self._wait_for_services()
        
        # Initialize robot
        self.get_logger().info("Setting up robot...")
        self._init_robot_sync()

        # Timers - use separate callback group
        self.check_timer = self.create_timer(
            1.0, self.check_timeout,
            callback_group=self.timer_cb_group
        )

        # Subscriber - use separate callback group
        self.detected_objects_sub = self.create_subscription(
            String,
            '/transformed_detected_objects',
            self.transformed_detObjects_callback,
            10,
            callback_group=self.subscription_cb_group
        )

        # Main loop timer - checks if ready to grasp
        self.main_timer = self.create_timer(
            0.5, self.main_callback,
            callback_group=self.timer_cb_group
        )
        
        # Publish initial status
        self._publish_status("READY")
        
        self.get_logger().info("=" * 60)
        self.get_logger().info("🔄 XArm5 Grasp Planner ready (CONTINUOUS MODE)")
        self.get_logger().info("   System will automatically reset after each grasp cycle")
        self.get_logger().info("=" * 60)

    def _publish_status(self, status: str):
        """Publish current cycle status for coordination"""
        msg = String()
        msg.data = json.dumps({
            "status": status,
            "state": self.current_state.value,
            "cycle_count": self.cycle_count,
            "timestamp": time.time()
        })
        self.cycle_status_pub.publish(msg)
        self.get_logger().info(f"📡 Status: {status} (cycle #{self.cycle_count})")

    def _signal_reset_detection(self):
        """Signal FoundationPose to reset and start new detection"""
        msg = Bool()
        msg.data = True
        self.reset_detection_pub.publish(msg)
        self.get_logger().info("📡 Signaled: Reset detection (ready for new objects)")

    def _reset_for_new_cycle(self):
        """Reset all state variables for a new detection cycle"""
        self.number_of_detected_objects = 0
        self.transformed_detected_objects_to_base = defaultdict(dict)
        self.grspbl_dtObjs = defaultdict(dict)
        self.ready_to_grasp = False
        self.num_objs_to_grasp = 0
        self.last_msg_time = None
        self.current_state = GraspState.IDLE
        
        self.get_logger().info("🔄 State reset - ready for new detection cycle")

    def _wait_for_services(self):
        """Wait for all required services to be available"""
        services = [
            (self.motion_ctrl_client, '/xarm/motion_enable'),
            (self.set_mode_client, '/xarm/set_mode'),
            (self.set_state_client, '/xarm/set_state'),
            (self.move_line_client, '/xarm/set_position'),
        ]
        
        for client, name in services:
            while not client.wait_for_service(timeout_sec=2.0):
                self.get_logger().info(f'Waiting for {name} service...')
        
        self.get_logger().info("All services available!")

    def _init_robot_sync(self):
        """Initialize robot - called once at startup (can use blocking calls here)"""
        # Motion enable
        req = SetInt16ById.Request()
        req.id = 8
        req.data = 1
        future = self.motion_ctrl_client.call_async(req)
        rclpy.spin_until_future_complete(self, future, timeout_sec=5.0)
        if future.result():
            self.get_logger().info(f"Motion ctrl: {future.result().message}")
        time.sleep(0.5)
        
        # Set mode
        req = SetInt16.Request()
        req.data = 0
        future = self.set_mode_client.call_async(req)
        rclpy.spin_until_future_complete(self, future, timeout_sec=5.0)
        if future.result():
            self.get_logger().info(f"Robot mode: {future.result().message}")
        time.sleep(0.5)
        
        # Set state
        req = SetInt16.Request()
        req.data = 0
        future = self.set_state_client.call_async(req)
        rclpy.spin_until_future_complete(self, future, timeout_sec=5.0)
        if future.result():
            self.get_logger().info(f"Robot state: {future.result().message}")
        time.sleep(0.5)

        # Initialize gripper
        if not self.init_gripper():
            self.get_logger().error("Failed to initialize gripper!")
        else:
            # Test gripper
            self.get_logger().info("Testing gripper...")
            self._call_gripper_sync(0)    # Close
            time.sleep(1)
            self._call_gripper_sync(850)  # Open
            time.sleep(1)

        # Move to starting positions
        self.get_logger().info("Moving to starting positions...")
        self._move_line_sync(self.PARALLEL_POSITION, velo=160.0, acc=200.0)
        time.sleep(1)
        self._move_line_sync(self.INSPECTION_POSITION, velo=160.0, acc=200.0)
        self.is_robot_in_motion = False
        time.sleep(2.0)

    def init_gripper(self):
        """Initialize xArm gripper"""
        self.get_logger().info("Initializing xArm gripper...")
        
        # 1. Enable gripper
        if not self.gripper_enable_client.wait_for_service(timeout_sec=5.0):
            self.get_logger().error("Gripper enable service not available!")
            return False
        
        req = SetInt16.Request()
        req.data = 1  # 1 = enable
        future = self.gripper_enable_client.call_async(req)
        
        timeout = 5.0
        start = time.time()
        while not future.done():
            if time.time() - start > timeout:
                self.get_logger().error("Gripper enable timed out")
                return False
            time.sleep(0.1)
        
        result = future.result()
        if result is None or result.ret != 0:
            self.get_logger().error(f"Failed to enable gripper: {result}")
            return False
        self.get_logger().info("✅ Gripper enabled")
        time.sleep(0.3)
        
        # 2. Set gripper mode (0 = position control)
        if not self.gripper_mode_client.wait_for_service(timeout_sec=5.0):
            self.get_logger().error("Gripper mode service not available!")
            return False
        
        req = SetInt16.Request()
        req.data = 0
        future = self.gripper_mode_client.call_async(req)
        
        start = time.time()
        while not future.done():
            if time.time() - start > timeout:
                self.get_logger().error("Gripper mode set timed out")
                return False
            time.sleep(0.1)
        
        result = future.result()
        if result is None or result.ret != 0:
            self.get_logger().error(f"Failed to set gripper mode: {result}")
            return False
        self.get_logger().info("✅ Gripper mode set to position control")
        time.sleep(0.3)
        
        # 3. Set gripper speed
        if not self.gripper_speed_client.wait_for_service(timeout_sec=5.0):
            self.get_logger().error("Gripper speed service not available!")
            return False
        
        req = SetFloat32.Request()
        req.data = 2000.0
        future = self.gripper_speed_client.call_async(req)
        
        start = time.time()
        while not future.done():
            if time.time() - start > timeout:
                self.get_logger().error("Gripper speed set timed out")
                return False
            time.sleep(0.1)
        
        result = future.result()
        if result is None or result.ret != 0:
            self.get_logger().error(f"Failed to set gripper speed: {result}")
            return False
        self.get_logger().info("✅ Gripper speed set to 2000")
        
        return True

    def _call_gripper_sync(self, position):
        """Synchronous gripper call for initialization"""
        if not self.gripper_position_client.wait_for_service(timeout_sec=5.0):
            self.get_logger().error("Gripper position service not available!")
            return False
        
        req = GripperMove.Request()
        req.pos = float(position)
        req.wait = True
        req.timeout = 5.0
        
        future = self.gripper_position_client.call_async(req)
        rclpy.spin_until_future_complete(self, future, timeout_sec=10.0)
        
        if future.result() is not None and future.result().ret == 0:
            self.get_logger().info(f"✅ Gripper moved to {position}")
            return True
        return False

    def _move_line_sync(self, position, velo=150.0, acc=150.0):
        """Synchronous move for initialization"""
        req = MoveCartesian.Request()
        req.pose = [float(p) for p in position]
        req.speed = float(velo)
        req.acc = float(acc)
        req.mvtime = 0.0
        req.wait = True
        req.timeout = -1.0
        req.radius = -1.0
        req.is_tool_coord = False
        req.relative = False
        req.motion_type = 1

        self.get_logger().info(
            f"🤖 Moving to: X={position[0]:.1f}, Y={position[1]:.1f}, Z={position[2]:.1f}mm"
        )

        future = self.move_line_client.call_async(req)
        rclpy.spin_until_future_complete(self, future, timeout_sec=60.0)
        
        if future.result() is not None:
            result = future.result()
            if result.ret == 0:
                self.get_logger().info(f"✅ Move completed: {result.message}")
                return True
            else:
                self.get_logger().error(f"❌ Move failed (code {result.ret}): {result.message}")
                return False
        return False

    def check_timeout(self):
        if self.last_msg_time is None:
            return
        if not self.is_robot_in_motion:
            time_since_last_msg = (self.get_clock().now() - self.last_msg_time).nanoseconds / 1e9
            if time_since_last_msg > self.time_out_duration:
                self.number_of_detected_objects = 0
                self.transformed_detected_objects_to_base = defaultdict(dict)
                self.grspbl_dtObjs = defaultdict(dict)
                self.ready_to_grasp = False
                self.num_objs_to_grasp = 0
                self.get_logger().warn(f"Timeout: No objects for {time_since_last_msg:.1f}s")

    def transformed_detObjects_callback(self, msg: String):
        # Don't accept new objects while robot is moving or in certain states
        if self.is_robot_in_motion:
            return
        if self.current_state not in [GraspState.IDLE, GraspState.WAITING_FOR_DETECTION]:
            return
            
        self.last_msg_time = self.get_clock().now()
        transformed_detected_objects_to_base = json.loads(msg.data)
        self.number_of_detected_objects = len(transformed_detected_objects_to_base)

        self.get_logger().info(f"Received {self.number_of_detected_objects} transformed objects")

        self.grspbl_dtObjs = {}
        counter = 0
        
        for i in range(1, self.number_of_detected_objects + 1):
            obj_in = transformed_detected_objects_to_base[f"Object_{i}"]
            
            # Convert to mm
            x_mm = obj_in["X"] * 1000
            y_mm = obj_in["Y"] * 1000
            z_mm = obj_in["Z"] * 1000
            
            # Workspace validation
            radius = math.sqrt(x_mm**2 + y_mm**2)
            
            if radius > 650:
                self.get_logger().warn(
                    f"Object_{i} ({obj_in['Name']}) TOO FAR: {radius:.1f}mm > 650mm"
                )
                continue
                
            if radius < 100:
                self.get_logger().warn(
                    f"Object_{i} ({obj_in['Name']}) TOO CLOSE: {radius:.1f}mm < 100mm"
                )
                continue
            
            if z_mm < -10 or z_mm > 500:
                self.get_logger().warn(
                    f"Object_{i} ({obj_in['Name']}) Z={z_mm:.1f}mm out of range (-10 to 500mm)"
                )
                continue
            
            if z_mm < 20:
                self.get_logger().warn(
                    f"Object_{i} ({obj_in['Name']}) detected at Z={z_mm:.1f}mm - "
                    f"adjusting to minimum safe Z=30mm"
                )
                z_mm = 30.0
            
            # Only process graspable objects
            if obj_in["Grasp"]:
                obj_out = f"Object_{counter + 1}"
                
                self.grspbl_dtObjs[obj_out] = {
                    "Name": obj_in["Name"],
                    "X": x_mm,
                    "Y": y_mm,
                    "Z": z_mm,
                    "Roll": math.radians(180.0),
                    "Pitch": math.radians(0.0),
                    "Yaw": math.radians(0.0)
                }
                
                self.get_logger().info(
                    f"✅ {obj_out}: {obj_in['Name']} at "
                    f"[X={x_mm:.1f}, Y={y_mm:.1f}, Z={z_mm:.1f}]mm, "
                    f"radius={radius:.1f}mm → "
                    f"Roll=180°, Pitch=0°, Yaw=0°"
                )
                counter += 1
            else:
                self.get_logger().info(
                    f"❌ Object_{i} ({obj_in['Name']}) not graspable "
                    f"(original R={obj_in['Roll']:.1f}°, P={obj_in['Pitch']:.1f}°)"
                )

        self.num_objs_to_grasp = counter
        if self.num_objs_to_grasp > 0:
            self.ready_to_grasp = True
            self.get_logger().info(f"🎯 Ready to grasp {self.num_objs_to_grasp} object(s)")
        else:
            self.get_logger().warn("No graspable objects in workspace")

    def main_callback(self):
        """Timer callback - checks if ready to grasp and starts grasp thread"""
        if not self.ready_to_grasp:
            return
        
        # Check if already running a grasp sequence
        if self.grasp_thread is not None and self.grasp_thread.is_alive():
            return
            
        self.ready_to_grasp = False
        self.is_robot_in_motion = True
        self.current_state = GraspState.GRASPING
        
        # Publish status
        self._publish_status("GRASPING")
        
        # Run grasp sequence in separate thread to avoid blocking
        self.grasp_thread = threading.Thread(target=self._run_grasp_sequence_continuous)
        self.grasp_thread.start()

    def _run_grasp_sequence_continuous(self):
        """
        Run the grasp sequence in a separate thread.
        After completion, automatically reset for new cycle.
        """
        self.get_logger().info(f"\n{'='*60}")
        self.get_logger().info(f"🚀 CYCLE #{self.cycle_count + 1}: Starting grasp sequence")
        self.get_logger().info(f"   Objects to grasp: {self.num_objs_to_grasp}")
        self.get_logger().info(f"{'='*60}")
        
        objects_grasped = 0
        
        try:
            for i in range(self.num_objs_to_grasp):
                obj_key = f"Object_{i+1}"
                obj_name = self.grspbl_dtObjs[obj_key]["Name"]
                
                self.get_logger().info(f"\n{'─'*40}")
                self.get_logger().info(f"📦 Grasping {obj_key}: {obj_name}")
                self.get_logger().info(f"{'─'*40}")
                
                # 1. Move to parallel/safe position
                if not self._call_move_service(self.PARALLEL_POSITION, velo=100.0, acc=100.0):
                    self.get_logger().error(f"Failed to reach parallel position")
                    break
                time.sleep(0.5)
                
                # 2. Calculate approach position (100mm above object)
                approach_pos = [
                    self.grspbl_dtObjs[obj_key]["X"] + self.OBJConfigs[obj_name]["x_offset"],
                    self.grspbl_dtObjs[obj_key]["Y"] + self.OBJConfigs[obj_name]["y_offset"],
                    self.OBJConfigs[obj_name]["Z"] + 100,
                    self.grspbl_dtObjs[obj_key]["Roll"],
                    self.grspbl_dtObjs[obj_key]["Pitch"],
                    self.grspbl_dtObjs[obj_key]["Yaw"]
                ]
                
                self.get_logger().info(f"Moving to approach position (100mm above grasp)")
                if not self._call_move_service(approach_pos, velo=60.0, acc=120.0):
                    self.get_logger().error(f"Failed to reach approach position")
                    break
                time.sleep(0.5)
                
                # 3. Move down to grasp height
                grasp_pos = [
                    self.grspbl_dtObjs[obj_key]["X"] + self.OBJConfigs[obj_name]["x_offset"],
                    self.grspbl_dtObjs[obj_key]["Y"] + self.OBJConfigs[obj_name]["y_offset"],
                    self.OBJConfigs[obj_name]["Z"],
                    self.grspbl_dtObjs[obj_key]["Roll"],
                    self.grspbl_dtObjs[obj_key]["Pitch"],
                    self.grspbl_dtObjs[obj_key]["Yaw"]
                ]
                
                self.get_logger().info(f"Moving down to grasp height")
                if not self._call_move_service(grasp_pos, velo=80.0, acc=100.0):
                    self.get_logger().error(f"Failed to reach grasp position")
                    break
                time.sleep(0.5)
                
                # 4. Close gripper
                self._set_collision_sensitivity(0)
                self._call_gripper(self.OBJConfigs[obj_name]["GRASP"])
                time.sleep(1.5)
                
                # 5. Lift up
                self.get_logger().info(f"Lifting object")
                if not self._call_move_service(approach_pos, velo=150.0, acc=150.0):
                    self.get_logger().error(f"Failed to lift object")
                    break
                time.sleep(0.5)
                
                # 6. Return to parallel
                if not self._call_move_service(self.PARALLEL_POSITION, velo=150.0, acc=180.0):
                    self.get_logger().error(f"Failed to return to parallel")
                    break
                time.sleep(0.5)
                
                # 7. Move to drop box
                self.get_logger().info(f"Moving to drop box")
                if not self._call_move_service(self.DROP_BOX_POSITION_STATE_1, velo=150.0, acc=180.0):
                    self.get_logger().error(f"Failed to reach drop box position 1")
                    break
                time.sleep(0.5)
                
                if not self._call_move_service(self.DROP_BOX_POSITION_STATE_2, velo=150.0, acc=150.0):
                    self.get_logger().error(f"Failed to reach drop box position 2")
                    break
                time.sleep(0.5)
                
                # 8. Release object
                self.get_logger().info(f"Releasing object")
                self._set_collision_sensitivity(3)
                self._call_gripper(850)
                time.sleep(1.5)
                
                # 9. Return to safe position
                if not self._call_move_service(self.DROP_BOX_POSITION_STATE_1, velo=150.0, acc=200.0):
                    self.get_logger().error(f"Failed to return from drop box")
                    break
                time.sleep(0.5)
                
                if not self._call_move_service(self.PARALLEL_POSITION, velo=150.0, acc=200.0):
                    self.get_logger().error(f"Failed to return to parallel")
                    break
                time.sleep(0.5)
                
                objects_grasped += 1
                self.get_logger().info(f"✅ Successfully grasped and placed {obj_name}")

            # =============================================
            # NEW: Continuous operation - reset for next cycle
            # =============================================
            self.current_state = GraspState.RESETTING
            self._publish_status("RESETTING")
            
            # Return to inspection position
            self.get_logger().info(f"\n{'─'*40}")
            self.get_logger().info(f"🔄 Returning to inspection position...")
            self.get_logger().info(f"{'─'*40}")
            self._call_move_service(self.INSPECTION_POSITION, velo=150.0, acc=200.0)
            
            # Update cycle count
            self.cycle_count += 1
            
            self.get_logger().info(f"\n{'='*60}")
            self.get_logger().info(f"🎉 CYCLE #{self.cycle_count} COMPLETED!")
            self.get_logger().info(f"   Objects grasped: {objects_grasped}/{self.num_objs_to_grasp}")
            self.get_logger().info(f"{'='*60}")
            
            # Wait a moment before signaling for new detection
            time.sleep(2.0)
            
            # Signal for new detection
            self.current_state = GraspState.WAITING_FOR_DETECTION
            self._publish_status("WAITING_FOR_DETECTION")
            self._signal_reset_detection()
            
            # Reset state for new cycle
            self._reset_for_new_cycle()
            
            self.get_logger().info(f"\n🔄 Ready for next cycle - waiting for new objects...")
            self.get_logger().info(f"   Place objects in workspace and they will be detected automatically")
            
        except Exception as e:
            self.get_logger().error(f"Exception during grasp sequence: {str(e)}")
            import traceback
            self.get_logger().error(traceback.format_exc())
            
            # Even on error, try to reset
            self._publish_status("ERROR_RECOVERY")
            self._call_move_service(self.INSPECTION_POSITION, velo=100.0, acc=100.0)
            self._reset_for_new_cycle()
            
        finally:
            self.is_robot_in_motion = False

    def _call_move_service(self, position, velo=100.0, acc=100.0, retry_on_error=True):
        """Call move service with proper timeout handling."""
        req = MoveCartesian.Request()
        req.pose = [float(p) for p in position]
        req.speed = float(velo)
        req.acc = float(acc)
        req.mvtime = 0.0
        req.wait = True
        req.timeout = -1.0
        req.radius = -1.0
        req.is_tool_coord = False
        req.relative = False
        req.motion_type = 1

        self.get_logger().info(
            f"🤖 Moving to: X={position[0]:.1f}, Y={position[1]:.1f}, Z={position[2]:.1f}mm | "
            f"R={math.degrees(position[3]):.1f}°, P={math.degrees(position[4]):.1f}°, Y={math.degrees(position[5]):.1f}° | "
            f"v={velo:.1f}mm/s"
        )

        future = self.move_line_client.call_async(req)
        
        timeout_sec = 60.0
        start_time = time.time()
        
        while not future.done():
            if time.time() - start_time > timeout_sec:
                self.get_logger().error(f"❌ Move service call timed out after {timeout_sec}s")
                return False
            time.sleep(0.1)
        
        if future.result() is not None:
            result = future.result()
            if result.ret == 0:
                self.get_logger().info(f"✅ Move completed: {result.message}")
                return True
            else:
                self.get_logger().error(f"❌ Move failed (code {result.ret}): {result.message}")
                if retry_on_error and result.ret in [1, 9, -9]:
                    self.get_logger().warn("🔄 Attempting error recovery...")
                    if self._clear_error_and_reset():
                        time.sleep(0.5)
                        return self._call_move_service(position, velo, acc, retry_on_error=False)
                return False
        else:
            self.get_logger().error('❌ Move service call failed - no result')
            return False

    def _call_gripper(self, position):
        """Move xArm gripper to specified position."""
        self.get_logger().info(f"🤖 Gripper → {position}")
        
        if not self.gripper_position_client.wait_for_service(timeout_sec=5.0):
            self.get_logger().error("Gripper position service not available!")
            return False
        
        req = GripperMove.Request()
        req.pos = float(position)
        req.wait = True
        req.timeout = 5.0
        
        future = self.gripper_position_client.call_async(req)
        
        timeout_sec = 10.0
        start_time = time.time()
        
        while not future.done():
            if time.time() - start_time > timeout_sec:
                self.get_logger().error(f"❌ Gripper move timed out after {timeout_sec}s")
                return False
            time.sleep(0.1)
        
        result = future.result()
        if result is not None:
            if result.ret == 0:
                self.get_logger().info(f"✅ Gripper moved to {position}")
                return True
            else:
                self.get_logger().error(f"❌ Gripper move failed (code {result.ret}): {result.message}")
                return False
        else:
            self.get_logger().error("❌ Gripper service call failed - no result")
            return False

    def _clear_error_and_reset(self):
        """Clear robot error and reset state"""
        self.get_logger().info("Clearing robot error...")
        
        if self.clear_error_client.wait_for_service(timeout_sec=2.0):
            req = Call.Request()
            future = self.clear_error_client.call_async(req)
            
            timeout = 5.0
            start = time.time()
            while not future.done():
                if time.time() - start > timeout:
                    return False
                time.sleep(0.1)
            
            result = future.result()
            if result and result.ret == 0:
                self.get_logger().info("✅ Error cleared")
        
        time.sleep(0.3)
        
        req = SetInt16.Request()
        req.data = 0
        future = self.set_state_client.call_async(req)
        
        start = time.time()
        while not future.done():
            if time.time() - start > 5.0:
                return False
            time.sleep(0.1)
        
        result = future.result()
        if result and result.ret == 0:
            self.get_logger().info("✅ Robot state reset")
            time.sleep(0.5)
            return True
        return False

    def _set_collision_sensitivity(self, level):
        """Set collision sensitivity level."""
        self.get_logger().info(f"Setting collision sensitivity to {level}")
        
        if not self.set_collision_sensitivity_client.wait_for_service(timeout_sec=2.0):
            self.get_logger().warn("Collision sensitivity service not available")
            return False
        
        req = SetInt16.Request()
        req.data = level
        future = self.set_collision_sensitivity_client.call_async(req)
        
        start = time.time()
        while not future.done():
            if time.time() - start > 5.0:
                return False
            time.sleep(0.1)
        
        result = future.result()
        return result and result.ret == 0


def main(args=None):
    rclpy.init(args=args)
    
    node = FoundationPoseGraspXarmApiContinuous()
    
    # Use MultiThreadedExecutor to allow concurrent callback execution
    executor = MultiThreadedExecutor(num_threads=4)
    executor.add_node(node)
    
    try:
        executor.spin()
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()