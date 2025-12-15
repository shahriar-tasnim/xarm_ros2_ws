#!/usr/bin/env python3
"""
MODIFIED VERSION - fp_grasp_xarm_api.py
Changes for Anomaly Detection Continuous Loop:
1. Added reject bin position (DROP_BOX_REJECT) for anomaly objects
2. Added /robot/ready_for_detection publisher to signal detection node
3. Added /anomaly_detection/result subscriber to get classification
4. Modified grasp sequence to sort based on anomaly status
5. Statistics tracking for good/anomaly counts
"""

import rclpy
from rclpy.node import Node
from rclpy.callback_groups import ReentrantCallbackGroup, MutuallyExclusiveCallbackGroup
from rclpy.executors import MultiThreadedExecutor
import math
from xarm_msgs.srv import GetFloat32List, GripperMove, MoveCartesian, SetInt16, SetFloat32, SetInt16ById, Call
from std_msgs.msg import String, Bool  # ADDED Bool
from control_msgs.action import GripperCommand
from rclpy.action import ActionClient
import json
from collections import defaultdict
import time
import threading


class FoundationPoseGraspXarmApi(Node):
    def __init__(self):
        super().__init__('foundationpose_grasp_xarm_api')

        self.get_logger().info("Initializing XArm5 Grasp Planner with Anomaly Sorting...")

        # Create callback groups for concurrent execution
        self.service_cb_group = MutuallyExclusiveCallbackGroup()
        self.timer_cb_group = MutuallyExclusiveCallbackGroup()
        self.subscription_cb_group = MutuallyExclusiveCallbackGroup()

        # Object configurations - adjusted for xArm5
        self.OBJConfigs = {
            "square": {
                "x_offset": 0.0,
                "y_offset": 0.0,
                "Z": 27.0,
                "GRASP": 500.0
            },
            "rectangle": {
                "x_offset": 0.0,
                "y_offset": 0.0,
                "Z": 20.0,
                "GRASP": 500.0
            },
            "mulimeter": {
                "x_offset": 0.0,
                "y_offset": 0.0,
                "Z": 15.0,
                "GRASP": 700.0
            },
            # Default config for unknown objects
            "default": {
                "x_offset": 0.0,
                "y_offset": 0.0,
                "Z": 25.0,
                "GRASP": 550.0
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
        
        # ACCEPT bin (good objects) - original drop box
        self.DROP_BOX_POSITION_STATE_1 = [
            100.0, -300.0, 400.0,
            math.radians(180), 0.0, math.radians(-90)
        ]
        
        self.DROP_BOX_POSITION_STATE_2 = [
            100.0, -300.0, 200.0,
            math.radians(180), 0.0, math.radians(-90)
        ]

        # ============ NEW: REJECT bin for anomaly/defective objects ============
        self.DROP_BOX_REJECT_STATE_1 = [
            360.0, -230.0, 330.0,  # Positive Y (opposite side)
            math.radians(180), 0.0, math.radians(90)
        ]
        
        self.DROP_BOX_REJECT_STATE_2 = [
            400.0, -280.0, 200.0,
            math.radians(180), 0.0, math.radians(90)
        ]

        # Variables
        self.number_of_detected_objects = 0
        self.transformed_detected_objects_to_base = defaultdict(dict)
        self.grspbl_dtObjs = defaultdict(dict)
        self.ready_to_grasp = False
        self.is_robot_in_motion = False
        self.num_objs_to_grasp = 0
        self.last_msg_time = None
        self.time_out_duration = 300.0
        
        # ============ NEW: Anomaly detection variables ============
        self.current_is_anomaly = False
        self.anomaly_score = 0.0
        self.anomaly_result_received = False
        
        # Statistics for continuous operation
        self.total_processed = 0
        self.total_good = 0
        self.total_anomaly = 0
        
        # Thread lock for grasp sequence
        self.grasp_lock = threading.Lock()
        self.grasp_thread = None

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

        # ============ NEW: Publisher to signal ready for detection ============
        self.robot_ready_pub = self.create_publisher(
            Bool, '/robot/ready_for_detection', 10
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

        # Subscriber for transformed objects (existing)
        self.detected_objects_sub = self.create_subscription(
            String,
            '/transformed_detected_objects',
            self.transformed_detObjects_callback,
            10,
            callback_group=self.subscription_cb_group
        )

        # ============ NEW: Subscriber for anomaly detection result ============
        self.anomaly_result_sub = self.create_subscription(
            String,
            '/anomaly_detection/result',
            self.anomaly_result_callback,
            10,
            callback_group=self.subscription_cb_group
        )

        # Main loop timer - checks if ready to grasp
        self.main_timer = self.create_timer(
            0.5, self.main_callback,
            callback_group=self.timer_cb_group
        )
        
        self.get_logger().info("XArm5 Grasp Planner ready!")
        self.get_logger().info(f"Accept bin: Y={self.DROP_BOX_POSITION_STATE_2[1]}mm")
        self.get_logger().info(f"Reject bin: Y={self.DROP_BOX_REJECT_STATE_2[1]}mm")
        
        # Signal ready for first detection
        time.sleep(2.0)
        self._signal_ready_for_detection()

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
        """Initialize robot - called once at startup"""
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
            self.get_logger().info("Testing gripper...")
            self._call_gripper_sync(0)
            time.sleep(1)
            self._call_gripper_sync(850)
            time.sleep(1)

        # Move to starting positions
        self.get_logger().info("Moving to starting positions...")
        self._move_line_sync(self.PARALLEL_POSITION, velo=60.0, acc=160.0)
        time.sleep(1)
        self._move_line_sync(self.INSPECTION_POSITION, velo=60.0, acc=160.0)
        self.is_robot_in_motion = False
        time.sleep(2.0)

    def init_gripper(self):
        """Initialize xArm gripper"""
        self.get_logger().info("Initializing xArm gripper...")
        
        # Enable gripper
        if not self.gripper_enable_client.wait_for_service(timeout_sec=5.0):
            self.get_logger().error("Gripper enable service not available!")
            return False
        
        req = SetInt16.Request()
        req.data = 1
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
        self.get_logger().info("Gripper enabled")
        time.sleep(0.3)
        
        # Set gripper mode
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
        self.get_logger().info("Gripper mode set")
        time.sleep(0.3)
        
        # Set gripper speed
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
        self.get_logger().info("Gripper speed set")
        
        return True

    # ============ NEW: Signal ready for detection ============
    def _signal_ready_for_detection(self):
        """Signal to perception node that robot is ready for next object"""
        msg = Bool()
        msg.data = True
        self.robot_ready_pub.publish(msg)
        self.get_logger().info("Signaled ready for next detection")

    # ============ NEW: Anomaly result callback ============
    def anomaly_result_callback(self, msg: String):
        """Receive anomaly classification for sorting decision"""
        if self.is_robot_in_motion:
            return
        
        try:
            data = json.loads(msg.data)
            self.current_is_anomaly = data.get('is_anomaly', False)
            self.anomaly_score = data.get('score', 0.0)
            self.anomaly_result_received = True
            
            status = "ANOMALY" if self.current_is_anomaly else "GOOD"
            self.get_logger().info(f"Received classification: {status} (score: {self.anomaly_score:.3f})")
            
        except json.JSONDecodeError as e:
            self.get_logger().error(f"Failed to parse anomaly result: {e}")

    def _move_line_sync(self, position, velo=60.0, acc=100.0):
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
            f"Moving to: X={position[0]:.1f}, Y={position[1]:.1f}, Z={position[2]:.1f}mm"
        )

        future = self.move_line_client.call_async(req)
        rclpy.spin_until_future_complete(self, future, timeout_sec=60.0)
        
        if future.result() is not None:
            result = future.result()
            if result.ret == 0:
                self.get_logger().info(f"Move completed: {result.message}")
                return True
            else:
                self.get_logger().error(f"Move failed (code {result.ret}): {result.message}")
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
        if self.is_robot_in_motion:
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
                self.get_logger().warn(f"Object_{i} ({obj_in['Name']}) TOO FAR: {radius:.1f}mm > 650mm")
                continue
                
            if radius < 100:
                self.get_logger().warn(f"Object_{i} ({obj_in['Name']}) TOO CLOSE: {radius:.1f}mm < 100mm")
                continue
            
            if z_mm < -10 or z_mm > 500:
                self.get_logger().warn(f"Object_{i} ({obj_in['Name']}) Z={z_mm:.1f}mm out of range")
                continue
            
            if z_mm < 20:
                self.get_logger().warn(f"Object_{i} adjusting Z from {z_mm:.1f}mm to 30mm")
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
                    f"{obj_out}: {obj_in['Name']} at [{x_mm:.1f}, {y_mm:.1f}, {z_mm:.1f}]mm"
                )
                counter += 1
            else:
                self.get_logger().info(f"Object_{i} ({obj_in['Name']}) not graspable")

        self.num_objs_to_grasp = counter
        if self.num_objs_to_grasp > 0:
            self.ready_to_grasp = True
            self.get_logger().info(f"Ready to grasp {self.num_objs_to_grasp} object(s)")
        else:
            self.get_logger().warn("No graspable objects in workspace")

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
            self.get_logger().info(f"Gripper moved to {position}")
            return True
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
                self.get_logger().info("Error cleared")
        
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
            self.get_logger().info("Robot state reset")
            time.sleep(0.5)
            return True
        return False

    def _set_collision_sensitivity(self, level):
        """Set collision sensitivity level"""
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

    def main_callback(self):
        """Timer callback - checks if ready to grasp and starts grasp thread"""
        if not self.ready_to_grasp:
            return
        
        # Wait for anomaly result before grasping
        if not self.anomaly_result_received:
            return
        
        # Check if already running a grasp sequence
        if self.grasp_thread is not None and self.grasp_thread.is_alive():
            return
            
        self.ready_to_grasp = False
        self.is_robot_in_motion = True
        
        # Run grasp sequence in separate thread
        self.grasp_thread = threading.Thread(target=self._run_grasp_sequence)
        self.grasp_thread.start()

    def _run_grasp_sequence(self):
        """Run the grasp sequence with anomaly-based sorting"""
        self.get_logger().info(f"Starting grasp sequence for {self.num_objs_to_grasp} object(s)")
        
        try:
            for i in range(self.num_objs_to_grasp):
                obj_key = f"Object_{i+1}"
                obj_name = self.grspbl_dtObjs[obj_key]["Name"]
                
                # Get object config (use default if not found)
                obj_config = self.OBJConfigs.get(obj_name, self.OBJConfigs["default"])
                
                self.get_logger().info(f"\n{'='*60}")
                self.get_logger().info(f"Grasping {obj_key}: {obj_name}")
                self.get_logger().info(f"Anomaly: {self.current_is_anomaly}, Score: {self.anomaly_score:.3f}")
                self.get_logger().info(f"{'='*60}")
                
                # 1. Move to parallel/safe position
                if not self._call_move_service(self.PARALLEL_POSITION, velo=60.0, acc=100.0):
                    self.get_logger().error("Failed to reach parallel position")
                    break
                time.sleep(0.5)
                
                # 2. Calculate approach position (100mm above object)
                approach_pos = [
                    self.grspbl_dtObjs[obj_key]["X"] + obj_config["x_offset"],
                    self.grspbl_dtObjs[obj_key]["Y"] + obj_config["y_offset"],
                    obj_config["Z"] + 100,
                    self.grspbl_dtObjs[obj_key]["Roll"],
                    self.grspbl_dtObjs[obj_key]["Pitch"],
                    self.grspbl_dtObjs[obj_key]["Yaw"]
                ]
                
                self.get_logger().info("Moving to approach position (100mm above)")
                if not self._call_move_service(approach_pos, velo=60.0, acc=120.0):
                    self.get_logger().error("Failed to reach approach position")
                    break
                time.sleep(0.5)
                
                # 3. Move down to grasp height
                grasp_pos = [
                    self.grspbl_dtObjs[obj_key]["X"] + obj_config["x_offset"],
                    self.grspbl_dtObjs[obj_key]["Y"] + obj_config["y_offset"],
                    obj_config["Z"],
                    self.grspbl_dtObjs[obj_key]["Roll"],
                    self.grspbl_dtObjs[obj_key]["Pitch"],
                    self.grspbl_dtObjs[obj_key]["Yaw"]
                ]
                
                self.get_logger().info("Moving down to grasp height")
                if not self._call_move_service(grasp_pos, velo=20.0, acc=100.0):
                    self.get_logger().error("Failed to reach grasp position")
                    break
                time.sleep(0.5)
                
                # 4. Close gripper
                self._set_collision_sensitivity(0)
                self._call_gripper(obj_config["GRASP"])
                time.sleep(1.5)
                
                # 5. Lift up
                self.get_logger().info("Lifting object")
                if not self._call_move_service(approach_pos, velo=50.0, acc=150.0):
                    self.get_logger().error("Failed to lift object")
                    break
                time.sleep(0.5)
                
                # 6. Return to parallel
                if not self._call_move_service(self.PARALLEL_POSITION, velo=70.0, acc=180.0):
                    self.get_logger().error("Failed to return to parallel")
                    break
                time.sleep(0.5)
                
                # ============ MODIFIED: Sort based on anomaly status ============
                # 7. Move to appropriate drop box
                if self.current_is_anomaly:
                    self.get_logger().info("Moving to REJECT bin (anomaly/defective)")
                    drop_high = self.DROP_BOX_REJECT_STATE_1
                    drop_low = self.DROP_BOX_REJECT_STATE_2
                    self.total_anomaly += 1
                else:
                    self.get_logger().info("Moving to ACCEPT bin (good)")
                    drop_high = self.DROP_BOX_POSITION_STATE_1
                    drop_low = self.DROP_BOX_POSITION_STATE_2
                    self.total_good += 1
                
                if not self._call_move_service(drop_high, velo=60.0, acc=180.0):
                    self.get_logger().error("Failed to reach drop box position 1")
                    break
                time.sleep(0.5)
                
                if not self._call_move_service(drop_low, velo=50.0, acc=150.0):
                    self.get_logger().error("Failed to reach drop box position 2")
                    break
                time.sleep(0.5)
                
                # 8. Release object
                self.get_logger().info("Releasing object")
                self._set_collision_sensitivity(3)
                self._call_gripper(850)
                time.sleep(1.5)
                
                # 9. Return to safe position
                if not self._call_move_service(drop_high, velo=100.0, acc=200.0):
                    self.get_logger().error("Failed to return from drop box")
                    break
                time.sleep(0.5)
                
                if not self._call_move_service(self.PARALLEL_POSITION, velo=60.0, acc=160.0):
                    self.get_logger().error("Failed to return to parallel")
                    break
                time.sleep(0.5)
                
                destination = "REJECT" if self.current_is_anomaly else "ACCEPT"
                self.get_logger().info(f"Successfully placed {obj_name} in {destination} bin")

            # Return to inspection position
            self.get_logger().info("Returning to inspection position")
            self._call_move_service(self.INSPECTION_POSITION, velo=60.0, acc=160.0)
            
            # Update statistics
            self.total_processed += 1
            
            self.get_logger().info(f"\n{'='*60}")
            self.get_logger().info(f"Grasp sequence completed!")
            self.get_logger().info(f"Statistics: Total={self.total_processed}, Good={self.total_good}, Anomaly={self.total_anomaly}")
            self.get_logger().info(f"{'='*60}\n")
            
        except Exception as e:
            self.get_logger().error(f"Exception during grasp sequence: {str(e)}")
            import traceback
            self.get_logger().error(traceback.format_exc())
        finally:
            self.is_robot_in_motion = False
            
            # Reset for next cycle
            self.current_is_anomaly = False
            self.anomaly_score = 0.0
            self.anomaly_result_received = False
            
            # ============ CONTINUOUS LOOP: Signal ready for next detection ============
            time.sleep(1.0)
            self._signal_ready_for_detection()

    def _call_move_service(self, position, velo=60.0, acc=100.0, retry_on_error=True):
        """Call move service with proper timeout handling"""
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
            f"Moving to: X={position[0]:.1f}, Y={position[1]:.1f}, Z={position[2]:.1f}mm | "
            f"R={math.degrees(position[3]):.1f}, P={math.degrees(position[4]):.1f}, Y={math.degrees(position[5]):.1f} | "
            f"v={velo:.1f}mm/s"
        )

        future = self.move_line_client.call_async(req)
        
        timeout_sec = 60.0
        start_time = time.time()
        
        while not future.done():
            if time.time() - start_time > timeout_sec:
                self.get_logger().error(f"Move service call timed out after {timeout_sec}s")
                return False
            time.sleep(0.1)
        
        if future.result() is not None:
            result = future.result()
            if result.ret == 0:
                self.get_logger().info(f"Move completed: {result.message}")
                return True
            else:
                self.get_logger().error(f"Move failed (code {result.ret}): {result.message}")
                if retry_on_error and result.ret in [1, 9, -9]:
                    self.get_logger().warn("Attempting error recovery...")
                    if self._clear_error_and_reset():
                        self.get_logger().info("Retrying move after error recovery...")
                        time.sleep(0.5)
                        return self._call_move_service(position, velo, acc, retry_on_error=False)
                return False
        else:
            self.get_logger().error('Move service call failed - no result')
            return False

    def _call_gripper(self, position):
        """Move xArm gripper to specified position"""
        self.get_logger().info(f"Gripper -> {position}")
        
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
                self.get_logger().error(f"Gripper move timed out after {timeout_sec}s")
                return False
            time.sleep(0.1)
        
        result = future.result()
        if result is not None:
            if result.ret == 0:
                self.get_logger().info(f"Gripper moved to {position}")
                return True
            else:
                self.get_logger().error(f"Gripper move failed (code {result.ret}): {result.message}")
                return False
        else:
            self.get_logger().error("Gripper service call failed - no result")
            return False

    def open_gripper(self, pos=850):
        """Open gripper to specified position"""
        return self._call_gripper(pos)

    def close_gripper(self, pos=0):
        """Close gripper to specified position"""
        return self._call_gripper(pos)


def main(args=None):
    rclpy.init(args=args)
    
    node = FoundationPoseGraspXarmApi()
    
    # Use MultiThreadedExecutor for concurrent callback execution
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