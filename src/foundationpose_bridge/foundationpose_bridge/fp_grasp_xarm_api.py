#!/usr/bin/env python3
"""
COMPLETE FIXED VERSION - fp_grasp_xarm_api.py
Fixed for xArm5 Cartesian constraints and workspace limits
"""

import rclpy
from rclpy.node import Node
import math
import tf2_geometry_msgs
from rclpy.duration import Duration
from rclpy.time import Time
from xarm_msgs.srv import GetFloat32List, MoveCartesian, SetInt16, SetFloat32, SetInt16ById
from std_msgs.msg import String
from geometry_msgs.msg import PoseStamped
from control_msgs.action import GripperCommand
from rclpy.action import ActionClient
import json
from collections import defaultdict
import time

class FoundationPoseGraspXarmApi(Node):
    def __init__(self):
        super().__init__('foundationpose_grasp_xarm_api')

        self.get_logger().info("Initializing XArm5 Grasp Planner...")

        # Object configurations - adjusted for xArm5
        self.OBJConfigs = {
            "crazyflie": {
                "x_offset": 0.0,
                "y_offset": 0.0,
                "Z": 100.0,          # Higher approach - crazyflie detected very low
                "GRASP": 300
            },
            "multimeter": {
                "x_offset": 0.0,
                "y_offset": 0.0,
                "Z": 100.0,          # Higher approach for safety
                "GRASP": 610
            },
            "hard_candy": {
                "x_offset": 0.0,
                "y_offset": 0.0,
                "Z": 80.0,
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
        self.time_out_duration = 10.0

        # Clients
        self.motion_ctrl_client = self.create_client(SetInt16ById, '/xarm/motion_enable')
        self.set_mode_client = self.create_client(SetInt16, '/xarm/set_mode')
        self.set_state_client = self.create_client(SetInt16, '/xarm/set_state')
        self.move_line_client = self.create_client(MoveCartesian, '/xarm/set_position')
        self.gripper_move_client = self.create_client(SetFloat32, '/xarm/set_gripper_position')
        self.gripper_config_client = self.create_client(SetFloat32, '/xarm/set_gripper_speed')
        self.gripper_action_client = ActionClient(self, GripperCommand, '/xarm_gripper/gripper_action')
        self.get_servo_angle_client = self.create_client(GetFloat32List, '/xarm/get_servo_angle')
        
        # Initialize robot
        self.get_logger().info("Setting up robot...")
        self.set_motion_ctrl_setup()
        self.set_robot_mode()
        self.set_robot_state()

        self.get_logger().info("Testing gripper...")
        self.close_gripper(200)
        time.sleep(1)
        self.open_gripper(850)
        time.sleep(1)

        # Timers
        self.check_timer = self.create_timer(1.0, self.check_timeout)

        # Move to starting positions
        self.get_logger().info("Moving to inspection position...")
        self.move_line(self.PARALLEL_POSITION, velo=60.0, acc=100.0)
        time.sleep(1)
        self.move_line(self.INSPECTION_POSITION, velo=60.0, acc=100.0)
        self.is_robot_in_motion = False
        time.sleep(2.0)

        # Subscriber
        self.detected_objects_sub = self.create_subscription(
            String,
            '/transformed_detected_objects',
            self.transformed_detObjects_callback,
            10
        )

        # Main loop timer
        self.main_timer = self.create_timer(1.0, self.main_callback)
        
        self.get_logger().info("XArm5 Grasp Planner ready!")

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
                self.get_logger().warn(
                    f"Object_{i} ({obj_in['Name']}) TOO FAR: {radius:.1f}mm > 650mm"
                )
                continue
                
            if radius < 100:
                self.get_logger().warn(
                    f"Object_{i} ({obj_in['Name']}) TOO CLOSE: {radius:.1f}mm < 100mm"
                )
                continue
            
            # Adjust Z validation - objects on table surface might be very low
            if z_mm < -10 or z_mm > 500:
                self.get_logger().warn(
                    f"Object_{i} ({obj_in['Name']}) Z={z_mm:.1f}mm out of range (-10 to 500mm)"
                )
                continue
            
            # If detected Z is very low (<20mm), use a minimum safe height
            if z_mm < 20:
                self.get_logger().warn(
                    f"Object_{i} ({obj_in['Name']}) detected at Z={z_mm:.1f}mm - "
                    f"adjusting to minimum safe Z=30mm"
                )
                z_mm = 30.0  # Use minimum safe approach height
            
            # Only process graspable objects
            if obj_in["Grasp"]:
                obj_out = f"Object_{counter + 1}"
                
                # ========== CRITICAL: xArm5 ORIENTATION FIX ==========
                # xArm5 can ONLY control [x, y, z, yaw] in Cartesian mode
                # Roll MUST be 180° (gripper down)
                # Pitch MUST be 0° (parallel to base)
                # Only Yaw can vary based on object orientation
                
                self.grspbl_dtObjs[obj_out] = {
                    "Name": obj_in["Name"],
                    "X": x_mm,
                    "Y": y_mm,
                    "Z": z_mm,
                    "Roll": math.radians(180.0),    # FIXED: Always 180° for xArm5
                    "Pitch": math.radians(0.0),     # FIXED: Always 0° for xArm5
                    "Yaw": math.radians(0.0)        # FIXED: Use 0° for simplicity
                    # Note: You can use obj_in["Yaw"] if you want to maintain orientation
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

    def set_motion_ctrl_setup(self, id=8, data=1):
        while not self.motion_ctrl_client.wait_for_service(timeout_sec=10.0):
            self.get_logger().info('Waiting for motion_ctrl service...')

        req = SetInt16ById.Request()
        req.id = id
        req.data = data

        future = self.motion_ctrl_client.call_async(req)
        rclpy.spin_until_future_complete(self, future)
        if future.result() is not None:
            self.get_logger().info(f"Motion ctrl: {future.result().message}")
        else:
            self.get_logger().error('Failed to call motion_ctrl service')
        time.sleep(0.5)

    def set_robot_mode(self, data=0):
        while not self.set_mode_client.wait_for_service(timeout_sec=5.0):
            self.get_logger().info('Waiting for set_mode service...')

        req = SetInt16.Request()
        req.data = data

        future = self.set_mode_client.call_async(req)
        rclpy.spin_until_future_complete(self, future)
        if future.result() is not None:
            self.get_logger().info(f"Robot mode: {future.result().message}")
        else:
            self.get_logger().error('Failed to call set_mode service')
        time.sleep(0.5)

    def set_robot_state(self, data=0):
        while not self.set_state_client.wait_for_service(timeout_sec=5.0):
            self.get_logger().info('Waiting for set_state service...')

        req = SetInt16.Request()
        req.data = data

        future = self.set_state_client.call_async(req)
        rclpy.spin_until_future_complete(self, future)
        if future.result() is not None:
            self.get_logger().info(f"Robot state: {future.result().message}")
        else:
            self.get_logger().error('Failed to call set_state service')
        time.sleep(0.5)

    def move_gripper(self, position, max_effort=0.0):
        goal_msg = GripperCommand.Goal()
        goal_msg.command.position = float(position)
        goal_msg.command.max_effort = max_effort

        self.gripper_action_client.wait_for_server()
        future = self.gripper_action_client.send_goal_async(goal_msg)
        rclpy.spin_until_future_complete(self, future)

        goal_handle = future.result()
        if not goal_handle.accepted:
            self.get_logger().error('Gripper goal rejected')
            return False

        result_future = goal_handle.get_result_async()
        rclpy.spin_until_future_complete(self, result_future)
        return True

    def open_gripper(self, pos=850):
        self.get_logger().info(f"Opening gripper → {pos}")
        return self.move_gripper(pos)

    def close_gripper(self, pos=200):
        self.get_logger().info(f"Closing gripper → {pos}")
        return self.move_gripper(pos)

    def move_line(self, position, velo=60.0, acc=100.0):
        """Move robot in Cartesian space"""
        # Ensure mode/state
        # self.set_robot_mode()
        # self.set_robot_state()

        # while not self.move_line_client.wait_for_service(timeout_sec=10.0):
        #     self.get_logger().info('Waiting for move_cartesian service...')

        req = MoveCartesian.Request()

        # position must be [x, y, z, roll, pitch, yaw]
        req.pose = [
            float(position[0]),
            float(position[1]),
            float(position[2]),
            float(position[3]),
            float(position[4]),
            float(position[5])
        ]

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
        rclpy.spin_until_future_complete(self, future)
        
        if future.result() is not None:
            result = future.result()
            if result.ret == 0:
                self.get_logger().info(f"✅ Move completed: {result.message}")
            else:
                self.get_logger().error(f"❌ Move failed (code {result.ret}): {result.message}")
                return False
        else:
            self.get_logger().error('❌ Move service call failed')
            return False
        
        return True

    def main_callback(self):
        if not self.ready_to_grasp:
            return
            
        self.is_robot_in_motion = True
        self.ready_to_grasp = False  # Prevent re-triggering
        
        self.get_logger().info(f"🚀 Starting grasp sequence for {self.num_objs_to_grasp} object(s)")
        
        try:
            for i in range(self.num_objs_to_grasp):
                obj_key = f"Object_{i+1}"
                obj_name = self.grspbl_dtObjs[obj_key]["Name"]
                
                self.get_logger().info(f"\n{'='*60}")
                self.get_logger().info(f"📦 Grasping {obj_key}: {obj_name}")
                self.get_logger().info(f"{'='*60}")
                
                # 1. Move to parallel/safe position
                if not self.move_line(self.PARALLEL_POSITION, velo=60.0, acc=100.0):
                    self.get_logger().error(f"Failed to reach parallel position")
                    break
                time.sleep(0.5)
                
                # 2. Calculate approach position (100mm above object)
                approach_pos = [
                    self.grspbl_dtObjs[obj_key]["X"] + self.OBJConfigs[obj_name]["x_offset"],
                    self.grspbl_dtObjs[obj_key]["Y"] + self.OBJConfigs[obj_name]["y_offset"],
                    self.OBJConfigs[obj_name]["Z"] + 100,  # 100mm above grasp height
                    self.grspbl_dtObjs[obj_key]["Roll"],   # 180°
                    self.grspbl_dtObjs[obj_key]["Pitch"],  # 0°
                    self.grspbl_dtObjs[obj_key]["Yaw"]     # 0°
                ]
                
                self.get_logger().info(f"Moving to approach position (100mm above grasp)")
                if not self.move_line(approach_pos, velo=80.0, acc=150.0):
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
                if not self.move_line(grasp_pos, velo=20.0, acc=100.0):
                    self.get_logger().error(f"Failed to reach grasp position")
                    break
                time.sleep(0.5)
                
                # 4. Close gripper
                self.close_gripper(self.OBJConfigs[obj_name]["GRASP"])
                time.sleep(1.5)
                
                # 5. Lift up
                self.get_logger().info(f"Lifting object")
                if not self.move_line(approach_pos, velo=50.0, acc=150.0):
                    self.get_logger().error(f"Failed to lift object")
                    break
                time.sleep(0.5)
                
                # 6. Return to parallel
                if not self.move_line(self.PARALLEL_POSITION, velo=100.0, acc=200.0):
                    self.get_logger().error(f"Failed to return to parallel")
                    break
                time.sleep(0.5)
                
                # 7. Move to drop box
                self.get_logger().info(f"Moving to drop box")
                if not self.move_line(self.DROP_BOX_POSITION_STATE_1, velo=100.0, acc=200.0):
                    self.get_logger().error(f"Failed to reach drop box position 1")
                    break
                time.sleep(0.5)
                
                if not self.move_line(self.DROP_BOX_POSITION_STATE_2, velo=50.0, acc=150.0):
                    self.get_logger().error(f"Failed to reach drop box position 2")
                    break
                time.sleep(0.5)
                
                # 8. Release object
                self.get_logger().info(f"Releasing object")
                self.open_gripper(850)
                time.sleep(1.5)
                
                # 9. Return to safe position
                if not self.move_line(self.DROP_BOX_POSITION_STATE_1, velo=100.0, acc=200.0):
                    self.get_logger().error(f"Failed to return from drop box")
                    break
                time.sleep(0.5)
                
                if not self.move_line(self.PARALLEL_POSITION, velo=100.0, acc=200.0):
                    self.get_logger().error(f"Failed to return to parallel")
                    break
                time.sleep(0.5)
                
                self.get_logger().info(f"✅ Successfully grasped and placed {obj_name}")

            # Return to inspection position
            self.get_logger().info(f"Returning to inspection position")
            self.move_line(self.INSPECTION_POSITION, velo=100.0, acc=200.0)
            
            self.get_logger().info(f"🎉 Grasp sequence completed!")
            
        except Exception as e:
            self.get_logger().error(f"Exception during grasp sequence: {str(e)}")
        finally:
            self.is_robot_in_motion = False

def main(args=None):
    rclpy.init(args=args)
    node = FoundationPoseGraspXarmApi()
    rclpy.spin(node)
    rclpy.shutdown()

if __name__ == "__main__":
    main()