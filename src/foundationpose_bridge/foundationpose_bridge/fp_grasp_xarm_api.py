#!/usr/bin/env python3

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
from rclpy.action import ActionClient
import json
from collections import defaultdict
import time

class FoundationPoseGraspXarmApi(Node):
    def __init__(self):
        super().__init__('foundationpose_grasp_xarm_api')

        self.get_logger().info("Initializing XArm Grasp Planner...")

        # Constants
        self.OBJConfigs = {"crazyflie": {"x_offset":45.0,"y_offset":0.0,"Z":45.0,"GRASP":300},\
                           "multimeter": {"x_offset":0.0,"y_offset":10.0,"Z":45.0,"GRASP":610},\
                           "hard_candy": {"x_offset":0.0,"y_offset":0.0,"Z":15.0,"GRASP":550.0},\
                           }

        self.INSPECTION_POSITION = [8.0, 0.0, 331.0, math.radians(180), math.radians(-30.9), 0]
        self.PARALLEL_POSITION = [472, 0, 360, math.radians(180), 0, 0]
        self.DROP_BOX_POSITION_STATE_1 = [17.4, -231.2, 426, math.radians(180), math.radians(-1), math.radians(-85.7)]
        self.DROP_BOX_POSITION_STATE_2 = [17.4, -231.2, 208, math.radians(180), math.radians(-1), math.radians(-85.7)]

        # Variables
        self.prev_seq_n_det_objs = 0
        self.number_of_detected_objects = 0
        self.transformed_detected_objects_to_base = defaultdict(dict)
        self.grspbl_dtObjs = defaultdict(dict)
        self.new_trnsfrd_dtObjs_rcvd = False
        self.ready_to_grasp = False
        self.is_robot_in_motion = False
        self.num_objs_to_grasp = 0
        self.last_msg_time = None
        self.time_out_duration = 5.0

        # Clients
        self.motion_ctrl_client = self.create_client(SetInt16ById, '/xarm/motion_enable')
        self.set_mode_client = self.create_client(SetInt16, '/xarm/set_mode')
        self.set_state_client = self.create_client(SetInt16, '/xarm/set_state')
        self.move_line_client = self.create_client(MoveCartesian, '/xarm/set_position')
        self.gripper_move_client = self.create_client(SetFloat32, '/xarm/set_gripper_position')
        self.gripper_config_client = self.create_client(SetFloat32, '/xarm/set_gripper_speed')
        self.gripper_action_client = ActionClient(self, GripperCommand, '/xarm_gripper/gripper_action')
        self.get_servo_angle_client = self.create_client(GetFloat32List, '/xarm/get_servo_angle')
        

        self.set_motion_ctrl_setup()
        self.set_robot_mode()
        self.set_robot_state()

        self.get_logger().info("XArm controller initialized")

        self.close_gripper(200)
        time.sleep(1)
        self.open_gripper(850)
        time.sleep(1)

        # Timer for check_timeout
        self.check_timer = self.create_timer(1.0, self.check_timeout)

        self.move_line(self.PARALLEL_POSITION)
        time.sleep(1)
        self.move_line(self.INSPECTION_POSITION)
        self.is_robot_in_motion = False
        time.sleep(5.0)

        # Subscriber
        self.detected_objects_sub = self.create_subscription(
            PoseStamped,
            '/transformed_detected_objects',
            self.transformed_detObjects_callback,
            10
        )

        # Timer for main loop (10 Hz)
        self.main_timer = self.create_timer(0.1, self.main_callback)

    def check_timeout(self):
        if self.last_msg_time is None:
            self.get_logger().warn("No objects detected yet by FoundationPose")
            return

        if not self.is_robot_in_motion:
            time_since_last_msg = (self.get_clock().now() - self.last_msg_time).to_sec()
            if time_since_last_msg > self.time_out_duration:
                self.number_of_detected_objects = 0
                self.new_trnsfrd_dtObjs_rcvd = False
                self.prev_seq_n_det_objs = 0
                self.transformed_detected_objects_to_base = defaultdict(dict)
                self.grspbl_dtObjs = defaultdict(dict)
                self.ready_to_grasp = False
                self.num_objs_to_grasp = 0
                self.get_logger().warn(f"No objects detected for {time_since_last_msg:.1f} seconds. FoundationPose cannot detect objects.")
        elif self.is_robot_in_motion:
            self.get_logger().info("Robot is in motion.")

    def transformed_detObjects_callback(self, msg):
        """Callback function to receive the Transfered Detected Objects the topic"""
        if not self.is_robot_in_motion:
            self.last_msg_time = self.get_clock().now()
            transformed_detected_objects_to_base = json.loads(msg.data)
            self.number_of_detected_objects = len(transformed_detected_objects_to_base)

            if self.number_of_detected_objects != self.prev_seq_n_det_objs:
                self.new_trnsfrd_dtObjs_rcvd = True
                self.get_logger().info(f"Received {self.number_of_detected_objects} Objects in frame.")
                self.prev_seq_n_det_objs = self.number_of_detected_objects

                self.grspbl_dtObjs = {
                    f"Object_{i}": {
                        "Name": None,
                        "X": 0.0, "Y": 0.0, "Z": 0.0,
                        "Roll": 0.0, "Pitch": 0.0, "Yaw": 0.0
                    }
                    for i in range(1, self.number_of_detected_objects + 1)
                }

            else:
                if self.new_trnsfrd_dtObjs_rcvd:
                    counter = 0
                    self.num_objs_to_grasp = 0
                    for i in range(self.number_of_detected_objects):
                        if transformed_detected_objects_to_base[f"Object_{i+1}"]["Grasp"]:
                            self.grspbl_dtObjs[f"Object_{counter+1}"]["Name"] = transformed_detected_objects_to_base[f"Object_{i+1}"]["Name"]
                            self.grspbl_dtObjs[f"Object_{counter+1}"]["X"] = transformed_detected_objects_to_base[f"Object_{i+1}"]["X"] * 1000
                            self.grspbl_dtObjs[f"Object_{counter+1}"]["Y"] = transformed_detected_objects_to_base[f"Object_{i+1}"]["Y"] * 1000
                            self.grspbl_dtObjs[f"Object_{counter+1}"]["Z"] = transformed_detected_objects_to_base[f"Object_{i+1}"]["Z"] * 1000

                            self.grspbl_dtObjs[f"Object_{counter+1}"]["Roll"] = math.radians(transformed_detected_objects_to_base[f"Object_{i+1}"]["Roll"])
                            self.grspbl_dtObjs[f"Object_{counter+1}"]["Pitch"] = math.radians(transformed_detected_objects_to_base[f"Object_{i+1}"]["Pitch"])
                            self.grspbl_dtObjs[f"Object_{counter+1}"]["Yaw"] = math.radians(transformed_detected_objects_to_base[f"Object_{i+1}"]["Yaw"])

                            self.get_logger().info(f"Object_{str(counter+1)}: {self.grspbl_dtObjs['Object_'+str(counter+1)]}")
                            self.ready_to_grasp = True
                            counter += 1
                            self.num_objs_to_grasp += 1
                            break  # comment this line if you want continous grasping
                        else:
                            self.get_logger().info(f'Object_{str(i+1)}: {transformed_detected_objects_to_base["Object_"+str(i+1)]["Name"]} Cannot be grasped.')

                    self.new_trnsfrd_dtObjs_rcvd = False

    def set_motion_ctrl_setup(self, id=8, data=1):
        while not self.motion_ctrl_client.wait_for_service(timeout_sec=1.0):
            self.get_logger().info('motion_ctrl service not available, waiting again...')

        req = SetInt16ById.Request()
        req.id = id
        req.data = data

        future = self.motion_ctrl_client.call_async(req)
        rclpy.spin_until_future_complete(self, future)
        if future.result() is not None:
            self.get_logger().info(future.result().message)
        else:
            self.get_logger().error('Failed to call motion_ctrl service')
        time.sleep(1.0)

    def set_robot_mode(self, data=0):
        while not self.set_mode_client.wait_for_service(timeout_sec=1.0):
            self.get_logger().info('set_mode service not available, waiting again...')

        req = SetInt16.Request()
        req.data = data

        future = self.set_mode_client.call_async(req)
        rclpy.spin_until_future_complete(self, future)
        if future.result() is not None:
            self.get_logger().info(future.result().message)
        else:
            self.get_logger().error('Failed to call set_mode service')
        time.sleep(1.0)

    def set_robot_state(self, data=0):
        while not self.set_state_client.wait_for_service(timeout_sec=1.0):
            self.get_logger().info('set_state service not available, waiting again...')

        req = SetInt16.Request()
        req.data = data

        future = self.set_state_client.call_async(req)
        rclpy.spin_until_future_complete(self, future)
        if future.result() is not None:
            self.get_logger().info(future.result().message)
        else:
            self.get_logger().error('Failed to call set_state service')
        time.sleep(1.0)


    def configure_gripper(self):
        while not self.gripper_config_client.wait_for_service(timeout_sec=1.0):
            self.get_logger().info('gripper_config service not available, waiting again...')

        req = SetFloat32.Request()
        req.data = 3000.0

        future = self.gripper_config_client.call_async(req)
        rclpy.spin_until_future_complete(self, future)
        if future.result() is not None:
            if future.result().ret == 0:
                self.get_logger().info("Gripper configured successfully")
            else:
                self.get_logger().warn(f"Gripper configuration returned status: {future.result().ret}")
                self.handle_gripper_error(future.result().ret)
        else:
            self.get_logger().error('Failed to call gripper_config service')
        time.sleep(1.0)

    def handle_gripper_error(self, error_code):
        if error_code == 22:
            self.get_logger().info("Attempting to recover from mode error...")
            self.set_robot_mode()
            self.set_robot_state()
            # Retry
            req = SetFloat32.Request()
            req.data = 3000.0
            future = self.gripper_config_client.call_async(req)
            rclpy.spin_until_future_complete(self, future)
            if future.result() is not None and future.result().ret == 0:
                self.get_logger().info("Gripper recovery successful")
            else:
                self.get_logger().error(f"Gripper recovery failed with status: {future.result().ret if future.result() else 'None'}")
            time.sleep(1.0)

    def move_gripper(self, position, max_effort=0.0):
        goal_msg = GripperCommand.Goal()
        goal_msg.command.position = float(position)   # target opening
        goal_msg.command.max_effort = max_effort      # optional force limit

        self.gripper_action_client.wait_for_server()
        future = self.gripper_action_client.send_goal_async(goal_msg)
        rclpy.spin_until_future_complete(self, future)

        goal_handle = future.result()
        if not goal_handle.accepted:
            self.get_logger().error('Gripper goal rejected')
            return

        result_future = goal_handle.get_result_async()
        rclpy.spin_until_future_complete(self, result_future)
        result = result_future.result().result
        self.get_logger().info(f"Gripper action result: {result}")
        return result


    def open_gripper(self, pos=850):
        return self.move_gripper(pos)

    def close_gripper(self, pos=0):
        return self.move_gripper(pos)



    def move_line(self, position, velo=60.0, acc=100.0):
        # Ensure robot mode/state are set before motion
        self.set_robot_mode()
        self.set_robot_state()

        while not self.move_line_client.wait_for_service(timeout_sec=1.0):
            self.get_logger().info('move_cartesian service not available, waiting again...')

        req = MoveCartesian.Request()
        req.pose = [float(p) for p in position]   # [x, y, z, roll, pitch, yaw]
        req.speed = float(velo)                   # mm/s
        req.acc = float(acc)                      # mm/s^2
        req.mvtime = 0.0                          # optional, leave 0
        req.wait = True                           # block until done
        req.timeout = -1.0                        # no timeout
        req.radius = -1.0                         # no blending
        req.is_tool_coord = False                 # Cartesian in base frame
        req.relative = False                      # absolute motion
        req.motion_type = 0                       # default linear planning

        future = self.move_line_client.call_async(req)
        rclpy.spin_until_future_complete(self, future)
        if future.result() is not None:
            self.get_logger().info(future.result().message)
        else:
            self.get_logger().error('Failed to call move_cartesian service')


    def main_callback(self):
        if self.ready_to_grasp:
            self.is_robot_in_motion = True
            for i in range(self.num_objs_to_grasp):
                self.move_line(self.PARALLEL_POSITION)
                self.move_line([self.grspbl_dtObjs[f"Object_{i+1}"]["X"] + self.OBJConfigs[self.grspbl_dtObjs[f"Object_{i+1}"]["Name"]]["x_offset"],
                                self.grspbl_dtObjs[f"Object_{i+1}"]["Y"] + self.OBJConfigs[self.grspbl_dtObjs[f"Object_{i+1}"]["Name"]]["y_offset"],
                                self.OBJConfigs[self.grspbl_dtObjs[f"Object_{i+1}"]["Name"]]["Z"] + 60,
                                self.grspbl_dtObjs[f"Object_{i+1}"]["Roll"], self.grspbl_dtObjs[f"Object_{i+1}"]["Pitch"], self.grspbl_dtObjs[f"Object_{i+1}"]["Yaw"]])

                self.move_line([self.grspbl_dtObjs[f"Object_{i+1}"]["X"] + self.OBJConfigs[self.grspbl_dtObjs[f"Object_{i+1}"]["Name"]]["x_offset"],
                                self.grspbl_dtObjs[f"Object_{i+1}"]["Y"] + self.OBJConfigs[self.grspbl_dtObjs[f"Object_{i+1}"]["Name"]]["y_offset"],
                                self.OBJConfigs[self.grspbl_dtObjs[f"Object_{i+1}"]["Name"]]["Z"],
                                self.grspbl_dtObjs[f"Object_{i+1}"]["Roll"], self.grspbl_dtObjs[f"Object_{i+1}"]["Pitch"], self.grspbl_dtObjs[f"Object_{i+1}"]["Yaw"]], velo=16, acc=100)

                self.close_gripper(self.OBJConfigs[self.grspbl_dtObjs[f"Object_{i+1}"]["Name"]]["GRASP"])
                self.move_line(self.PARALLEL_POSITION)
                self.move_line(self.DROP_BOX_POSITION_STATE_1)
                self.move_line(self.DROP_BOX_POSITION_STATE_2)
                self.open_gripper(850)
                self.move_line(self.DROP_BOX_POSITION_STATE_1)
                self.move_line(self.PARALLEL_POSITION)

            self.move_line(self.INSPECTION_POSITION)
            self.ready_to_grasp = False
            self.is_robot_in_motion = False

def main(args=None):
    rclpy.init(args=args)
    node = FoundationPoseGraspXarmApi()
    rclpy.spin(node)
    rclpy.shutdown()

if __name__ == "__main__":
    main()