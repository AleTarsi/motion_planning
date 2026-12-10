import rclpy
from rclpy.node import Node

from std_srvs.srv import Trigger, Empty
from motion_interfaces.srv import ExecutePlan
from motion_interfaces.srv import PlanToPose
from motion_interfaces.srv import PlanToPoses
from motion_interfaces.srv import PlanJogAlongAxis
from motion_interfaces.srv import PlanToTransCartesian
from motion_interfaces.srv import PlanToJointTarget
from motion_interfaces.srv import PilzPlanToPoses
from motion_interfaces.srv import PilzExecutePlan
from motion_interfaces.srv import ExecuteTraj

from geometry_msgs.msg import Transform
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint

import time
import numpy as np


class RobotAbstract(Node):
    def __init__(self, robot_id: str, wait_for_services: bool = True):
        
        super().__init__('robot_abstract')

        # OMPL Services
        self.plan_to_pose_client                = self.create_client(PlanToPose, '/motion_planning/ompl/plan_to_pose')
        self.plan_jog_along_axis_client         = self.create_client(PlanJogAlongAxis, '/motion_planning/ompl/plan_jog_along_axis')
        self.plan_to_trans_cartesian_client     = self.create_client(PlanToTransCartesian, '/motion_planning/ompl/plan_to_trans_cartesian')
        self.plan_to_joint_target_client        = self.create_client(PlanToJointTarget, '/motion_planning/ompl/plan_to_joint_target')
        self.plan_to_poses_cart_approach_client = self.create_client(PlanToPoses, '/motion_planning/ompl/plan_to_poses_cart_approach')
        # Pilz Services
        self.plan_to_poses_client               = self.create_client(PilzPlanToPoses, '/motion_planning/pilz/plan_to_poses')
        self.pilz_execution_client              = self.create_client(PilzExecutePlan, '/motion_planning/pilz/execute')
        # Crisp Services
        self.crisp_execution_client             = self.create_client(ExecuteTraj, '/motion_planning/crisp/execute')
        
        self.execute_client                     = self.create_client(ExecuteTraj, '/motion_planning/ompl/execute')

        self.srv_list = [
                        self.plan_to_pose_client,
                        self.plan_jog_along_axis_client,
                        self.plan_to_trans_cartesian_client,
                        self.plan_to_joint_target_client,
                        self.plan_to_poses_cart_approach_client,
                        self.execute_client
                        ]

        for srv in self.srv_list:
            if wait_for_services:
                while not srv.wait_for_service(timeout_sec=1.0):
                    self.get_logger().info(f'Service {srv.srv_name} not available, waiting...')

        if robot_id not in ["fer", "fr3"]:
            raise ValueError(f"Unsupported robot_id '{robot_id}': should be fer or fr3")
        
        self.robot_id = robot_id

        self.gripper_width = 0
        
        
    ##### OMPL METHODS #####
    
    def plan_to_pose(self, frame, transform, wait_future_complete=True):
        
        plan_request = PlanToPose.Request()

        plan_request.tf_stamped.header.frame_id = frame
        plan_request.tf_stamped.child_frame_id = "plan_to_pose_target"
        plan_request.tf_stamped.transform = transform
        
        future = self.plan_to_pose_client.call_async(plan_request)
        if wait_future_complete:
            rclpy.spin_until_future_complete(self, future)
        
        result = future.result()
        return result

    
    def plan_along_axis(self, axis, distance, speed_scaling_factor=1.0, disable_collision=False, wait_future_complete=True):
        plan_request = PlanJogAlongAxis.Request()
        plan_request.axis = axis
        plan_request.distance = distance
        plan_request.speed_scaling_factor = speed_scaling_factor
        plan_request.disable_collision = disable_collision

        future = self.plan_jog_along_axis_client.call_async(plan_request)
        if wait_future_complete:
            rclpy.spin_until_future_complete(self, future)

        return future.result()
    
    def plan_to_trans_cartesian(self, trans, frame_id=None, disable_collision=False, wait_future_complete=True):
        plan_request = PlanToTransCartesian.Request()
        plan_request.disable_collision = disable_collision

        plan_request.tf_stamped.header.stamp = self.get_clock().now().to_msg()
        plan_request.tf_stamped.header.frame_id = frame_id
        plan_request.tf_stamped.child_frame_id = "plan_to_trans_cart_target"
        
        plan_request.tf_stamped.transform.translation.x = trans[0]
        plan_request.tf_stamped.transform.translation.y = trans[1]
        plan_request.tf_stamped.transform.translation.z = trans[2]

        future = self.plan_to_trans_cartesian_client.call_async(plan_request)
        if wait_future_complete:
            rclpy.spin_until_future_complete(self, future)

        return future.result()

    def plan_to_poses_cart_approach(self, frames, transforms_stamped, wait_future_complete=True):
        
        plan_request = PlanToPoses.Request()
        
        for tf in transforms_stamped:
            plan_request.tfs_stamped.append(tf)
            plan_request.tfs_stamped[-1].header.frame_id = frames
            plan_request.tfs_stamped[-1].child_frame_id = "plan_to_poses_cart_approach_target"
        
        future = self.plan_to_poses_cart_approach_client.call_async(plan_request)
        if wait_future_complete:
            rclpy.spin_until_future_complete(self, future)
        
        result = future.result()

        return result
      
    def plan_to_joint_target(self, joint_names, joint_target, wait_future_complete=True):
        request = PlanToJointTarget.Request()
        request.joint_names = joint_names
        request.joint_values = joint_target
        
        future = self.plan_to_joint_target_client.call_async(request)
        if wait_future_complete:
            rclpy.spin_until_future_complete(self, future)
        
        return future.result()
    
    def execute_plan(self, trajectories: list = [], wait_for_future = True):
        request = ExecuteTraj.Request()
        
        if type(trajectories) is not list:
            trajectories = [trajectories]
            
        request.trajectories = trajectories
        future = self.execute_client.call_async(request)
        
        if wait_for_future:
            rclpy.spin_until_future_complete(self, future)
            self.get_logger().info('Executed plan')

        return future.result()
    
    
    ##### PILZ METHODS #####
    
    def plan_to_poses(self, target_poses, start_state=None, planner_id = "PTP", execute=False, wait_future_complete=True):
        req = PilzPlanToPoses.Request()
        if not isinstance(target_poses, list):
            target_poses = [target_poses]
        req.target_poses = target_poses
        req.start_state = start_state if start_state is not None else req.start_state
        req.planner_id = planner_id
        req.execute = execute
        
        future = self.plan_to_poses_client.call_async(req)
        if wait_future_complete:
            rclpy.spin_until_future_complete(self, future)
        
        result = future.result()
        return result
    
    def pilz_plan_execution(self, trajectories: list, wait_for_future = True):
        request = PilzExecutePlan.Request()
        
        if type(trajectories) is not list:
            trajectories = [trajectories]
            
        request.trajectories = trajectories

        future = self.pilz_execution_client.call_async(request)
        
        if wait_for_future:
            rclpy.spin_until_future_complete(self, future)
            self.get_logger().info('Executed Pilz plan')

        return future.result()
    
    
    ##### CRISP METHODS #####
    def crisp_traj_execution(self, trajectories: list, wait_for_future = True):
        request = ExecuteTraj.Request()
        
        if type(trajectories) is not list:
            trajectories = [trajectories]
            
        request.trajectories = trajectories

        future = self.crisp_execution_client.call_async(request)
        
        if wait_for_future:
            rclpy.spin_until_future_complete(self, future)
            self.get_logger().info('Executed Traj. w/ crisp')

        return future.result()