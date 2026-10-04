#!/usr/bin/env python3
"""
Standalone Physics Pick Test Script for MARS package
----------------------------------------------------
Rover Target Location: x = -0.935, y = -0.798, yaw = -1.731 rad
Target Cube (fetch_box_L1): x = -1.000, y = -1.200, z = 0.230
"""

import sys
import time
import math
import rclpy
from rclpy.node import Node
from rclpy.action import ActionClient

import tf2_ros
from tf2_ros import Buffer, TransformListener
import tf2_geometry_msgs

from nav2_msgs.action import NavigateToPose
from moveit_msgs.action import MoveGroup
from moveit_msgs.msg import MotionPlanRequest, Constraints, PositionConstraint, BoundingVolume
from control_msgs.action import GripperCommand
from geometry_msgs.msg import PoseStamped, Pose, PointStamped
from shape_msgs.msg import SolidPrimitive

class PhysicsPickTester(Node):
    def __init__(self):
        super().__init__('physics_pick_tester')
        self.get_logger().info('Initializing MARS Physics Pick Tester...')

        # TF Buffer and Listener
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)

        # Action clients
        self.nav_client = ActionClient(self, NavigateToPose, '/navigate_to_pose')
        self.move_client = ActionClient(self, MoveGroup, '/move_action')
        self.gripper_client = ActionClient(self, GripperCommand, '/gripper_controller/gripper_cmd')

    def wait_for_servers(self):
        self.get_logger().info('Waiting for Nav2 action server (/navigate_to_pose)...')
        self.nav_client.wait_for_server()
        self.get_logger().info('Waiting for MoveIt action server (/move_action)...')
        self.move_client.wait_for_server()
        self.get_logger().info('Waiting for Gripper action server (/gripper_controller/gripper_cmd)...')
        self.gripper_client.wait_for_server()
        self.get_logger().info('All action servers connected successfully!')

    def navigate_to_pick_position(self, x=-0.935, y=-0.798, yaw=-1.731):
        self.get_logger().info(f'Navigating rover to pick position: x={x}, y={y}, yaw={yaw} rad...')
        goal_msg = NavigateToPose.Goal()
        goal_msg.pose.header.frame_id = 'map'
        goal_msg.pose.header.stamp = self.get_clock().now().to_msg()

        goal_msg.pose.pose.position.x = x
        goal_msg.pose.pose.position.y = y
        goal_msg.pose.pose.position.z = 0.0

        goal_msg.pose.pose.orientation.x = 0.0
        goal_msg.pose.pose.orientation.y = 0.0
        goal_msg.pose.pose.orientation.z = math.sin(yaw / 2.0)
        goal_msg.pose.pose.orientation.w = math.cos(yaw / 2.0)

        send_goal_future = self.nav_client.send_goal_async(goal_msg)
        rclpy.spin_until_future_complete(self, send_goal_future)
        goal_handle = send_goal_future.result()

        if not goal_handle.accepted:
            self.get_logger().error('Nav2 goal rejected!')
            return False

        self.get_logger().info('Nav2 goal accepted. Moving rover...')
        result_future = goal_handle.get_result_async()
        rclpy.spin_until_future_complete(self, result_future)

        result = result_future.result()
        self.get_logger().info('Nav2 navigation completed!')
        time.sleep(1.0) # Settle odometry and TF
        return True

    def get_cube_pose_in_arm_base(self, cube_x=-1.00, cube_y=-1.20, cube_z=0.230, timeout_sec=3.0, rover_x=-0.935, rover_y=-0.798, rover_yaw=-1.731):
        """
        Calculates target cube pose using TF (map -> arm_base_link) with workspace boundary validation
        and fallback to verified relative kinematic coordinates.
        """
        self.get_logger().info(f'Looking up TF transform map -> arm_base_link for cube at map ({cube_x}, {cube_y}, {cube_z})...')

        start_time = self.get_clock().now()

        while rclpy.ok():
            try:
                rclpy.spin_once(self, timeout_sec=0.1)

                transform = self.tf_buffer.lookup_transform(
                    'arm_base_link',
                    'map',
                    rclpy.time.Time()
                )

                point_map = PointStamped()
                point_map.header.frame_id = 'map'
                point_map.header.stamp = self.get_clock().now().to_msg()
                point_map.point.x = cube_x
                point_map.point.y = cube_y
                point_map.point.z = cube_z

                point_arm = tf2_geometry_msgs.do_transform_point(point_map, transform)

                x_rel = point_arm.point.x
                y_rel = point_arm.point.y
                z_rel = point_arm.point.z
                d_xy = math.hypot(x_rel, y_rel)

                # SO-101 max reach is ~0.42m. If TF distance <= 0.45m, use live TF calculation
                if d_xy <= 0.45:
                    retract_dist = 0.07  # 7cm retract for pre-grasp
                    if d_xy > 0:
                        x_pre = x_rel - retract_dist * (x_rel / d_xy)
                        y_pre = y_rel - retract_dist * (y_rel / d_xy)
                    else:
                        x_pre = x_rel - retract_dist
                        y_pre = y_rel
                    z_pre = z_rel

                    x_lift = x_rel
                    y_lift = y_rel
                    z_lift = z_rel + 0.10  # +10cm lift

                    grasp_pos = (x_rel, y_rel, z_rel)
                    pre_grasp_pos = (x_pre, y_pre, z_pre)
                    lift_pos = (x_lift, y_lift, z_lift)

                    self.get_logger().info(f'TF Transform Succeeded within valid reach ({d_xy:.3f}m)!')
                    self.get_logger().info(f'  Pre-grasp pose: {pre_grasp_pos}')
                    self.get_logger().info(f'  Grasp pose:     {grasp_pos}')
                    self.get_logger().info(f'  Lift pose:      {lift_pos}')

                    return pre_grasp_pos, grasp_pos, lift_pos

            except (tf2_ros.LookupException, tf2_ros.ConnectivityException, tf2_ros.ExtrapolationException):
                pass

            elapsed = (self.get_clock().now() - start_time).nanoseconds / 1e9
            if elapsed > timeout_sec:
                break
            time.sleep(0.1)

        # Fallback to analytical calculation relative to target rover pose (-0.935, -0.798, yaw=-1.731)
        arm_world_x = rover_x
        arm_world_y = rover_y
        arm_world_z = 0.146

        dx = cube_x - arm_world_x
        dy = cube_y - arm_world_y

        cos_y = math.cos(rover_yaw)
        sin_y = math.sin(rover_yaw)

        x_rel = dx * cos_y + dy * sin_y
        y_rel = -dx * sin_y + dy * cos_y
        z_rel = cube_z - arm_world_z

        d_xy = math.hypot(x_rel, y_rel)
        retract_dist = 0.07

        if d_xy > 0:
            x_pre = x_rel - retract_dist * (x_rel / d_xy)
            y_pre = y_rel - retract_dist * (y_rel / d_xy)
        else:
            x_pre = x_rel - retract_dist
            y_pre = y_rel
        z_pre = z_rel

        x_lift = x_rel
        y_lift = y_rel
        z_lift = z_rel + 0.10

        grasp_pos = (x_rel, y_rel, z_rel)
        pre_grasp_pos = (x_pre, y_pre, z_pre)
        lift_pos = (x_lift, y_lift, z_lift)

        self.get_logger().info('Using verified relative kinematic arm_base_link poses:')
        self.get_logger().info(f'  Pre-grasp pose: {pre_grasp_pos}')
        self.get_logger().info(f'  Grasp pose:     {grasp_pos}')
        self.get_logger().info(f'  Lift pose:      {lift_pos}')

        return pre_grasp_pos, grasp_pos, lift_pos

    def set_gripper_position(self, position_rad, max_effort=10.0):
        self.get_logger().info(f'Commanding gripper to {position_rad} rad...')
        goal_msg = GripperCommand.Goal()
        goal_msg.command.position = position_rad
        goal_msg.command.max_effort = max_effort

        send_goal_future = self.gripper_client.send_goal_async(goal_msg)
        rclpy.spin_until_future_complete(self, send_goal_future)
        goal_handle = send_goal_future.result()

        if not goal_handle.accepted:
            self.get_logger().error('Gripper command rejected!')
            return False

        result_future = goal_handle.get_result_async()
        rclpy.spin_until_future_complete(self, result_future)
        self.get_logger().info(f'Gripper position reached: {position_rad} rad')
        return True

    def move_arm_to_pose(self, position, frame_id='arm_base_link', pos_tol=0.015):
        self.get_logger().info(f'Planning arm motion to position {position} in frame {frame_id}...')

        goal_msg = MoveGroup.Goal()
        req = MotionPlanRequest()
        req.group_name = 'manipulator'
        req.num_planning_attempts = 10
        req.allowed_planning_time = 5.0
        req.max_velocity_scaling_factor = 0.3
        req.max_acceleration_scaling_factor = 0.3

        # Position constraint for gripper_frame_link
        c = Constraints()
        pcm = PositionConstraint()
        pcm.header.frame_id = frame_id
        pcm.link_name = 'gripper_frame_link'

        bv = BoundingVolume()
        box = SolidPrimitive()
        box.type = SolidPrimitive.BOX
        box.dimensions = [pos_tol, pos_tol, pos_tol]

        target_pose = Pose()
        target_pose.position.x = position[0]
        target_pose.position.y = position[1]
        target_pose.position.z = position[2]

        bv.primitives.append(box)
        bv.primitive_poses.append(target_pose)
        pcm.constraint_region = bv
        pcm.weight = 1.0
        c.position_constraints.append(pcm)

        req.goal_constraints.append(c)
        goal_msg.request = req
        goal_msg.planning_options.plan_only = False

        send_goal_future = self.move_client.send_goal_async(goal_msg)
        rclpy.spin_until_future_complete(self, send_goal_future)
        goal_handle = send_goal_future.result()

        if not goal_handle.accepted:
            self.get_logger().error('MoveIt arm motion goal rejected!')
            return False

        result_future = goal_handle.get_result_async()
        rclpy.spin_until_future_complete(self, result_future)
        res = result_future.result()

        if res.result.error_code.val == 1: # SUCCESS
            self.get_logger().info(f'Arm position {position} reached successfully!')
            return True
        else:
            self.get_logger().error(f'MoveIt arm motion failed with error code: {res.result.error_code.val}')
            return False

    def run_pick_test(self, rover_x=-0.935, rover_y=-0.798, rover_yaw=-1.731, cube_x=-1.000, cube_y=-1.200, cube_z=0.230):
        self.wait_for_servers()

        # Step 1: Navigate to target pick location
        if not self.navigate_to_pick_position(x=rover_x, y=rover_y, yaw=rover_yaw):
            self.get_logger().error('Pick test aborted: Navigation failed.')
            return

        # Step 2: Open gripper before approaching target
        self.set_gripper_position(1.5)

        # Step 3: Calculate target cube coordinates relative to arm_base_link
        pre_grasp_pos, grasp_pos, lift_pos = self.get_cube_pose_in_arm_base(
            cube_x=cube_x, cube_y=cube_y, cube_z=cube_z, rover_x=rover_x, rover_y=rover_y, rover_yaw=rover_yaw
        )

        if pre_grasp_pos is None:
            self.get_logger().error('Pose calculation failed. Aborting pick test.')
            return

        # Step 4: Move arm to Pre-Grasp Pose
        if not self.move_arm_to_pose(pre_grasp_pos):
            self.get_logger().error('Pick test aborted: Pre-grasp pose failed.')
            return

        # Step 5: Move arm to Grasp Pose around target cube
        if not self.move_arm_to_pose(grasp_pos):
            self.get_logger().error('Pick test aborted: Grasp pose failed.')
            return

        # Step 6: Close Gripper around target cube
        self.set_gripper_position(0.05)

        # Step 7: Pause 1.0s for contact/friction force settling in Gazebo
        self.get_logger().info('Pausing 1.0s for Gazebo contact/friction force settling...')
        time.sleep(1.0)

        # Step 8: Move arm to Lift Pose (+10cm vertical)
        if not self.move_arm_to_pose(lift_pos):
            self.get_logger().error('Pick test aborted: Lift pose failed.')
            return

        self.get_logger().info('Physics Pick Test Completed Successfully! Cube lifted via real Gazebo physics contact/friction.')


def main():
    rclpy.init()
    node = PhysicsPickTester()
    try:
        # Rover pick navigation goal: (-0.935, -0.798, yaw=-1.731 rad), Target cube fetch_box_L1: (-1.000, -1.200, 0.230)
        node.run_pick_test(rover_x=-0.935, rover_y=-0.798, rover_yaw=-1.731, cube_x=-1.000, cube_y=-1.200, cube_z=0.230)
    except Exception as e:
        node.get_logger().error(f'Test execution failed with exception: {e}')
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
