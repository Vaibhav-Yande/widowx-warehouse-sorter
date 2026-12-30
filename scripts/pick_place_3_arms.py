#!/usr/bin/env python3
import time
import rclpy
from rclpy.node import Node
from rclpy.action import ActionClient
from control_msgs.action import FollowJointTrajectory, GripperCommand
from trajectory_msgs.msg import JointTrajectoryPoint
from builtin_interfaces.msg import Duration

ARM_JOINTS = ['waist', 'shoulder', 'elbow', 'forearm_roll', 'wrist_angle', 'wrist_rotate']

# Waypoints: [waist, shoulder, elbow, forearm_roll, wrist_angle, wrist_rotate]
# waist = 1.57 points toward the conveyor belt (+Y = 0.35)
# waist = 3.14 points toward the sorting bins (-X side of each arm)
HOME       = [1.57, -1.0,  1.0,  0.0,  0.0, 0.0]
PRE_PICK   = [1.57, -0.35, 0.45, 0.0,  1.1, 0.0]
PICK       = [1.57,  0.12, 0.50, 0.0,  0.95, 0.0]
LIFT       = [1.57, -0.45, 0.40, 0.0,  1.05, 0.0]
PRE_PLACE  = [3.14, -0.35, 0.45, 0.0,  1.1, 0.0]
PLACE      = [3.14,  0.05, 0.50, 0.0,  0.95, 0.0]

GRIP_OPEN  = 0.037
GRIP_CLOSE = 0.012

class MultiArmPickPlace(Node):
    def __init__(self, arms):
        super().__init__('multi_arm_pick_place')
        self.arms = arms
        self.arm_clients = {}
        self.gripper_clients = {}

        for name in self.arms:
            self.arm_clients[name] = ActionClient(
                self, FollowJointTrajectory, f'/{name}/arm_controller/follow_joint_trajectory'
            )
            self.gripper_clients[name] = ActionClient(
                self, GripperCommand, f'/{name}/gripper_controller/gripper_cmd'
            )

    def wait_for_servers(self):
        for name in self.arms:
            self.get_logger().info(f'Waiting for /{name} action servers...')
            self.arm_clients[name].wait_for_server()
            self.gripper_clients[name].wait_for_server()
        self.get_logger().info('All 3 arms are ready.')

    def send_arm_pose(self, positions, duration_sec=2.0):
        futures = []
        for name in self.arms:
            goal = FollowJointTrajectory.Goal()
            goal.trajectory.joint_names = ARM_JOINTS
            pt = JointTrajectoryPoint()
            pt.positions = [float(p) for p in positions]
            pt.time_from_start = Duration(sec=int(duration_sec), nanosec=int((duration_sec % 1) * 1e9))
            goal.trajectory.points.append(pt)
            futures.append(self.arm_clients[name].send_goal_async(goal))
        for f in futures:
            rclpy.spin_until_future_complete(self, f)
        time.sleep(duration_sec + 0.5)

    def send_gripper(self, position, max_effort=15.0, wait_sec=1.2):
        futures = []
        for name in self.arms:
            goal = GripperCommand.Goal()
            goal.command.position = float(position)
            goal.command.max_effort = float(max_effort)
            futures.append(self.gripper_clients[name].send_goal_async(goal))
        for f in futures:
            rclpy.spin_until_future_complete(self, f)
        time.sleep(wait_sec)

    def run_sequence(self):
        self.wait_for_servers()
        self.get_logger().info('1/6 Opening grippers & moving to PRE_PICK (facing belt)...')
        self.send_gripper(GRIP_OPEN)
        self.send_arm_pose(PRE_PICK, 2.5)

        self.get_logger().info('2/6 Lowering onto objects...')
        self.send_arm_pose(PICK, 2.0)

        self.get_logger().info('3/6 Closing grippers...')
        self.send_gripper(GRIP_CLOSE, max_effort=15.0, wait_sec=1.5)

        self.get_logger().info('4/6 Lifting objects...')
        self.send_arm_pose(LIFT, 2.0)

        self.get_logger().info('5/6 Rotating to sorting bins & lowering...')
        self.send_arm_pose(PRE_PLACE, 2.5)
        self.send_arm_pose(PLACE, 1.5)

        self.get_logger().info('6/6 Releasing into bins & returning HOME...')
        self.send_gripper(GRIP_OPEN)
        self.send_arm_pose(PRE_PLACE, 1.5)
        self.send_arm_pose(HOME, 2.0)

        self.get_logger().info('Pick-and-place complete!')

def main():
    rclpy.init()
    node = MultiArmPickPlace(['arm1', 'arm2', 'arm3'])
    try:
        node.run_sequence()
    finally:
        node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()
