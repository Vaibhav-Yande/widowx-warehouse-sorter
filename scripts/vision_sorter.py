#!/usr/bin/env python3
import time
import numpy as np
import cv2
import rclpy
from rclpy.node import Node
from rclpy.action import ActionClient
from action_msgs.msg import GoalStatus
from sensor_msgs.msg import Image
from std_msgs.msg import Empty
from cv_bridge import CvBridge
from control_msgs.action import FollowJointTrajectory, GripperCommand
from trajectory_msgs.msg import JointTrajectoryPoint
from builtin_interfaces.msg import Duration

ARM_JOINTS = ['waist', 'shoulder', 'elbow', 'forearm_roll', 'wrist_angle', 'wrist_rotate']

HOME      = [1.57, -1.0,  1.0,  0.0, 0.0,  0.0]
HOVER     = [1.57, -0.75, 0.65, 0.0, 1.0,  0.0]
LIFT_UP   = [1.57, -0.85, 0.45, 0.0, 0.40, 0.0]
PRE_PLACE = [3.14, -0.85, 0.45, 0.0, 0.40, 0.0]

# Gripper-straight-down poses, solved from the wx250s kinematics for this world:
#   pick at reach 0.28 m (belt centre, top z=0.16), place at reach 0.32 m (bin centre, top z=0.18).
# Per arm because the objects differ in height (7 / 6 / 5 cm): at PICK the fingertips are 3 cm
# below the object's top, i.e. 4 / 3 / 2 cm above the belt, and the gripper bar clears the object.
ABOVE_PICK = {
    'arm1': [1.57, -0.043, -0.226, 0.0, 1.840, 0.0],
    'arm2': [1.57, -0.053, -0.173, 0.0, 1.797, 0.0],
    'arm3': [1.57, -0.062, -0.122, 0.0, 1.755, 0.0],
}
PICK = {
    'arm1': [1.57, -0.078, 0.037, 0.0, 1.612, 0.0],
    'arm2': [1.57, -0.078, 0.078, 0.0, 1.572, 0.0],
    'arm3': [1.57, -0.078, 0.117, 0.0, 1.532, 0.0],
}
ABOVE_PLACE = {
    'arm1': [3.14, 0.169, -0.581, 0.0, 1.983, 0.0],
    'arm2': [3.14, 0.148, -0.510, 0.0, 1.932, 0.0],
    'arm3': [3.14, 0.132, -0.445, 0.0, 1.884, 0.0],
}
PLACE = {
    'arm1': [3.14, 0.100, -0.292, 0.0, 1.762, 0.0],
    'arm2': [3.14, 0.093, -0.242, 0.0, 1.720, 0.0],
    'arm3': [3.14, 0.088, -0.194, 0.0, 1.678, 0.0],
}

GRIP_OPEN  = 0.037
GRIP_CLOSE = 0.001
MIN_PIXELS = 100

COLOR_RANGES = {
    'arm1': ('plastic', np.array([95, 60, 50]), np.array([135, 255, 255])),
    'arm2': ('metal',   np.array([0, 80, 50]),  np.array([15, 255, 255])),
    'arm3': ('paper',   np.array([35, 60, 50]), np.array([85, 255, 255])),
}

class VisionSorter(Node):
    def __init__(self):
        super().__init__('vision_sorter')
        self.bridge = CvBridge()
        self.arms = ['arm1', 'arm2', 'arm3']
        self.pixel_counts = {a: 0 for a in self.arms}
        self.frames = {a: 0 for a in self.arms}
        self.arm_clients = {}
        self.gripper_clients = {}
        self.attach_pubs = {}
        self.detach_pubs = {}

        for name in self.arms:
            obj = COLOR_RANGES[name][0]
            self.arm_clients[name] = ActionClient(
                self, FollowJointTrajectory, f'/{name}/arm_controller/follow_joint_trajectory'
            )
            self.gripper_clients[name] = ActionClient(
                self, GripperCommand, f'/{name}/gripper_controller/gripper_cmd'
            )
            self.attach_pubs[name] = self.create_publisher(Empty, f'/{name}/attach_{obj}', 10)
            self.detach_pubs[name] = self.create_publisher(Empty, f'/{name}/detach_{obj}', 10)
            self.create_subscription(
                Image,
                f'/{name}/wrist_cam/image',
                lambda msg, n=name: self.image_cb(msg, n),
                10
            )

    def image_cb(self, msg, arm_name):
        try:
            cv_img = self.bridge.imgmsg_to_cv2(msg, desired_encoding='bgr8')
        except Exception:
            return
        hsv = cv2.cvtColor(cv_img, cv2.COLOR_BGR2HSV)
        _, lower, upper = COLOR_RANGES[arm_name]
        mask = cv2.inRange(hsv, lower, upper)
        if arm_name == 'arm2':
            mask = cv2.bitwise_or(mask, cv2.inRange(hsv, np.array([165, 80, 50]), np.array([180, 255, 255])))
        self.pixel_counts[arm_name] = int(cv2.countNonZero(mask))
        self.frames[arm_name] += 1

    # time.monotonic(), not time.time(): the WSL wall clock can jump backwards.
    def wait_with_spin(self, seconds):
        end = time.monotonic() + seconds
        while time.monotonic() < end:
            rclpy.spin_once(self, timeout_sec=0.05)

    def run_goal(self, client, goal, label, timeout_sec):
        """Send a goal and block until its result arrives, so motions never overlap."""
        f = client.send_goal_async(goal)
        rclpy.spin_until_future_complete(self, f, timeout_sec=timeout_sec)
        handle = f.result() if f.done() else None
        if handle is None or not handle.accepted:
            raise RuntimeError(f'{label}: goal not accepted')
        r = handle.get_result_async()
        rclpy.spin_until_future_complete(self, r, timeout_sec=timeout_sec)
        if not r.done():
            raise RuntimeError(f'{label}: no result after {timeout_sec:.0f}s')
        return r.result()

    def send_arm_pose(self, arm_name, positions, duration_sec=2.0):
        goal = FollowJointTrajectory.Goal()
        goal.trajectory.joint_names = ARM_JOINTS
        pt = JointTrajectoryPoint()
        pt.positions = [float(p) for p in positions]
        pt.time_from_start = Duration(sec=int(duration_sec), nanosec=int((duration_sec % 1) * 1e9))
        goal.trajectory.points.append(pt)
        # generous timeout: the trajectory runs in sim time, which may be slower than real time
        res = self.run_goal(self.arm_clients[arm_name], goal, f'{arm_name} arm', 60.0)
        if res.status != GoalStatus.STATUS_SUCCEEDED:
            raise RuntimeError(f'{arm_name} arm: motion failed: {res.result.error_string}')

    def send_gripper(self, arm_name, position, max_effort=50.0, hold_sec=0.5):
        goal = GripperCommand.Goal()
        goal.command.position = float(position)
        goal.command.max_effort = float(max_effort)
        # Closing on an object stalls before reaching GRIP_CLOSE; that is a good grasp, not an error.
        self.run_goal(self.gripper_clients[arm_name], goal, f'{arm_name} gripper', 30.0)
        self.wait_with_spin(hold_sec)

    def scan(self, arm_name, timeout_sec=10.0):
        """Count target-coloured pixels using only frames captured after the arm has stopped."""
        self.pixel_counts[arm_name] = 0
        self.frames[arm_name] = 0
        deadline = time.monotonic() + timeout_sec
        while time.monotonic() < deadline:
            rclpy.spin_once(self, timeout_sec=0.1)
            # the first frame may have been rendered before the arm stopped
            if self.frames[arm_name] >= 2 and self.pixel_counts[arm_name] > MIN_PIXELS:
                break
        return self.pixel_counts[arm_name]

    def pick_and_place(self, name):
        obj = COLOR_RANGES[name][0]
        log = self.get_logger()

        log.info(f'[{name}] Moving ABOVE {obj}...')
        self.send_arm_pose(name, ABOVE_PICK[name], 2.0)
        log.info(f'[{name}] Lowering straight down to PICK...')
        self.send_arm_pose(name, PICK[name], 2.0)

        log.info(f'[{name}] Closing gripper & attaching {obj}...')
        self.send_gripper(name, GRIP_CLOSE)
        self.attach_pubs[name].publish(Empty())
        self.wait_with_spin(0.5)

        log.info(f'[{name}] Lifting straight up...')
        self.send_arm_pose(name, ABOVE_PICK[name], 1.5)
        self.place_in_bin(name)

    def place_in_bin(self, name):
        """Carry the held object from above the belt to the bin, release it and go HOME."""
        obj = COLOR_RANGES[name][0]
        log = self.get_logger()
        self.send_arm_pose(name, LIFT_UP, 2.5)

        log.info(f'[{name}] Rotating high to bin...')
        self.send_arm_pose(name, PRE_PLACE, 2.5)

        log.info(f'[{name}] Lowering over bin & releasing {obj}...')
        self.send_arm_pose(name, ABOVE_PLACE[name], 2.0)
        self.send_arm_pose(name, PLACE[name], 1.5)
        self.detach_pubs[name].publish(Empty())
        self.wait_with_spin(0.3)
        self.send_gripper(name, GRIP_OPEN)

        # back straight up first, otherwise rotating home knocks the object off the bin
        self.send_arm_pose(name, ABOVE_PLACE[name], 1.5)
        self.send_arm_pose(name, HOME, 2.5)

    def run_sorting(self):
        log = self.get_logger()
        for name in self.arms:
            self.arm_clients[name].wait_for_server()
            self.gripper_clients[name].wait_for_server()
            # The object must be free before the arm moves (DetachableJoint starts attached).
            end = time.monotonic() + 10.0
            while not self.detach_pubs[name].get_subscription_count() and time.monotonic() < end:
                rclpy.spin_once(self, timeout_sec=0.1)
            self.detach_pubs[name].publish(Empty())
        self.wait_with_spin(0.5)

        log.info('Moving all 3 arms HOME, then to HOVER...')
        for name in self.arms:
            self.send_gripper(name, GRIP_OPEN, hold_sec=0.0)
            self.send_arm_pose(name, HOME, 2.0)
            self.send_arm_pose(name, HOVER, 2.0)

        log.info('Scanning with wrist cameras (waiting for fresh frames)...')
        for name in self.arms:
            obj = COLOR_RANGES[name][0]
            px = self.scan(name)
            log.info(f'[{name}] fresh frames={self.frames[name]}, {obj} pixels={px}')
            if px <= MIN_PIXELS:
                log.warn(f'[{name}] {obj} not enough pixels ({px} <= {MIN_PIXELS}). Skipping.')
                continue
            try:
                self.pick_and_place(name)
            except RuntimeError as e:
                log.error(f'{e}. Skipping the rest of {name}.')

        log.info('Pick-and-place pass complete!')

def main():
    rclpy.init()
    node = VisionSorter()
    try:
        node.run_sorting()
    finally:
        node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()
