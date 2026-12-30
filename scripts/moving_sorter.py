#!/usr/bin/env python3
"""Pick the trash off a RUNNING conveyor (world: sorting_line_moving.sdf).

All three arms work at the same time. Each one waits at its WATCH pose, measures the position and speed
of its own colour with the wrist RGB-D camera, meets the object, moves along with it while the
gripper closes, then lifts and places it in its bin. The belt keeps running throughout.

    python3 moving_sorter.py [--speed 0.06]      # belt speed, 0.03 to 0.06 m/s
"""
import argparse
import threading
import time
from collections import deque
from math import acos, atan2, cos, hypot, pi, sin, tan

import cv2
import numpy as np
import rclpy
from action_msgs.msg import GoalStatus
from builtin_interfaces.msg import Duration, Time
from control_msgs.action import FollowJointTrajectory, GripperCommand
from rclpy.executors import ExternalShutdownException, SingleThreadedExecutor
from sensor_msgs.msg import Image, JointState
from std_msgs.msg import Empty, Float64
from trajectory_msgs.msg import JointTrajectoryPoint

from vision_sorter import (
    ARM_JOINTS, COLOR_RANGES, GRIP_CLOSE, GRIP_OPEN, HOME, MIN_PIXELS, VisionSorter,
)

ARM_X = {'arm1': -0.8, 'arm2': 0.0, 'arm3': 0.8}    # arm bases, all at y = 0
BELT_TOP = 0.16
BELT_Y = (0.16, 0.40)
OBJECT_WIDTH = 0.04         # all three objects are 4 cm wide

# wx250s geometry (m)
SHOULDER_Z = 0.11065
UPPER = (0.04975, 0.25)
FOREARM = 0.25
WRIST = 0.065               # wrist_angle joint -> gripper_link
TIP = 0.109                 # gripper_link -> fingertip
CAM_POS = np.array([0.02, 0.0, 0.045])
CAM_PITCH = 0.35
CAM_F = 160.0 / tan(0.6)    # 320 px wide, 1.2 rad field of view

# Motion timing (simulation seconds)
T_MEET = 1.2                # WATCH -> above the object, already moving with it
T_DOWN = 0.6                # straight down relative to the object
T_HOLD = 2.5                # upper limit on following the object at grasp height
T_UP = 0.6
T_GRIP = 1.0                # upper limit on waiting for the gripper to report it has closed
ABOVE_CLEARANCE = 0.025     # fingertips over the object's top
GRASP_DEPTH = 0.030         # fingertips below the object's top
CONTROL_LAG = 0.1           # s; the arm trails its commanded path by this much (measured)
MAX_GRAB_ERROR = 0.012      # m along the belt; further off than this we do not attach
REACH_X = (-0.10, 0.12)     # where, relative to the arm, the grasp may start


def rot_y(a):
    return np.array([[cos(a), 0, sin(a)], [0, 1, 0], [-sin(a), 0, cos(a)]])


def gripper_pose(q, arm_x):
    """World position and rotation of gripper_link."""
    waist, a, b, _, c, roll = q
    t = a + b + c
    p = np.array([0, 0, SHOULDER_Z]) + rot_y(a) @ [UPPER[0], 0, UPPER[1]] \
        + rot_y(a + b) @ [FOREARM, 0, 0] + rot_y(t) @ [WRIST, 0, 0]
    rz = np.array([[cos(waist), -sin(waist), 0], [sin(waist), cos(waist), 0], [0, 0, 1]])
    rx = np.array([[1, 0, 0], [0, cos(roll), -sin(roll)], [0, sin(roll), cos(roll)]])
    return rz @ p + [arm_x, 0, 0], rz @ rot_y(t) @ rx


def tip_position(q, arm_x):
    p, r = gripper_pose(q, arm_x)
    return p + r @ [TIP, 0, 0]


def ik_down(x, y, tip_z, arm_x):
    """Joints for a straight-down gripper at world (x, y), fingers always opening along the belt."""
    dx = x - arm_x
    r, z = hypot(dx, y), tip_z + TIP + WRIST - SHOULDER_Z
    l1, d = hypot(*UPPER), hypot(r, z)
    a1 = atan2(z, r) + acos((l1 * l1 + d * d - FOREARM * FOREARM) / (2 * l1 * d))
    fore = atan2(z - l1 * sin(a1), r - l1 * cos(a1))
    a = pi / 2 - a1 - atan2(UPPER[0], UPPER[1])
    b = -fore - a
    waist = atan2(y, dx)
    return np.array([waist, a, b, 0.0, pi / 2 - a - b, waist - pi / 2])


def in_reach(x, y, tip_z, arm_x):
    """Draw (x, y) in towards the arm if a straight-down gripper cannot reach that far at tip_z."""
    dx = x - arm_x
    k = min(1.0, (0.40 - max(0.0, tip_z - 0.22)) / hypot(dx, y))
    return arm_x + k * dx, k * y


# Where the arms wait: higher than HOVER and turned upstream. At HOVER the camera is only 10 cm above
# the objects, so it sees 7 cm to each side: too little to measure a moving object and still meet it.
# The gripper hides the lower half of the picture; y = 0.255 puts the belt centre in the upper half.
WATCH = ik_down(-0.07, 0.255, 0.29, 0.0)


def smooth(s):
    s = min(max(s, 0.0), 1.0)
    return s * s * (3 - 2 * s)


def sec(stamp):
    return stamp.sec + stamp.nanosec * 1e-9


class MovingSorter(VisionSorter):
    def __init__(self, speed):
        self.color_msgs = {a: None for a in ARM_X}
        self.depth_msgs = {a: None for a in ARM_X}
        self.seen = {a: deque(maxlen=60) for a in ARM_X}      # (t, x, y, top z, whole top in view)
        self.joints = {a: deque(maxlen=300) for a in ARM_X}   # (t, joint positions)
        self.sim_time = 0.0
        super().__init__()
        self.speed = speed
        self.lift_tip_z = None      # fingertip height after the pick; None: just above the object
        self.belt_pub = self.create_publisher(Float64, '/conveyor/cmd_vel', 10)
        for name in self.arms:
            self.create_subscription(Image, f'/{name}/wrist_cam/depth_image',
                                     lambda m, n=name: self.depth_cb(m, n), 10)
            self.create_subscription(JointState, f'/{name}/joint_states',
                                     lambda m, n=name: self.joint_cb(m, n), 10)

    # ---- callbacks (run in the executor thread) ----
    def joint_cb(self, msg, name):
        idx = {n: i for i, n in enumerate(msg.name)}
        if all(j in idx for j in ARM_JOINTS):
            t = sec(msg.header.stamp)
            self.joints[name].append((t, [msg.position[idx[j]] for j in ARM_JOINTS]))
            self.sim_time = max(self.sim_time, t)

    def image_cb(self, msg, name):
        self.color_msgs[name] = msg
        self.match(name)

    def depth_cb(self, msg, name):
        self.depth_msgs[name] = msg
        self.match(name)

    def match(self, name):
        c, d = self.color_msgs[name], self.depth_msgs[name]
        if c is not None and d is not None and c.header.stamp == d.header.stamp:
            self.color_msgs[name] = self.depth_msgs[name] = None
            hit = self.locate(name, c, d)
            if hit is not None:
                self.seen[name].append(hit)

    def joints_at(self, name, t):
        hist = list(self.joints[name])
        if not hist or t < hist[0][0]:
            return None
        ts = [h[0] for h in hist]
        return np.array([np.interp(t, ts, [h[1][i] for h in hist]) for i in range(6)])

    def locate(self, name, color_msg, depth_msg):
        """World position of the centre of the target's top face, or None if its width is not in view."""
        t = sec(color_msg.header.stamp)
        q = self.joints_at(name, t)
        if q is None:
            return None
        hsv = cv2.cvtColor(self.bridge.imgmsg_to_cv2(color_msg, 'bgr8'), cv2.COLOR_BGR2HSV)
        depth = self.bridge.imgmsg_to_cv2(depth_msg, '32FC1')
        _, lower, upper = COLOR_RANGES[name]
        mask = cv2.inRange(hsv, lower, upper)
        if name == 'arm2':      # red wraps around the hue circle
            mask |= cv2.inRange(hsv, np.array([165, 80, 50]), np.array([180, 255, 255]))
        v, u = np.nonzero((mask > 0) & np.isfinite(depth))
        if len(u) < MIN_PIXELS:
            return None
        d = depth[v, u]
        pts = np.stack([d, -(u + 0.5 - 160) * d / CAM_F, -(v + 0.5 - 120) * d / CAM_F])
        p, r = gripper_pose(q, ARM_X[name])
        w = (r @ rot_y(CAM_PITCH) @ pts).T + p + r @ CAM_POS
        on_belt = (w[:, 2] > BELT_TOP + 0.01) & (w[:, 1] > BELT_Y[0]) & (w[:, 1] < BELT_Y[1])
        if on_belt.sum() < MIN_PIXELS:
            return None
        top = np.percentile(w[on_belt, 2], 98)
        face = on_belt & (w[:, 2] > top - 0.006)
        x, y = w[face, 0], w[face, 1]
        # Partly hidden (image edge, gripper) means too narrow, and the centre would be wrong.
        if np.ptp(x) < 0.9 * OBJECT_WIDTH:
            return None
        whole = np.ptp(y) > 0.9 * OBJECT_WIDTH
        return t, (x.min() + x.max()) / 2, (y.min() + y.max()) / 2, top, whole

    # ---- blocking helpers (run in the arm threads; the executor spins separately) ----
    def wait_with_spin(self, seconds):
        time.sleep(seconds)

    def wait_until(self, sim_t):
        while self.sim_time < sim_t and rclpy.ok():
            time.sleep(0.005)

    def wait_future(self, future, label, timeout_sec):
        end = time.monotonic() + timeout_sec
        while not future.done():
            if not rclpy.ok() or time.monotonic() > end:
                raise RuntimeError(f'{label}: no answer after {timeout_sec:.0f}s')
            time.sleep(0.005)
        return future.result()

    def run_goal(self, client, goal, label, timeout_sec):
        handle = self.wait_future(client.send_goal_async(goal), label, timeout_sec)
        if not handle.accepted:
            raise RuntimeError(f'{label}: goal not accepted')
        return self.wait_future(handle.get_result_async(), label, timeout_sec)

    def start_path(self, name, t0, duration, pose_at):
        """Start following pose_at(sim time) from t0 on; returns without waiting for the end."""
        goal = FollowJointTrajectory.Goal()
        goal.trajectory.joint_names = ARM_JOINTS
        goal.trajectory.header.stamp = Time(sec=int(t0), nanosec=int((t0 % 1) * 1e9))
        for k in range(1, int(round(duration / 0.05)) + 1):
            dt = k * 0.05
            pt = JointTrajectoryPoint()
            pt.positions = [float(v) for v in pose_at(t0 + dt)]
            pt.time_from_start = Duration(sec=int(dt), nanosec=int(round((dt % 1) * 1e9)))
            goal.trajectory.points.append(pt)
        handle = self.wait_future(self.arm_clients[name].send_goal_async(goal), f'{name} arm', 10.0)
        if not handle.accepted:
            raise RuntimeError(f'{name} arm: moving path not accepted')
        return handle

    def close_gripper(self, name):
        """Close and wait for the result, but never so long that the arm blocks the belt."""
        goal = GripperCommand.Goal()
        goal.command.position, goal.command.max_effort = GRIP_CLOSE, 50.0
        label = f'{name} gripper'
        handle = self.wait_future(self.gripper_clients[name].send_goal_async(goal), label, 5.0)
        if not handle.accepted:
            raise RuntimeError(f'{label}: goal not accepted')
        result = handle.get_result_async()
        end = self.sim_time + T_GRIP
        while not result.done() and self.sim_time < end and rclpy.ok():
            time.sleep(0.005)
        if not result.done():
            # The fingers have had time to close; end the goal (they hold where they are) and go on.
            self.get_logger().warn(f'[{name}] gripper did not report closed in {T_GRIP:.0f}s; going on.')
            handle.cancel_goal_async()
            end = time.monotonic() + 0.5
            while not result.done() and time.monotonic() < end:
                time.sleep(0.005)

    # ---- the moving pick ----
    def wait_for_object(self, name, give_up_at):
        """Return (x(t), y, top, speed) once the object is measured and can be met in reach."""
        while self.sim_time < give_up_at and rclpy.ok():
            time.sleep(0.02)
            h = np.array([s for s in list(self.seen[name]) if s[4] and s[0] > self.sim_time - 1.6])
            if len(h) < 5 or h[-1, 0] - h[0, 0] < 0.75:
                continue
            speed, x0 = np.polyfit(h[:, 0] - h[-1, 0], h[:, 1], 1)
            rms = np.sqrt(np.mean((x0 + speed * (h[:, 0] - h[-1, 0]) - h[:, 1]) ** 2))
            if rms > 0.004:
                continue
            t_ref = h[-1, 0]
            grab = x0 + speed * (self.sim_time + 0.15 + T_MEET + T_DOWN - t_ref) - ARM_X[name]
            if grab > REACH_X[1]:
                raise RuntimeError(f'{name}: object already too far down the belt to meet')
            if grab < REACH_X[0]:
                continue
            return (lambda t: x0 + speed * (t - t_ref)), h[:, 2].mean(), h[:, 3].mean(), speed
        return None

    def pick_moving(self, name, target):
        """Meet, follow, grip and lift. True only if the object was between the fingers."""
        x_at, y, top, speed = target
        arm_x, log = ARM_X[name], self.get_logger()
        t0 = self.sim_time + 0.15
        t_above, t_grab = t0 + T_MEET, t0 + T_MEET + T_DOWN

        def follow(t):
            z = top + ABOVE_CLEARANCE - (ABOVE_CLEARANCE + GRASP_DEPTH) * smooth((t - t_above) / T_DOWN)
            pose = ik_down(*in_reach(x_at(t + CONTROL_LAG), y, z, arm_x), z, arm_x)
            s = smooth((t - t0) / T_MEET)
            return WATCH * (1 - s) + pose * s

        self.start_path(name, t0, T_MEET + T_DOWN + T_HOLD, follow)
        self.wait_until(t_grab + 0.1)

        # Is the object really between the fingers? The attach joint would grab it from any distance.
        checks = [(s[0], s[1] - tip_position(self.joints_at(name, s[0]), arm_x)[0])
                  for s in list(self.seen[name]) if s[0] > t_above]
        log.info(f'[{name}] offset to gripper while following (mm): '
                 + ', '.join(f'{1000 * e:+.0f}' for _, e in checks))
        ok = len(checks) > 0 and abs(checks[-1][1]) < MAX_GRAB_ERROR
        if ok:
            self.close_gripper(name)
            self.attach_pubs[name].publish(Empty())
            self.wait_until(self.sim_time + 0.2)
        else:
            log.warn(f'[{name}] object is not between the fingers; not attaching.')

        # up again, still moving with the belt so nothing is dragged
        t1 = self.sim_time + 0.1
        z1, z2 = top - GRASP_DEPTH, self.lift_tip_z or top + ABOVE_CLEARANCE

        def lift(t):
            z = z1 + (z2 - z1) * smooth((t - t1) / T_UP)
            return ik_down(*in_reach(x_at(t + CONTROL_LAG), y, z, arm_x), z, arm_x)
        self.start_path(name, t1, T_UP, lift)
        self.wait_until(t1 + T_UP)
        return ok

    def serve(self, name, give_up_at):
        obj, log = COLOR_RANGES[name][0], self.get_logger()
        try:
            target = self.wait_for_object(name, give_up_at)
            if target is None:
                log.warn(f'[{name}] no {obj} came past.')
                return
            log.info(f'[{name}] {obj} measured at {100 * target[3]:.1f} cm/s; picking it on the move...')
            if not self.pick_moving(name, target):
                self.send_gripper(name, GRIP_OPEN)
                self.send_arm_pose(name, HOME, 2.5)
                return
            log.info(f'[{name}] {obj} gripped; taking it to the bin...')
            self.place_in_bin(name)
            self.results[name] = True
            log.info(f'[{name}] {obj} placed.')
        except RuntimeError as e:
            log.error(f'[{name}] {e}')

    def prepare(self, name):
        try:
            self.arm_clients[name].wait_for_server()
            self.gripper_clients[name].wait_for_server()
            end = time.monotonic() + 10.0
            while not self.detach_pubs[name].get_subscription_count() and time.monotonic() < end:
                time.sleep(0.1)
            self.detach_pubs[name].publish(Empty())
            time.sleep(0.5)
            self.send_gripper(name, GRIP_OPEN, hold_sec=0.0)
            self.send_arm_pose(name, HOME, 2.0)
            self.send_arm_pose(name, WATCH, 2.0)
            self.ready[name] = True
        except RuntimeError as e:
            self.get_logger().error(f'[{name}] {e}')

    def each_arm(self, fn, names, *args):
        threads = [threading.Thread(target=fn, args=(n, *args), daemon=True) for n in names]
        for t in threads:
            t.start()
        for t in threads:
            while t.is_alive():
                t.join(0.2)

    def set_belt(self, speed):
        end = time.monotonic() + 10.0
        while not self.belt_pub.get_subscription_count():
            if time.monotonic() > end:
                raise RuntimeError('No /conveyor/cmd_vel bridge. Launch with moving_belt:=true')
            time.sleep(0.1)
        self.belt_pub.publish(Float64(data=float(speed)))

    def run_sorting(self):
        log = self.get_logger()
        self.ready, self.results = {}, {}
        self.set_belt(0.0)
        log.info('Moving all 3 arms to WATCH the belt...')
        self.each_arm(self.prepare, self.arms)
        log.info(f'Starting the belt at {100 * self.speed:.1f} cm/s')
        self.set_belt(self.speed)
        # the last object starts 2.05 m upstream of its arm
        self.each_arm(self.serve, list(self.ready), self.sim_time + 2.4 / self.speed)
        log.info(f'Done: {len(self.results)} of 3 objects sorted from the moving belt.')


def speed_argument():
    parser = argparse.ArgumentParser()
    parser.add_argument('--speed', type=float, default=0.06, help='belt speed in m/s')
    args = parser.parse_args(rclpy.utilities.remove_ros_args()[1:])
    if not 0.03 <= args.speed <= 0.06:
        parser.error('--speed must be between 0.03 and 0.06 m/s')
    return args.speed


def run_node(node):
    executor = SingleThreadedExecutor()
    executor.add_node(node)

    def spin():
        try:
            executor.spin()
        except ExternalShutdownException:
            pass
    spinner = threading.Thread(target=spin, daemon=True)
    spinner.start()
    try:
        node.run_sorting()
    except RuntimeError as e:
        node.get_logger().error(str(e))
    except KeyboardInterrupt:
        pass
    finally:
        if rclpy.ok():
            node.belt_pub.publish(Float64(data=0.0))
            time.sleep(0.3)
        executor.shutdown()
        spinner.join(2.0)
        rclpy.try_shutdown()


def main():
    speed = speed_argument()
    rclpy.init()
    run_node(MovingSorter(speed))


if __name__ == '__main__':
    main()
