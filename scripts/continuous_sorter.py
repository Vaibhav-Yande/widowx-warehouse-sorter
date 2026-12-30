#!/usr/bin/env python3
"""Keep sorting a random stream of objects from the running conveyor until all have gone past.

Start the simulation with   ros2 launch widowx_gz_sim sim_3_widowx.launch.py random_objects:=15
then run                    python3 continuous_sorter.py [--speed 0.06]      # 0.03 to 0.06 m/s

The arms work independently. After each drop an arm goes straight back to WATCH for its next object.
"""
import json
import os
import time
from math import atan2, cos, hypot, pi, sin

import rclpy
from std_msgs.msg import Empty

from moving_sorter import (
    ARM_X, MovingSorter, WATCH, ik_down, run_node, smooth, speed_argument, tip_position,
)
from vision_sorter import COLOR_RANGES, GRIP_OPEN, HOME

BATCH_FILE = os.path.expanduser(
    f"~/.ros/widowx_random_belt/domain_{os.environ.get('ROS_DOMAIN_ID', '0')}/objects.json")
BIN_DX = -0.32              # bin centre relative to its arm
# Where in the bin to let go, relative to the bin centre; spread out so the objects do not stack up.
DROP_SPOTS = [(0.015, 0.0), (0.05, 0.045), (-0.02, -0.045), (0.05, -0.045), (-0.02, 0.045)]
CARRY_Z = 0.285             # fingertip height that carries every object clear of those on the belt
DROP_Z = 0.250              # fingertip height over the bin: held objects stay above the 0.18 m rim
MATCH_LIMIT = 0.15          # m between where an object is seen and where the belt should have it


class ContinuousSorter(MovingSorter):
    def __init__(self, speed, objects):
        super().__init__(speed)
        self.lift_tip_z = CARRY_Z
        self.pending = {a: [] for a in self.arms}       # [(name, start x)], first to arrive first
        self.object_pubs = {}                           # name -> (attach, detach)
        self.total = len(objects)
        self.placed, self.missed = [], []
        for o in sorted(objects, key=lambda o: -o['x']):
            arm = o['arm']
            self.pending[arm].append((o['name'], o['x']))
            self.object_pubs[o['name']] = tuple(
                self.create_publisher(Empty, f"/{arm}/{verb}_{o['name']}", 10) for verb in ('attach', 'detach'))

    def belt_x(self, start_x):
        """Where the belt has carried an object that started at start_x."""
        return start_x + self.speed * (self.sim_time - self.belt_start)

    def prepare(self, name):
        # The attach joints start out attached; free this arm's objects before it moves.
        for obj, _ in self.pending[name]:
            detach = self.object_pubs[obj][1]
            end = time.monotonic() + 10.0
            while not detach.get_subscription_count() and time.monotonic() < end:
                time.sleep(0.05)
            detach.publish(Empty())
        super().prepare(name)

    def drop_in_bin(self, name, obj, count):
        """Swing the held object over the bin, let go, and return to WATCH."""
        arm_x = ARM_X[name]
        q = self.joints[name][-1][1]
        px, py, _ = tip_position(q, arm_x)
        r0, w0 = hypot(px - arm_x, py), atan2(py, px - arm_x)
        ox, oy = DROP_SPOTS[count % len(DROP_SPOTS)]
        r1, w1 = hypot(BIN_DX + ox, oy), atan2(oy, BIN_DX + ox) % (2 * pi)
        w1 = min(w1, 3.13)                              # waist joint limit is pi
        t0, swing = self.sim_time + 0.1, 1.3

        def carry(t):
            s = smooth((t - t0) / swing)
            r, w = r0 + (r1 - r0) * s, w0 + (w1 - w0) * s
            z = CARRY_Z + (DROP_Z - CARRY_Z) * smooth((s - 0.7) / 0.3)
            pose = ik_down(arm_x + r * cos(w), r * sin(w), z, arm_x)
            pose[5] = q[5] * (1 - s)                    # let the object turn with the arm
            return pose
        self.start_path(name, t0, swing + 0.2, carry)
        self.wait_until(t0 + swing + 0.2)
        self.object_pubs[obj][1].publish(Empty())
        self.wait_until(self.sim_time + 0.1)
        self.send_gripper(name, GRIP_OPEN, hold_sec=0.0)
        self.send_arm_pose(name, WATCH, 0.9)

    def recover(self, name, obj):
        """After a failed pick: let go of everything and watch the belt again."""
        if obj is not None:
            self.object_pubs[obj][1].publish(Empty())
        self.send_gripper(name, GRIP_OPEN, hold_sec=0.0)
        self.send_arm_pose(name, WATCH, 2.0)

    def serve(self, name, _=None):
        log, colour = self.get_logger(), COLOR_RANGES[name][0]
        queue, count = self.pending[name], 0
        while queue and rclpy.ok():
            if self.belt_x(queue[0][1]) > ARM_X[name] + 0.15:
                obj = queue.pop(0)[0]
                self.missed.append(obj)
                log.warn(f'[{name}] {obj} went past.')
                continue
            obj = None
            try:
                target = self.wait_for_object(name, self.sim_time + 1.0)
                if target is None:
                    continue
                # The camera says where an object of this colour is; the belt travel says which one.
                seen_x = target[0](self.sim_time)
                near = min(queue, key=lambda o: abs(self.belt_x(o[1]) - seen_x))
                if abs(self.belt_x(near[1]) - seen_x) > MATCH_LIMIT:
                    log.warn(f'[{name}] {colour} seen where no object is expected; leaving it.')
                    self.seen[name].clear()
                    continue
                obj = near[0]
                self.attach_pubs[name] = self.object_pubs[obj][0]
                log.info(f'[{name}] picking {obj}...')
                queue.remove(near)
                if self.pick_moving(name, target):
                    self.drop_in_bin(name, obj, count)
                    count += 1
                    self.placed.append(obj)
                    log.info(f'[{name}] {obj} in the bin ({len(self.placed)} of {self.total} sorted)')
                else:
                    self.missed.append(obj)
                    self.recover(name, None)
            except RuntimeError as e:
                log.error(f'[{name}] {e}')
                if obj is not None and obj not in self.placed:
                    self.missed.append(obj)
                self.seen[name].clear()
                if obj is not None:
                    try:
                        self.recover(name, obj)
                    except RuntimeError as e2:
                        log.error(f'[{name}] cannot recover: {e2}')
                        self.missed.extend(o for o, _ in queue)
                        return
            self.seen[name].clear()
        try:
            self.send_arm_pose(name, HOME, 2.0)
        except RuntimeError as e:
            log.error(f'[{name}] {e}')

    def run_sorting(self):
        log = self.get_logger()
        self.ready, self.results = {}, {}
        self.set_belt(0.0)
        log.info(f'{self.total} objects on the belt: '
                 + ', '.join(f'{len(q)} {COLOR_RANGES[a][0]}' for a, q in self.pending.items()))
        self.each_arm(self.prepare, self.arms)
        for name in self.arms:
            if name not in self.ready:
                self.missed.extend(o for o, _ in self.pending[name])
        log.info(f'Starting the belt at {100 * self.speed:.1f} cm/s')
        self.belt_start = self.sim_time
        self.set_belt(self.speed)
        self.each_arm(self.serve, list(self.ready))
        log.info(f'Done: {len(self.placed)} of {self.total} objects sorted.'
                 + (f" Missed: {', '.join(self.missed)}" if self.missed else ''))


def main():
    speed = speed_argument()
    try:
        with open(BATCH_FILE) as f:
            objects = json.load(f)
    except FileNotFoundError:
        raise SystemExit('No random objects found. Launch with random_objects:=15 first.')
    rclpy.init()
    run_node(ContinuousSorter(speed, objects))


if __name__ == '__main__':
    main()
