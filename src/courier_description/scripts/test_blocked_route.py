#!/usr/bin/env python3
"""Run a lidar-only obstacle test against navigation.launch.py started at base."""
import argparse
import json
import math
from pathlib import Path
import signal
import subprocess
import sys
import time

import rclpy
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import QoSProfile, DurabilityPolicy
from rclpy.signals import SignalHandlerOptions
from nav_msgs.msg import OccupancyGrid, Odometry, Path as NavPath
from tf2_ros import Buffer, TransformListener, TransformException

BARRIER_NAME = 'courier_test_barrier'


def remove_barrier():
    result = subprocess.run([
        'gz', 'service', '-s', '/world/warehouse/remove',
        '--reqtype', 'gz.msgs.Entity', '--reptype', 'gz.msgs.Boolean',
        '--timeout', '3000', '--req', f'name: "{BARRIER_NAME}" type: MODEL'],
        capture_output=True, text=True, timeout=8)
    return result.returncode == 0 and 'data: true' in result.stdout


def overlaps_robot(pose, barrier):
    """Separating-axis test: padded robot rectangle vs axis-aligned barrier."""
    x, y, yaw = pose
    bx, by, sx, sy = barrier
    # Physical footprint + configured 3 cm padding.
    c, s = math.cos(yaw), math.sin(yaw)
    dx, dy = bx-x, by-y
    for ax, ay in ((1, 0), (0, 1), (c, s), (-s, c)):
        separation = abs(dx*ax + dy*ay)
        robot_radius = .28*abs(c*ax+s*ay) + .27*abs(-s*ax+c*ay)
        box_radius = sx/2*abs(ax) + sy/2*abs(ay)
        if separation > robot_radius + box_radius:
            return False
    return True


class Monitor(Node):
    def __init__(self, barrier):
        super().__init__('blocked_route_test', parameter_overrides=[
            Parameter('use_sim_time', value=True)])
        self.buffer = Buffer()
        self.listener = TransformListener(self.buffer, self)
        self.barrier = barrier
        self.inserted = False
        self.initial_path_crosses = False
        self.replanned_around = False
        self.barrier_seen = False
        self.stopped = False
        self.subscriptions_ = [
            self.create_subscription(NavPath, '/plan', self.on_path, 10),
            self.create_subscription(OccupancyGrid, '/global_costmap/costmap', self.on_costmap,
                                     QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)),
            self.create_subscription(Odometry, '/diff_drive_controller/odom', self.on_odom, 10),
        ]

    def pose(self):
        try:
            t = self.buffer.lookup_transform('map', 'base_footprint', rclpy.time.Time()).transform
        except TransformException:
            return None
        yaw = 2*math.atan2(t.rotation.z, t.rotation.w)
        return t.translation.x, t.translation.y, yaw

    def on_path(self, msg):
        crossing = [p.pose.position for p in msg.poses if abs(p.pose.position.x+3) < .2]
        if not self.inserted:
            self.initial_path_crosses |= any(-4 < p.y < -1.5 for p in crossing)
        else:
            if (self.barrier[3] < 8 and not self.replanned_around
                    and any(p.y > -1.2 for p in crossing)):
                self.replanned_around = True
                self.get_logger().info('Nav2 построил маршрут вокруг перегородки.')

    def on_costmap(self, msg):
        if not self.inserted:
            return
        # This was a free cell on the original map; a lidar hit should mark it.
        # A laser marks the visible face, not the solid interior of a box.
        res = msg.info.resolution
        ox, oy = msg.info.origin.position.x, msg.info.origin.position.y
        for x in (-3.2, -3.15, -3.1, -3.05, -3.0):
            col = math.floor((x-ox)/res)
            row = math.floor((-3-oy)/res)
            if 0 <= col < msg.info.width and 0 <= row < msg.info.height:
                if not self.barrier_seen and msg.data[row*msg.info.width+col] >= 99:
                    self.barrier_seen = True
                    self.get_logger().info('Лидар добавил перегородку в карту препятствий.')

    def on_odom(self, msg):
        v = msg.twist.twist
        self.stopped = abs(v.linear.x) < .02 and abs(v.angular.z) < .03


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('scenario', choices=['bypass', 'blocked'])
    parser.add_argument('--report', type=Path, required=True)
    parser.add_argument('--timeout', type=float, default=150.0)
    args = parser.parse_args()
    if not math.isfinite(args.timeout) or args.timeout <= 0:
        parser.error('--timeout must be positive and finite')
    barrier = (-3.0, -2.75, .25, 2.5) if args.scenario == 'bypass' else (-3.0, 0.0, .25, 8.0)
    args.report = args.report.resolve()
    args.report.parent.mkdir(parents=True, exist_ok=True)
    delivery_file = args.report.with_suffix('.delivery.json')
    log_file = args.report.with_suffix('.delivery.log')
    report = {'scenario': args.scenario, 'passed': False, 'barrier': barrier}
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    node = Monitor(barrier)
    process = None
    log = None
    inserted = False
    started = time.monotonic()
    trajectory = []
    footprint_overlap = False
    try:
        delivery_file.unlink(missing_ok=True)
        deadline = time.monotonic()+45
        while time.monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=.1)
            pose = node.pose()
            if pose is not None:
                break
        else:
            raise RuntimeError('No map → base_footprint TF; start navigation.launch.py')
        if math.hypot(pose[0]+5, pose[1]+3) > .4:
            raise RuntimeError('Start a fresh navigation.launch.py at the default base pose')
        log = log_file.open('w')
        process = subprocess.Popen([
            'ros2', 'run', 'courier_description', 'follow_route.py', 'B',
            '--return-start', '--timeout', str(args.timeout), '--result-file', str(delivery_file)],
            stdout=log, stderr=subprocess.STDOUT, start_new_session=True)
        deadline = time.monotonic()+args.timeout+20
        next_sample = 0.0
        while process.poll() is None and time.monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=.05)
            pose = node.pose()
            if pose is None:
                continue
            elapsed = time.monotonic()-started
            if elapsed >= next_sample:
                trajectory.append([round(elapsed, 2), *pose])
                next_sample = elapsed+.2
            if not inserted and pose[0] > -4.6 and node.initial_path_crosses:
                bx, by, sx, sy = barrier
                sdf = f'''<sdf version="1.9"><model name="{BARRIER_NAME}">
                  <static>true</static><pose>{bx} {by} .6 0 0 0</pose>
                  <link name="body"><collision name="collision"><geometry>
                    <box><size>{sx} {sy} 1.2</size></box></geometry></collision>
                    <visual name="visual"><geometry><box><size>{sx} {sy} 1.2</size></box></geometry>
                    <material><ambient>1 .1 .1 1</ambient><diffuse>1 .1 .1 1</diffuse></material>
                    </visual></link></model></sdf>'''
                result = subprocess.run([
                    'ros2', 'run', 'ros_gz_sim', 'create', '-world', 'warehouse',
                    '-name', BARRIER_NAME, '-string', sdf,
                    '-x', str(bx), '-y', str(by), '-z', '0.6'], capture_output=True, text=True, timeout=15)
                if result.returncode != 0:
                    raise RuntimeError(f'Obstacle creation failed: {result.stdout} {result.stderr}')
                inserted = node.inserted = True
                report['inserted_at_seconds'] = elapsed
                node.get_logger().info('Препятствие добавлено во время движения; карта на диске не менялась.')
            if inserted:
                footprint_overlap |= overlaps_robot(pose, barrier)
        if process.poll() is None:
            raise TimeoutError('Scenario timed out')
        for _ in range(20):
            rclpy.spin_once(node, timeout_sec=.1)
        result = json.loads(delivery_file.read_text())
        expected = 'arrived' if args.scenario == 'bypass' else 'unavailable'
        report.update({
            'delivery': result, 'delivery_exit_code': process.returncode,
            'initial_path_crossed_barrier': node.initial_path_crosses,
            'lidar_marked_barrier': node.barrier_seen,
            'path_replanned_around_barrier': node.replanned_around,
            'estimated_footprint_overlap': footprint_overlap,
            'robot_stopped': node.stopped,
            'trajectory': trajectory,
        })
        checks = [inserted, node.barrier_seen, result['status'] == expected,
                  node.stopped, not footprint_overlap]
        if args.scenario == 'bypass':
            checks += [node.replanned_around, process.returncode == 0,
                       result['station'] == 'A']
        else:
            checks += [process.returncode != 0, result['station'] == 'B']
        report['passed'] = all(checks)
    except (RuntimeError, TimeoutError, KeyboardInterrupt, subprocess.SubprocessError, OSError, ValueError) as exc:
        report['error'] = str(exc) or 'interrupted'
    finally:
        if process is not None and process.poll() is None:
            # Signal the whole test child group, including ros2 run's Python child.
            import os
            os.killpg(process.pid, signal.SIGINT)
            try:
                process.wait(timeout=15)
            except subprocess.TimeoutExpired:
                os.killpg(process.pid, signal.SIGTERM)
                process.wait(timeout=5)
        if log:
            log.close()
        if inserted:
            try:
                report['obstacle_removed'] = remove_barrier()
            except subprocess.SubprocessError:
                report['obstacle_removed'] = False
            if not report['obstacle_removed']:
                report['passed'] = False
        report['elapsed_seconds'] = round(time.monotonic()-started, 2)
        report["path_length_m"] = round(sum(math.dist(a[1:3], b[1:3])
                                            for a, b in zip(trajectory, trajectory[1:])), 3)
        args.report.write_text(json.dumps(report, ensure_ascii=False, indent=2)+'\n')
        node.get_logger().info(f'Report: {args.report}; passed={report["passed"]}')
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
    return 0 if report['passed'] else 1


if __name__ == '__main__':
    sys.exit(main())
