#!/usr/bin/env python3
"""Сохранение карты после завершения explore_lite, с повторами при ошибке."""
from copy import deepcopy
import math
from pathlib import Path
import subprocess
import time

import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, DurabilityPolicy
from nav_msgs.msg import OccupancyGrid
from std_msgs.msg import String


def warehouse_grid(grid, x, y, yaw):
    """Express a SLAM grid relative to the warehouse, keeping Nav2 cells axis-aligned."""
    result = deepcopy(grid)
    info = result.info
    origin = info.origin
    angle = yaw + 2 * math.atan2(origin.orientation.z, origin.orientation.w)
    ox, oy = origin.position.x, origin.position.y
    origin.position.x = x + math.cos(yaw) * ox - math.sin(yaw) * oy
    origin.position.y = y + math.sin(yaw) * ox + math.cos(yaw) * oy
    origin.orientation.z, origin.orientation.w = 0.0, 1.0
    if abs(angle) < 1e-10:
        return result

    # Inverse sampling at cell centres avoids gaps when the start pose is rotated.
    w, h = info.width, info.height
    c, s = math.cos(angle), math.sin(angle)
    corners = np.array([[0, 0], [w, 0], [0, h], [w, h]]) @ np.array([[c, s], [-s, c]])
    low = corners.min(axis=0)
    width, height = np.ceil(corners.max(axis=0) - low - 1e-9).astype(int)
    row, col = np.indices((height, width))
    u, v = col + low[0] + 0.5, row + low[1] + 0.5
    i = np.floor(c * u + s * v).astype(int)
    j = np.floor(-s * u + c * v).astype(int)
    valid = (i >= 0) & (i < w) & (j >= 0) & (j < h)
    cells = np.full((height, width), -1, dtype=np.int8)
    cells[valid] = np.asarray(grid.data).reshape(h, w)[j[valid], i[valid]]
    origin.position.x += float(low[0]) * info.resolution
    origin.position.y += float(low[1]) * info.resolution
    info.width, info.height = int(width), int(height)
    result.data = cells.ravel().tolist()
    return result


class MapSaver(Node):
    def __init__(self):
        from explore_lite_msgs.msg import ExploreStatus

        super().__init__('exploration_map_saver')
        self.declare_parameter('map_output', '')
        self.output = self.get_parameter('map_output').value
        if not self.output:
            raise ValueError('map_output must specify an absolute map filename prefix')
        self.output = str(Path(self.output).expanduser().resolve())
        Path(self.output).parent.mkdir(parents=True, exist_ok=True)
        qos = QoSProfile(depth=10, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.subscription = self.create_subscription(
            ExploreStatus, '/explore/status', self.on_status, qos)
        map_qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.map_subscription = self.create_subscription(OccupancyGrid, '/map', self.on_map, map_qos)
        self.snapshot_pub = self.create_publisher(OccupancyGrid, '~/snapshot', map_qos)
        self.latest_map = None
        self.snapshot = None
        self.status_pub = self.create_publisher(String, '/exploration/map_save_status', qos)
        self.start = [self.declare_parameter(key, 0.0).value for key in ('x', 'y', 'yaw')]
        self.saved = False
        self.pending = False
        self.process = None
        self.attempts = 0
        self.retry_after = 0.0
        self.timer = self.create_timer(1.0, self.tick)

    def on_map(self, msg):
        self.latest_map = msg

    def on_status(self, msg):
        if (msg.status == msg.EXPLORATION_COMPLETE
                and not self.saved and not self.pending):
            self.pending = True
            # Allow the latest scans to reach the occupancy grid before saving.
            self.retry_after = time.monotonic() + 3.0
            self.get_logger().info('Exploration finished; saving map shortly. '
                                   'Completion may include blacklisted, unreachable frontiers.')
        elif msg.status in (msg.EXPLORATION_STARTED,
                            msg.EXPLORATION_IN_PROGRESS):
            self.pending = False
            self.attempts = 0
            self.saved = False
            self.snapshot = None

    def tick(self):
        if self.process is not None:
            result = self.process.poll()
            if result is None:
                if time.monotonic() > self.deadline:
                    self.process.terminate()
                    self.process.wait(timeout=5)
                    result = -1
                else:
                    return
            self.process = None
            if result == 0:
                self.saved = True
                self.pending = False
                self.get_logger().info(f'Карта сохранена: {self.output}.yaml')
                self.status_pub.publish(String(data=f'saved:{self.output}.yaml'))
            elif self.attempts >= 3:
                self.get_logger().error('Map saving failed after 3 attempts; save manually.')
                self.status_pub.publish(String(data='failed'))
                self.pending = False
            else:
                self.retry_after = time.monotonic() + 3.0
                self.get_logger().warning('Map saving failed; retrying.')
        if self.pending and self.process is None and time.monotonic() >= self.retry_after:
            if self.latest_map is None:
                return
            if self.snapshot is None:
                self.snapshot = warehouse_grid(self.latest_map, *self.start)
                self.snapshot_pub.publish(self.snapshot)
            self.attempts += 1
            self.status_pub.publish(String(data='saving'))
            self.process = subprocess.Popen([
                'ros2', 'run', 'nav2_map_server', 'map_saver_cli', '-f', self.output,
                '--fmt', 'png', '-t', self.snapshot_pub.topic_name,
                '--ros-args', '-p', 'use_sim_time:=true', '-p', 'save_map_timeout:=10.0'])
            self.deadline = time.monotonic() + 30.0

    def destroy_node(self):
        if self.process is not None and self.process.poll() is None:
            self.process.terminate()
            self.process.wait(timeout=5)
        super().destroy_node()


def main():
    rclpy.init()
    node = MapSaver()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
