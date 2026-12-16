#!/usr/bin/env python3
"""Visit points in the order given by a route such as BCDA or BACADA."""
import argparse
import json
import math
from pathlib import Path
import sys
import time

from action_msgs.msg import GoalStatus
from ament_index_python.packages import get_package_share_directory
from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import Odometry
from nav2_msgs.action import ComputePathToPose, FollowWaypoints
import rclpy
from rclpy.action import ActionClient
from rclpy.parameter import Parameter
from rclpy.qos import qos_profile_sensor_data
from rclpy.signals import SignalHandlerOptions
from rclpy.utilities import remove_ros_args
import yaml


def classify_result(status, error_code):
    """Only explicit path/goal failures mean unavailable; TF/timeouts do not."""
    if status == GoalStatus.STATUS_SUCCEEDED:
        return 'arrived'
    if status == GoalStatus.STATUS_CANCELED:
        return 'canceled'
    unreachable = (ComputePathToPose.Result.NO_VALID_PATH,
                   ComputePathToPose.Result.GOAL_OCCUPIED)
    if status == GoalStatus.STATUS_ABORTED and error_code in unreachable:
        return 'unavailable'
    return 'error'


def wait(node, future, timeout):
    deadline = time.monotonic() + timeout
    while rclpy.ok() and not future.done() and time.monotonic() < deadline:
        rclpy.spin_once(node, timeout_sec=0.1)
    if not future.done():
        raise TimeoutError(f'Nav2 did not respond within {timeout:g} seconds')
    return future.result()


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('route', help='Ordered point labels, e.g. BCDA or BACADA')
    parser.add_argument('--return-start', action='store_true', help='Append point A if needed')
    parser.add_argument('--timeout', type=float, default=600.0, help='Route timeout in seconds')
    parser.add_argument('--points', type=Path, help='YAML point coordinates in the active map frame')
    parser.add_argument('--result-file', type=Path, help='Save the route result as JSON')
    args = parser.parse_args(remove_ros_args(sys.argv)[1:])
    if not math.isfinite(args.timeout) or args.timeout <= 0:
        parser.error('--timeout must be positive and finite')

    route = list(args.route.upper().replace(',', ' ').replace(' ', ''))
    if not route or any(label not in 'ABCD' for label in route):
        parser.error('route must contain point labels A, B, C or D')
    if args.return_start and route[-1] != 'A':
        route.append('A')

    try:
        if args.points is None:
            filename = Path(get_package_share_directory('courier_description')) / 'maps/stations.yaml'
            points = yaml.safe_load(filename.read_text())['stations']
        else:
            points = yaml.safe_load(args.points.read_text())['points']
        coordinates = {}
        for label in set(route):
            x, y, yaw = map(float, points[label])
            if not all(map(math.isfinite, (x, y, yaw))):
                raise ValueError(f'point {label} must have finite coordinates')
            coordinates[label] = x, y, yaw
    except (OSError, KeyError, TypeError, ValueError, yaml.YAMLError) as exc:
        parser.error(f'invalid point configuration: {exc}')

    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    node = rclpy.create_node('courier_route', parameter_overrides=[
        Parameter('use_sim_time', value=True)])
    client = ActionClient(node, FollowWaypoints, '/follow_waypoints')
    request = handle = None
    current = None
    outcome = {'status': 'error', 'route': ''.join(route), 'station': route[0]}
    started = time.monotonic()

    previous = None
    distance = 0.0

    def track_distance(message):
        nonlocal previous, distance
        position = message.pose.pose.position
        point = position.x, position.y
        if previous is not None:
            distance += math.dist(previous, point)
        previous = point

    if args.result_file:
        node.create_subscription(Odometry, '/diff_drive_controller/odom',
                                 track_distance, qos_profile_sensor_data)

    def feedback(message):
        nonlocal current
        index = message.feedback.current_waypoint
        if index != current:
            current = index
            outcome['station'] = route[index]
            node.get_logger().info(f'Еду к точке {route[index]} ({index + 1}/{len(route)})')

    try:
        if not client.wait_for_server(timeout_sec=15):
            raise RuntimeError('Сервер /follow_waypoints недоступен. Запусти Nav2.')
        goal = FollowWaypoints.Goal()
        for label in route:
            x, y, yaw = coordinates[label]
            pose = PoseStamped()
            pose.header.frame_id = 'map'
            pose.header.stamp = node.get_clock().now().to_msg()
            pose.pose.position.x = x
            pose.pose.position.y = y
            pose.pose.orientation.z = math.sin(yaw / 2)
            pose.pose.orientation.w = math.cos(yaw / 2)
            goal.poses.append(pose)
        node.get_logger().info('Маршрут: ' + ' → '.join(route))
        request = client.send_goal_async(goal, feedback_callback=feedback)
        handle = wait(node, request, 10.0)
        if not handle.accepted:
            raise RuntimeError('Nav2 отклонил маршрут. Проверь, что waypoint_follower активен.')
        response = wait(node, handle.get_result_async(), args.timeout)
        handle = request = None
        result = response.result
        if (response.status != GoalStatus.STATUS_SUCCEEDED or result.error_code
                or result.missed_waypoints):
            missed = next(iter(result.missed_waypoints), None)
            code = missed.error_code if missed else result.error_code
            if missed is not None and missed.index < len(route):
                outcome['station'] = route[missed.index]
            state = classify_result(response.status, code)
            outcome.update(status='error' if state == 'arrived' else state,
                           nav2_error_code=code)
            if state == 'unavailable':
                raise RuntimeError(f"Станция {outcome['station']} недоступна (Nav2 {code}).")
            raise RuntimeError(f"Маршрут прерван у точки {outcome['station']}, "
                               f"код Nav2 {code}. {result.error_msg}")
        outcome.update(status='arrived', station=route[-1], nav2_error_code=0)
        node.get_logger().info('Маршрут завершён.')
        return 0
    except (RuntimeError, TimeoutError, KeyboardInterrupt) as exc:
        if isinstance(exc, TimeoutError):
            outcome['status'] = 'timeout'
        elif isinstance(exc, KeyboardInterrupt):
            outcome['status'] = 'canceled'
        outcome['reason'] = str(exc) or 'Маршрут прерван.'
        node.get_logger().error(outcome['reason'])
        return 1
    finally:
        try:
            if handle is None and request is not None:
                handle = wait(node, request, 2.0)
            if handle is not None and handle.accepted:
                wait(node, handle.cancel_goal_async(), 5.0)
        except (RuntimeError, TimeoutError, KeyboardInterrupt):
            node.get_logger().warning('Не удалось подтвердить отмену маршрута.')
        finally:
            client.destroy()
            node.destroy_node()
            rclpy.try_shutdown()
            if args.result_file:
                outcome['elapsed_seconds'] = round(time.monotonic() - started, 2)
                outcome['odom_distance_m'] = round(distance, 3) if previous is not None else None
                args.result_file.parent.mkdir(parents=True, exist_ok=True)
                args.result_file.write_text(json.dumps(outcome, ensure_ascii=False, indent=2) + '\n')


if __name__ == '__main__':
    sys.exit(main())
