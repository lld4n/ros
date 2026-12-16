"""Ensure operational failures are not misreported as unreachable stations."""
import importlib.util
import math
from pathlib import Path
import unittest

from action_msgs.msg import GoalStatus
from nav_msgs.msg import OccupancyGrid
from nav2_msgs.action import ComputePathToPose


def load(name):
    file = Path(__file__).resolve().parents[1] / 'scripts' / f'{name}.py'
    spec = importlib.util.spec_from_file_location(name, file)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


delivery = load('follow_route')
scenario = load('test_blocked_route')


class MapFrameTest(unittest.TestCase):
    def test_transform_from_slam_start(self):
        saver = load('save_exploration_map')
        grid = OccupancyGrid()
        grid.info.width, grid.info.height = 2, 1
        grid.info.resolution = 0.5
        grid.info.origin.position.x = -1.0
        grid.info.origin.position.y = -0.5
        grid.data = [0, 100]
        aligned = saver.warehouse_grid(grid, -5., -3., 0.)
        self.assertEqual(aligned.info.origin.position.x, -6.)
        self.assertEqual(aligned.info.origin.position.y, -3.5)
        rotated = saver.warehouse_grid(grid, 1., 2., math.pi / 2)
        self.assertEqual((rotated.info.width, rotated.info.height), (1, 2))
        self.assertAlmostEqual(rotated.info.origin.position.x, 1.)
        self.assertAlmostEqual(rotated.info.origin.position.y, 1.)
        self.assertEqual(list(rotated.data), [0, 100])
        self.assertEqual(grid.info.origin.position.x, -1.)


class DeliveryResultsTest(unittest.TestCase):
    def test_explicit_path_failures_are_unavailable(self):
        for code in (ComputePathToPose.Result.NO_VALID_PATH, ComputePathToPose.Result.GOAL_OCCUPIED):
            self.assertEqual(delivery.classify_result(GoalStatus.STATUS_ABORTED, code), 'unavailable')

    def test_technical_failures_are_not_unavailable(self):
        for code in (ComputePathToPose.Result.TF_ERROR, ComputePathToPose.Result.TIMEOUT,
                     ComputePathToPose.Result.INVALID_PLANNER, ComputePathToPose.Result.START_OCCUPIED):
            self.assertEqual(delivery.classify_result(GoalStatus.STATUS_ABORTED, code), 'error')

    def test_success_and_cancel(self):
        self.assertEqual(delivery.classify_result(GoalStatus.STATUS_SUCCEEDED, 0), 'arrived')
        self.assertEqual(delivery.classify_result(GoalStatus.STATUS_CANCELED, 208), 'canceled')

    def test_rotated_footprint_against_barrier(self):
        barrier = (-3., -2.75, .25, 2.5)
        self.assertFalse(scenario.overlaps_robot((-4., -3., 0.), barrier))
        self.assertTrue(scenario.overlaps_robot((-3.3, -3., 0.), barrier))
        self.assertFalse(scenario.overlaps_robot((-3., -1., 0.785), barrier))
        self.assertTrue(scenario.overlaps_robot((-3., -1.7, 0.785), barrier))


if __name__ == '__main__':
    unittest.main()
