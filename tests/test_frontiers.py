"""Regression cases for exploration goals, independent of the ROS runtime."""

from math import pi
from unittest import TestCase

from robot_fabric_navigation.frontiers import frontier_goal


def occupancy(*rows):
    return [dict(zip('.?#', (0, -1, 100)))[cell] for row in rows for cell in row]


class FrontierTests(TestCase):
    def test_selects_clear_goal_facing_unobserved_space(self):
        cells = occupancy(*(['.......??'] * 7))
        goal = frontier_goal(cells, 9, 7, 0.5, (0, 0, 0), (1.25, 1.75), 0.5, [])
        self.assertEqual(goal, (2.75, 1.75, 0.0))
        other = frontier_goal(cells, 9, 7, 0.5, (0, 0, 0), (1.25, 1.75), 0.5, [goal[:2]])
        self.assertIsNotNone(other)
        self.assertNotEqual(other[:2], goal[:2])

    def test_disconnected_unknown_areas_do_not_produce_goals(self):
        cells = occupancy(*(['...#...??'] * 7))
        self.assertIsNone(frontier_goal(cells, 9, 7, 0.5, (0, 0, 0), (1.25, 1.75), 0.5, []))

    def test_rotated_map_origin_rotates_goal_and_heading(self):
        cells = occupancy(*(['.......??'] * 7))
        goal = frontier_goal(cells, 9, 7, 0.5, (10, 20, pi / 2), (8.25, 21.25), 0.5, [])
        for actual, expected in zip(goal, (8.25, 22.75, pi / 2)):
            self.assertAlmostEqual(actual, expected)

    def test_no_goal_from_unknown_robot_pose_or_without_clearance(self):
        cells = occupancy('#########', *(['.......??'] * 3), '#########')
        self.assertIsNone(frontier_goal(cells, 9, 5, 0.5, (0, 0, 0), (3.75, 1.25), 0.5, []))
        self.assertIsNone(frontier_goal(cells, 9, 5, 0.5, (0, 0, 0), (1.25, 1.25), 1.0, []))
