import unittest
from unittest.mock import patch

import numpy as np
from visualization_msgs.msg import Marker

from visualize_recorded_plan import (
    RECORDED_HAND,
    RECORDED_JOINTS,
    UR3AutonomousController,
    make_markers,
    parse_plan_arguments,
    plan,
)


class VisualizationTests(unittest.TestCase):
    def test_explicit_and_incomplete_plan_arguments(self):
        args = ["viewer", "--hand", "-0.129", "-0.6173", "0.413",
                "--joints", "-0.0077", "-1.5665", "0.0096", "-1.5637", "-0.0059", "-0.0031"]
        with patch("sys.argv", args):
            hand, joints = parse_plan_arguments()
        controller = UR3AutonomousController()
        _, _, trajectory, _ = plan(controller, hand, joints)
        markers = make_markers(controller, trajectory, hand).markers
        np.testing.assert_allclose(
            [markers[2].pose.position.x, markers[2].pose.position.y, markers[2].pose.position.z],
            hand,
        )
        self.assertFalse(controller.connected)
        with patch("sys.argv", ["viewer", "--hand", "1", "2", "3"]):
            with self.assertRaises(SystemExit):
                parse_plan_arguments()

    def test_recorded_target_generates_markers(self):
        controller = UR3AutonomousController()
        _, _, trajectory, _ = plan(controller, RECORDED_HAND, RECORDED_JOINTS)
        markers = make_markers(controller, trajectory, RECORDED_HAND).markers
        self.assertEqual([m.type for m in markers], [Marker.LINE_STRIP, Marker.LINE_LIST, Marker.SPHERE])
        self.assertTrue(all(m.header.frame_id == "base" for m in markers))
        self.assertEqual(len(markers[0].points), len(trajectory))
        self.assertEqual(len(markers[1].points), 11 * 7 * 2)
        np.testing.assert_allclose(
            [markers[0].points[-1].x, markers[0].points[-1].y, markers[0].points[-1].z],
            RECORDED_HAND, atol=0.005,
        )
        self.assertFalse(controller.connected)

    def test_empty_trajectory_rejected(self):
        with self.assertRaises(ValueError):
            make_markers(UR3AutonomousController(), [], RECORDED_HAND)


if __name__ == "__main__":
    unittest.main()
