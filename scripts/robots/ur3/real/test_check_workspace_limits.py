import unittest

import numpy as np

from check_workspace_limits import BACK_Y, TABLE_Y_MAX, gripper_triangles, table_clearance


def triangle(*points):
    return np.array([points], dtype=float)


class WorkspaceLimitTests(unittest.TestCase):
    def test_table_clearance_uses_only_points_over_table(self):
        over = triangle([0, 0, 0.05], [0, 0.01, 0.07], [0.01, 0, 0.09])
        beyond_edge = triangle([0, TABLE_Y_MAX + 0.1, -0.5], [0, TABLE_Y_MAX + 0.2, -0.4],
                               [0.01, TABLE_Y_MAX + 0.1, -0.3])
        self.assertAlmostEqual(table_clearance(over), 0.05)
        self.assertEqual(table_clearance(beyond_edge), np.inf)

    def test_edge_crossing_table_edge_is_evaluated_at_the_edge(self):
        crossing = triangle([0, TABLE_Y_MAX - 0.1, 0.10], [0, TABLE_Y_MAX + 0.1, -0.10],
                            [0.01, TABLE_Y_MAX - 0.1, 0.10])
        self.assertAlmostEqual(table_clearance(crossing), 0.0, places=6)

    def test_gripper_box_dimensions(self):
        points = gripper_triangles()[:, 0, :]
        np.testing.assert_allclose(points.min(axis=0), [-0.0745, -0.0745, 0.0])
        np.testing.assert_allclose(points.max(axis=0), [0.0745, 0.0745, 0.213])

    def test_back_plane_is_at_the_rear_edge_of_the_base(self):
        self.assertAlmostEqual(BACK_Y, -0.064)


if __name__ == "__main__":
    unittest.main()
