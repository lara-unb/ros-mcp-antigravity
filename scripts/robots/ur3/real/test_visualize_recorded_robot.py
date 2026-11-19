import unittest

from visualize_recorded_robot import anchor_link, trajectory_index


class GhostAnimationTests(unittest.TestCase):
    def test_anchor_uses_urdf_root_not_a_child_with_an_existing_parent(self):
        description = """<robot name="test">
          <link name="world"/><link name="base_link"/>
          <joint name="base_joint" type="fixed">
            <parent link="world"/><child link="base_link"/>
            <origin xyz="0 0 0" rpy="0 0 0"/>
          </joint>
        </robot>"""
        self.assertEqual(anchor_link(description), "world")
        self.assertEqual(anchor_link('<robot name="test"><link name="base_link"/></robot>'),
                         "base_link")
        with self.assertRaises(RuntimeError):
            anchor_link(description.replace('xyz="0 0 0"', 'xyz="1 0 0"'))

    def test_animation_includes_last_position_then_restarts(self):
        trajectory = [
            {"time_from_start": {"sec": 0, "nanosec": 0}},
            {"time_from_start": {"sec": 1, "nanosec": 0}},
            {"time_from_start": {"sec": 2, "nanosec": 0}},
        ]
        self.assertEqual(trajectory_index(trajectory, 0), 0)
        self.assertEqual(trajectory_index(trajectory, 1.5), 1)
        self.assertEqual(trajectory_index(trajectory, 3.9), 2)
        self.assertEqual(trajectory_index(trajectory, 4), 0)

    def test_invalid_trajectory(self):
        with self.assertRaises(ValueError):
            trajectory_index([], 0)


if __name__ == "__main__":
    unittest.main()
