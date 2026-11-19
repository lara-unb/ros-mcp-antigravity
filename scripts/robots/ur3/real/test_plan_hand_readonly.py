import importlib.util
import pathlib
import unittest
from types import SimpleNamespace

import numpy as np


path = pathlib.Path(__file__).with_name("plan_hand_readonly.py")
spec = importlib.util.spec_from_file_location("plan_hand_readonly", path)
module = importlib.util.module_from_spec(spec)
spec.loader.exec_module(module)


class ReadOnlyPlanTests(unittest.TestCase):
    def test_numeric_id_order_includes_ids_above_five(self):
        frames = ["k1_right_hand_10", "k1_right_hand_2", "k1_right_hand_7",
                  "k1_left_hand_1", "k1_right_hand_2_suffix"]
        self.assertEqual(module.candidate_hands(frames), [
            (2, "k1_right_hand_2"), (7, "k1_right_hand_7"), (10, "k1_right_hand_10")])

    def test_freshness_rejects_future_and_stale(self):
        stamp = SimpleNamespace(sec=10, nanosec=0)
        self.assertTrue(module.fresh(stamp, 10_500_000_000))
        self.assertFalse(module.fresh(stamp, 12_000_000_000))
        self.assertFalse(module.fresh(stamp, 9_000_000_000))

    def test_joint_order_and_invalid_messages(self):
        msg = SimpleNamespace(name=["b", "a"], position=[2.0, 1.0])
        self.assertEqual(module.joint_positions(msg, ["a", "b"]), [1.0, 2.0])
        msg.name = ["a", "a"]
        with self.assertRaises(ValueError):
            module.joint_positions(msg, ["a", "b"])
        msg.name = ["a", "b"]
        msg.position = [float("nan"), 1.0]
        with self.assertRaises(ValueError):
            module.joint_positions(msg, ["a", "b"])

    def test_snapshot_skips_stale_ids_and_selects_lowest_fresh(self):
        stamp = lambda sec: SimpleNamespace(sec=sec, nanosec=0)
        transform = lambda sec: SimpleNamespace(
            header=SimpleNamespace(stamp=stamp(sec)),
            transform=SimpleNamespace(translation=SimpleNamespace(x=1.0, y=2.0, z=3.0)),
        )

        class FakeBuffer:
            def all_frames_as_yaml(self):
                return "k1_right_hand_1: {}\nk1_right_hand_7: {}\nk1_right_hand_9: {}\n"

            def lookup_transform(self, parent, frame, when):
                self.assert_parent = parent
                return transform(8 if frame.endswith("_1") else 10)

        fake = SimpleNamespace(
            joints=SimpleNamespace(
                name=["joint"], position=[0.1],
                header=SimpleNamespace(stamp=stamp(10))),
            buffer=FakeBuffer(),
            get_clock=lambda: SimpleNamespace(
                now=lambda: SimpleNamespace(nanoseconds=10_500_000_000)),
        )
        user, frame, position, joints = module.ReadOnlySnapshot.snapshot(fake, ["joint"])
        self.assertEqual((user, frame), (7, "k1_right_hand_7"))
        np.testing.assert_array_equal(position, [1.0, 2.0, 3.0])
        self.assertEqual(joints, [0.1])

    def test_ik_and_trajectory_are_only_computed(self):
        controller = module.UR3AutonomousController()
        q = [-0.2, -1.2, 0.8, -1.1, 0.7, 0.3]
        hand = controller.forward_kinematics_tcp(q)[:3, 3]
        _, target, points, error = module.plan(controller, hand, q)
        self.assertLess(error, 0.005)
        self.assertTrue(np.allclose(points[0]["positions"], q))
        self.assertTrue(np.allclose(points[-1]["positions"], target))
        self.assertFalse(controller.connected)

    def test_unreachable_target_fails(self):
        controller = module.UR3AutonomousController()
        with self.assertRaisesRegex(RuntimeError, "nao encontrou solucao"):
            module.plan(controller, np.array([10.0, 10.0, 10.0]), [0.0] * 6)


if __name__ == "__main__":
    unittest.main()
