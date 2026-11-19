import asyncio
import json
import unittest

import numpy as np

from execute_hand_trajectory import (
    DEFAULT_TARGET, execution_limit, hold_position, run_topic, standoff_target, start_matches,
)
from plan_hand_readonly import UR3AutonomousController, plan


class RecordingSocket:
    def __init__(self):
        self.messages = []

    async def send(self, message):
        self.messages.append(json.loads(message))


class FakeController:
    """Publica trajetorias e finge que o robo alcanca o alvo apos `arrive_after` leituras."""

    def __init__(self, start, target, arrive_after=None):
        self.connected = True
        self.current_joints = list(start)
        self.target = list(target)
        self.arrive_after = arrive_after
        self.published = []

    async def publish_trajectory(self, points):
        self.published.append(points)
        if self.arrive_after is not None:
            asyncio.get_running_loop().call_later(self.arrive_after, self._arrive)

    def _arrive(self):
        self.current_joints = list(self.target)


class ExecutionHelperTests(unittest.TestCase):
    def test_default_target_is_reachable_from_home(self):
        home = [0.0, -1.5708, 0.0, -1.5708, 0.0, 0.0]
        controller = UR3AutonomousController()
        _, target_q, trajectory, error = plan(controller, np.array(DEFAULT_TARGET), home)
        self.assertLess(error, 0.005)
        self.assertEqual(len(target_q), 6)
        self.assertFalse(controller.connected)

    def test_limit_accounts_for_speed_scale(self):
        self.assertAlmostEqual(execution_limit(21.27, 0.27), 21.27 / 0.27 * 1.5 + 10.0)
        self.assertGreater(execution_limit(21.27, 0.27), 21.27 / 0.27)

    def test_hold_position_publishes_current_pose_with_zero_velocity(self):
        controller = FakeController([0.1] * 6, [0.0] * 6)
        self.assertTrue(asyncio.run(hold_position(controller)))
        point = controller.published[0][0]
        self.assertEqual(point["positions"], [0.1] * 6)
        self.assertEqual(point["velocities"], [0.0] * 6)
        controller.connected = False
        self.assertFalse(asyncio.run(hold_position(controller)))

    def test_topic_run_returns_when_target_is_reached(self):
        controller = FakeController([0.0] * 6, [1.0] * 6, arrive_after=2.5)
        asyncio.run(run_topic(controller, [{"positions": [1.0] * 6}], [1.0] * 6, limit=10))
        self.assertEqual(len(controller.published), 1)

    def test_topic_run_holds_position_on_timeout(self):
        controller = FakeController([0.0] * 6, [1.0] * 6)
        with self.assertRaises(RuntimeError):
            asyncio.run(run_topic(controller, [{"positions": [1.0] * 6}], [1.0] * 6, limit=0.5))
        self.assertEqual(len(controller.published), 2)
        self.assertEqual(controller.published[1][0]["positions"], [0.0] * 6)

    def test_start_pose_tolerance(self):
        planned = [0.0, -1.5, 0.0, -1.5, 0.0, 0.0]
        self.assertTrue(start_matches(planned, planned))
        self.assertTrue(start_matches([0.01] + planned[1:], planned))
        self.assertFalse(start_matches([0.05] + planned[1:], planned))
        self.assertFalse(start_matches([float("nan")] + planned[1:], planned))
        self.assertFalse(start_matches(planned[:5], planned))

    def test_standoff(self):
        start, hand = np.array([0.0, 0.0, 0.0]), np.array([0.0, 1.0, 0.0])
        np.testing.assert_allclose(standoff_target(start, hand, 0.0), hand)
        np.testing.assert_allclose(standoff_target(start, hand, 0.25), [0.0, 0.75, 0.0])
        with self.assertRaises(ValueError):
            standoff_target(start, hand, 1.0)
        with self.assertRaises(ValueError):
            standoff_target(start, hand, -0.1)

    def test_goal_id_is_used_and_can_be_cancelled(self):
        async def scenario():
            controller = UR3AutonomousController()
            controller.ws = RecordingSocket()
            controller.connected = True
            trajectory = [{"positions": [0.0] * 6, "time_from_start": {"sec": 1, "nanosec": 0}}]
            result = await controller.send_trajectory_action(trajectory, timeout=0.05, goal_id="meu_goal")
            await controller.cancel_trajectory_action("meu_goal")
            return result, controller.ws.messages

        result, messages = asyncio.run(scenario())
        self.assertFalse(result["success"])
        self.assertEqual(messages[0]["op"], "send_action_goal")
        self.assertEqual(messages[0]["id"], "meu_goal")
        self.assertEqual(messages[1]["op"], "cancel_action_goal")
        self.assertEqual(messages[1]["id"], "meu_goal")
        self.assertEqual(messages[1]["action"], "/scaled_joint_trajectory_controller/follow_joint_trajectory")


if __name__ == "__main__":
    unittest.main()
