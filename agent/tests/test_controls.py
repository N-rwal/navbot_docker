"""Unit tests for teleop/arm validation helpers (no ROS required)."""

from __future__ import annotations

import math
import unittest

from navbot_agent.controls import (
    clamp_teleop,
    gripper_block_reason,
    signed_dynamixel_effort,
    validate_arm_positions,
    validate_gripper,
)


class ControlValidationTest(unittest.TestCase):
    def test_teleop_clamps_and_defaults(self) -> None:
        cmd = clamp_teleop(10.0, -10.0, 5.0, None)
        self.assertTrue(cmd["clamped"])
        self.assertEqual(cmd["vx"], 0.3)
        self.assertEqual(cmd["vy"], -0.3)
        self.assertEqual(cmd["wz"], 1.0)
        self.assertEqual(cmd["ttl_ms"], 500)

    def test_teleop_ttl_bounds_and_nan(self) -> None:
        self.assertEqual(clamp_teleop(0.0, 0.0, 0.0, 1)["ttl_ms"], 50)
        self.assertEqual(clamp_teleop(0.0, 0.0, 0.0, 99999)["ttl_ms"], 2000)
        with self.assertRaises(ValueError):
            clamp_teleop(math.nan, 0.0, 0.0)

    def test_arm_positions_limits(self) -> None:
        self.assertEqual(
            validate_arm_positions([0.0, 0.1, -0.2, 1.0]),
            [0.0, 0.1, -0.2, 1.0])
        self.assertEqual(
            validate_arm_positions([3.126, -1.667, 1.506, 0.225]),
            [3.126, -1.667, 1.506, 0.225])
        with self.assertRaises(ValueError):
            validate_arm_positions([0.0, 2.0, 0.0, 0.0])
        with self.assertRaises(ValueError):
            validate_arm_positions([0.0, 0.0, 0.0])
        with self.assertRaises(ValueError):
            validate_arm_positions([0.0, 0.0, 0.0, math.inf])

    def test_gripper_bounds(self) -> None:
        self.assertEqual(
            validate_gripper(0.0, 10.0),
            {"position": 0.0, "max_effort": 10.0})
        with self.assertRaises(ValueError):
            validate_gripper(0.5)
        with self.assertRaises(ValueError):
            validate_gripper(0.0, 0.0)

    def test_signed_dynamixel_effort(self) -> None:
        self.assertEqual(signed_dynamixel_effort(0.0), 0.0)
        self.assertEqual(signed_dynamixel_effort(65531.0), -5.0)
        self.assertEqual(signed_dynamixel_effort(3.0), 3.0)
        self.assertIsNone(signed_dynamixel_effort(None))

    def test_gripper_blocks_increasing_effort_only(self) -> None:
        # Closing direction (last target below current position); effort high.
        reason = gripper_block_reason(
            0.002, -0.008, -0.005, 65236.0, critical=250.0)  # signed -300
        self.assertIsNotNone(reason)
        # Backing off toward open is allowed.
        self.assertIsNone(gripper_block_reason(
            0.002, 0.004, -0.005, 65236.0, critical=250.0))
        # Same target (hold) allowed; below threshold always allowed.
        self.assertIsNone(gripper_block_reason(
            0.002, -0.005, -0.005, 65236.0, critical=250.0))
        self.assertIsNone(gripper_block_reason(
            0.002, -0.008, -0.005, 0.0, critical=250.0))


if __name__ == "__main__":
    unittest.main()
