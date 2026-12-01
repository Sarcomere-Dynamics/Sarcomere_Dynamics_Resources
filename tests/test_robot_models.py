"""Tests for ArtusAPI.robot.Robot model selection (no bus)."""

import unittest

from artusapi.common.artus_protocol_robots import ROBOT_EFFORT, ROBOT_SPEED
from artusapi.robot import Robot


class TestRobotModels(unittest.TestCase):
    """Verifies Robot instantiates the correct subclass for each robot/hand combination."""

    def test_artus_lite_left(self):
        """Verifies artus_lite/left resolves to a 16-joint robot model."""
        r = Robot(robot_type="artus_lite", hand_type="left")
        self.assertEqual(r.robot_type, "artus_lite")
        self.assertEqual(r.robot.number_of_joints, 16)

    def test_artus_lite_plus_right(self):
        """Verifies artus_lite_plus/right resolves to a robot model."""
        r = Robot(robot_type="artus_lite_plus", hand_type="right")
        self.assertIsNotNone(r.robot)

    def test_artus_talos_right(self):
        """Verifies artus_talos/right resolves to a robot model."""
        r = Robot(robot_type="artus_talos", hand_type="right")
        self.assertIsNotNone(r.robot)

    def test_artus_scorpion(self):
        """Verifies artus_scorpion/left resolves to a robot model."""
        r = Robot(robot_type="artus_scorpion", hand_type="left")
        self.assertIsNotNone(r.robot)

    def test_artus_dex_left(self):
        """Verifies artus_dex/left resolves to a robot model."""
        r = Robot(robot_type="artus_dex", hand_type="left")
        self.assertIsNotNone(r.robot)

    def test_effort_ranges_come_from_the_protocol_definitions(self):
        """Verifies Dex, Talos and Scorpion take effort kind, unit and ranges from ROBOT_EFFORT."""
        for robot_type, key in (
            ("artus_dex", "dex"),
            ("artus_talos", "talos"),
            ("artus_scorpion", "scorpion"),
        ):
            robot = Robot(robot_type=robot_type, hand_type="left").robot
            effort = ROBOT_EFFORT[key]
            self.assertEqual(robot.effort_kind, effort["kind"])
            self.assertEqual(robot.effort_unit, effort["unit"])
            self.assertEqual(len(robot.hand_joints), len(effort["joints"]))
            for generated in effort["joints"]:
                joint = robot.hand_joints[generated["name"]]
                self.assertEqual(joint.index, generated["index"], generated["name"])
                self.assertEqual(joint.max_force, generated["max"])
                self.assertEqual(joint.default_force, generated["default"])
                self.assertEqual(joint.min_force, 0.0)
            self.assertEqual(robot.max_force, max(j["max"] for j in effort["joints"]))
            self.assertEqual(
                robot.default_force, min(j["default"] for j in effort["joints"])
            )

    def test_speed_ranges_come_from_the_protocol_definitions(self):
        """Verifies Dex, Talos and Scorpion take speed unit and ranges from ROBOT_SPEED."""
        for robot_type, key in (
            ("artus_dex", "dex"),
            ("artus_talos", "talos"),
            ("artus_scorpion", "scorpion"),
        ):
            robot = Robot(robot_type=robot_type, hand_type="left").robot
            speed = ROBOT_SPEED[key]
            self.assertEqual(robot.speed_unit, speed["unit"])
            for generated in speed["joints"]:
                joint = robot.hand_joints[generated["name"]]
                self.assertEqual(joint.max_velocity, generated["max"])
                self.assertEqual(joint.default_velocity, generated["default"])
                self.assertEqual(joint.min_velocity, 0)
                self.assertLessEqual(joint.default_velocity, joint.max_velocity)
            self.assertEqual(robot.max_velocity, max(j["max"] for j in speed["joints"]))
            self.assertEqual(
                robot.default_velocity, min(j["default"] for j in speed["joints"])
            )

    def test_talos_effort_is_joint_torque(self):
        """Verifies Talos effort is joint torque in Nm, no longer the 2..40 N fingertip range."""
        robot = Robot(robot_type="artus_talos", hand_type="right").robot
        self.assertEqual((robot.effort_kind, robot.effort_unit), ("torque", "Nm"))
        self.assertLess(robot.max_force, 2.0)

    def test_check_joint_forces_clamps_per_joint(self):
        """Verifies _check_joint_forces clamps each value to its own joint's range."""
        robot = Robot(robot_type="artus_dex", hand_type="left").robot
        clamped = robot._check_joint_forces([99.0] * robot.number_of_joints)
        for joint in robot.hand_joints.values():
            self.assertEqual(clamped[joint.index], joint.max_force)
        self.assertEqual(
            robot._check_joint_forces([-1.0] * robot.number_of_joints)[0], 0.0
        )

    def test_unknown_robot_raises(self):
        """Verifies an unrecognized robot_type raises ValueError."""
        with self.assertRaises(ValueError):
            Robot(robot_type="not_a_robot", hand_type="left")

    def test_unknown_hand_raises(self):
        """Verifies an unrecognized hand_type raises ValueError."""
        with self.assertRaises(ValueError):
            Robot(robot_type="artus_lite", hand_type="both")


if __name__ == "__main__":
    unittest.main()
