"""Tests for ArtusAPI.robot.Robot model selection (no bus)."""

import logging
import unittest
import warnings

from artusapi.common.artus_protocol_robots import ROBOT_EFFORT, ROBOT_SPEED
from artusapi.robot import Robot


class TestRobotModels(unittest.TestCase):
    """Verifies Robot instantiates the correct subclass for each robot/hand combination."""

    def test_artus_lite_left(self):
        """Verifies artus_lite/left resolves to a 16-joint robot model."""
        r = Robot(robot_type="artus_lite", hand_type="left")
        self.assertEqual(r.robot_type, "artus_lite")
        self.assertEqual(r.robot.number_of_joints, 16)
        self.assertEqual(r.robot.default_force, r.robot.default_effort)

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
                self.assertEqual(joint.max_effort, generated["max"])
                self.assertEqual(joint.default_effort, generated["default"])
                self.assertEqual(joint.min_effort, 0.0)
            self.assertEqual(robot.max_effort, max(j["max"] for j in effort["joints"]))
            self.assertEqual(
                robot.default_effort, min(j["default"] for j in effort["joints"])
            )
            self.assertEqual(robot.default_force, robot.default_effort)
            for joint in robot.hand_joints.values():
                self.assertEqual(joint.default_force, joint.default_effort)

    def test_default_force_is_legacy_alias_of_default_effort(self):
        """Verifies default_force reads and writes default_effort on joint and robot."""
        robot = Robot(robot_type="artus_dex", hand_type="left").robot
        joint = next(iter(robot.hand_joints.values()))
        original = joint.default_effort
        joint.default_force = original + 1
        self.assertEqual(joint.default_effort, original + 1)
        self.assertEqual(joint.default_force, joint.default_effort)
        robot.default_force = 3.5
        self.assertEqual(robot.default_effort, 3.5)
        self.assertEqual(robot.default_force, robot.default_effort)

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
        self.assertLess(robot.max_effort, 2.0)

    def test_check_joint_effort_clamps_per_joint(self):
        """Verifies _check_joint_effort clamps each value to its own joint's range."""
        robot = Robot(robot_type="artus_dex", hand_type="left").robot
        clamped = robot._check_joint_effort([99.0] * robot.number_of_joints)
        for joint in robot.hand_joints.values():
            self.assertEqual(clamped[joint.index], joint.max_effort)
        self.assertEqual(
            robot._check_joint_effort([-1.0] * robot.number_of_joints)[0], 0.0
        )

    def test_check_joint_forces_is_legacy_alias(self):
        """Verifies _check_joint_forces still clamps and warns as legacy."""
        robot = Robot(robot_type="artus_dex", hand_type="left").robot
        with warnings.catch_warnings(record=True) as caught:
            warnings.simplefilter("always")
            clamped = robot._check_joint_forces([99.0] * robot.number_of_joints)
        for joint in robot.hand_joints.values():
            self.assertEqual(clamped[joint.index], joint.max_effort)
        self.assertTrue(any(issubclass(w.category, DeprecationWarning) for w in caught))

    def test_target_effort_and_target_force_both_accepted(self):
        """Verifies joint dicts accept target_effort or the legacy target_force."""
        robot = Robot(robot_type="artus_lite", hand_type="left").robot
        name = robot.joint_names[0]
        self.assertEqual(
            robot.set_joint_targets_by_name({name: {"target_force": 1.25}}),
            0b1,
        )
        self.assertEqual(robot.hand_joints[name].target_effort, 1.25)
        self.assertEqual(
            robot.set_joint_targets_by_name({name: {"target_effort": 0.4}}),
            0b1,
        )
        self.assertEqual(robot.hand_joints[name].target_effort, 0.4)

    def test_target_effort_wins_when_both_keys_are_present(self):
        """Verifies target_effort is used when a dict also has target_force."""
        robot = Robot(robot_type="artus_lite", hand_type="left").robot
        name = robot.joint_names[0]
        robot.set_joint_targets_by_name(
            {name: {"target_force": 9.0, "target_effort": 0.5}}
        )
        self.assertEqual(robot.hand_joints[name].target_effort, 0.5)

    def test_scorpion_accepts_target_effort(self):
        """Verifies the Scorpion gripper path accepts target_effort."""
        robot = Robot(
            robot_type="artus_scorpion",
            hand_type="left",
            logger=logging.getLogger("test_scorpion_effort"),
        ).robot
        self.assertEqual(
            robot.set_joint_targets_by_name({"gripper_joint": {"target_effort": 12.0}}),
            0b1,
        )
        self.assertEqual(robot.hand_joints["gripper_joint"].target_effort, 12.0)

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
