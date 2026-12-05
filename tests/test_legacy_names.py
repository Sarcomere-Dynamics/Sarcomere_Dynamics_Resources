"""Public names of artusapi v3.0.3 that later releases renamed keep working.

A patch release must not break code written for an earlier 3.0.x. Every
name here was public in v3.0.3; each test checks that the old name still
reaches the value or method that replaced it. Remove a name only in a
major release.
"""

import unittest
import warnings

from artusapi.robot import Robot
from tests.mocks import build_api

# (robot_type, hand_type) of every robot model
ROBOTS = (
    ("artus_lite", "left"),
    ("artus_lite_plus", "left"),
    ("artus_talos", "right"),
    ("artus_scorpion", "left"),
    ("artus_dex", "right"),
)

# v3.0.3 joint attribute -> the attribute that replaced it
JOINT_RENAMES = {
    "target_force": "target_effort",
    "feedback_force": "feedback_effort",
    "max_force": "max_effort",
    "min_force": "min_effort",
    "default_force": "default_effort",
}

# v3.0.3 robot-wide attribute -> the attribute that replaced it
ROBOT_RENAMES = {
    "max_force": "max_effort",
    "min_force": "min_effort",
    "default_force": "default_effort",
}

# v3.0.3 public ArtusAPI method -> the internal method it became
API_RENAMES = {
    "helper_fill_dict_from_feedback_data": "_helper_fill_dict_from_feedback_data",
    "helper_fill_dict_from_fingertip_forces": "_helper_fill_dict_from_fingertip_forces",
    "helper_decode_fault_record": "_helper_decode_fault_record",
    "helper_fill_dict_from_motor_data": "_helper_fill_dict_from_motor_data",
    "string_to_registers": "_string_to_registers",
}


class TestPackageExports(unittest.TestCase):
    """Verifies the package still exports what v3.0.3 exported."""

    def test_v303_exports(self):
        """Verifies ArtusConfig and copy_default_config import from artusapi."""
        import artusapi
        from artusapi import ArtusAPI, ArtusConfig, copy_default_config

        self.assertTrue(callable(copy_default_config))
        self.assertIsInstance(ArtusConfig, type)
        self.assertIsInstance(ArtusAPI, type)
        self.assertEqual(
            set(artusapi.__all__), {"ArtusAPI", "ArtusConfig", "copy_default_config"}
        )


class TestEffortAttributeAliases(unittest.TestCase):
    """Verifies the v3.0.3 *_force attributes read and write the *_effort ones."""

    def test_joint_aliases_read_the_new_attribute(self):
        """Verifies every joint's old name reads the same value as its new name."""
        for robot_type, hand_type in ROBOTS:
            robot = Robot(robot_type=robot_type, hand_type=hand_type).robot
            for joint_name, joint in robot.hand_joints.items():
                for old, new in JOINT_RENAMES.items():
                    with self.subTest(robot=robot_type, joint=joint_name, name=old):
                        self.assertEqual(getattr(joint, old), getattr(joint, new))

    def test_joint_aliases_write_the_new_attribute(self):
        """Verifies writing an old name on a joint changes its new name."""
        robot = Robot(robot_type="artus_scorpion", hand_type="left").robot
        joint = next(iter(robot.hand_joints.values()))
        for value, (old, new) in enumerate(JOINT_RENAMES.items(), start=1):
            with self.subTest(name=old):
                setattr(joint, old, value)
                self.assertEqual(getattr(joint, new), value)

    def test_robot_aliases_read_and_write_the_new_attribute(self):
        """Verifies every robot's old range names track the new ones both ways."""
        for robot_type, hand_type in ROBOTS:
            robot = Robot(robot_type=robot_type, hand_type=hand_type).robot
            for old, new in ROBOT_RENAMES.items():
                with self.subTest(robot=robot_type, name=old):
                    self.assertEqual(getattr(robot, old), getattr(robot, new))
                    setattr(robot, old, 7.5)
                    self.assertEqual(getattr(robot, new), 7.5)

    def test_aliases_do_not_warn(self):
        """Verifies attribute aliases are silent: a control loop may read them every cycle."""
        robot = Robot(robot_type="artus_dex", hand_type="right").robot
        joint = next(iter(robot.hand_joints.values()))
        with warnings.catch_warnings():
            warnings.simplefilter("error")
            for old in JOINT_RENAMES:
                getattr(joint, old)
            for old in ROBOT_RENAMES:
                getattr(robot, old)


class TestArtusAPIMethodAliases(unittest.TestCase):
    """Verifies the v3.0.3 public ArtusAPI helpers still work and warn."""

    def test_old_methods_are_the_internal_ones(self):
        """Verifies each old method name calls the method that replaced it, with a DeprecationWarning."""
        api, _ = build_api(robot_type="artus_dex", hand_type="right")
        for old, new in API_RENAMES.items():
            with self.subTest(name=old):
                with warnings.catch_warnings(record=True) as caught:
                    warnings.simplefilter("always")
                    method = getattr(api, old)
                self.assertEqual(method, getattr(api, new))
                self.assertTrue(
                    any(issubclass(w.category, DeprecationWarning) for w in caught)
                )

    def test_string_to_registers_still_works_on_the_class(self):
        """Verifies the v3.0.3 staticmethod is callable on the class and on an instance."""
        from artusapi import ArtusAPI

        api, _ = build_api()
        with warnings.catch_warnings():
            warnings.simplefilter("ignore", DeprecationWarning)
            self.assertEqual(ArtusAPI.string_to_registers("AB"), [0x4142])
            self.assertEqual(api.string_to_registers("A"), [0x4100])

    def test_decode_fault_record_gives_the_same_result(self):
        """Verifies a legacy helper call returns what the internal one returns."""
        api, _ = build_api(robot_type="artus_dex", hand_type="right")
        words = [0, 0, 0, 0, 0]
        with warnings.catch_warnings():
            warnings.simplefilter("ignore", DeprecationWarning)
            self.assertEqual(
                api.helper_decode_fault_record(words),
                api._helper_decode_fault_record(words),
            )


if __name__ == "__main__":
    unittest.main()
