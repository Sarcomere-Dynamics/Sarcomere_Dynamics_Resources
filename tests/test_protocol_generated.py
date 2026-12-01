"""Guards the protocol-generated modules copied into artusapi (no I/O beyond reading them).

These files are generated in the Sarcomere protocols repository and copied here by
tools/sync_protocols.py. They must never be edited by hand: the firmware is built from
the same source, so a value changed only here no longer matches the hand.
"""

import hashlib
import re
import unittest
from pathlib import Path

from artusapi.common import artus_protocol_robots

GENERATED = [Path(artus_protocol_robots.__file__)]
HASH_LINE = re.compile(r'^GENERATED_SHA256 = "([0-9a-f]*)"$', re.MULTILINE)

HOW_TO_CHANGE = (
    "{name} was edited by hand. It is generated: change robots.yaml / motors.yaml in the "
    "Sarcomere protocols repository (Sarcomere-Dynamics/artus_systems_protocols), run "
    "tools/gen_protocol.py there, then tools/sync_protocols.py here. Without access to "
    "that repository, revert the edit and open an issue."
)


class TestProtocolGenerated(unittest.TestCase):
    """Verifies the generated copies are exactly what the generator wrote."""

    def test_generated_files_are_unedited(self):
        """Recomputes each file's sha256 (stamp left empty) and compares it to the stamp."""
        for path in GENERATED:
            text = path.read_text()
            stamps = HASH_LINE.findall(text)
            self.assertEqual(
                len(stamps), 1, f"{path.name}: expected one GENERATED_SHA256 line"
            )
            blank = HASH_LINE.sub('GENERATED_SHA256 = ""', text)
            digest = hashlib.sha256(blank.encode("utf-8")).hexdigest()
            self.assertEqual(stamps[0], digest, HOW_TO_CHANGE.format(name=path.name))

    def test_every_robot_declares_its_effort(self):
        """Each robot gives a kind, a unit and one positive maximum per joint, in index order."""
        self.assertEqual(
            set(artus_protocol_robots.ROBOT_EFFORT), {"dex", "talos", "scorpion"}
        )
        for robot, effort in artus_protocol_robots.ROBOT_EFFORT.items():
            self.assertIn(
                (effort["kind"], effort["unit"]), {("torque", "Nm"), ("force", "N")}
            )
            joints = effort["joints"]
            self.assertEqual(
                [j["index"] for j in joints], list(range(len(joints))), robot
            )
            for joint in joints:
                self.assertGreater(joint["max"], 0.0, f"{robot} {joint['name']}")
                self.assertLessEqual(
                    abs(joint["default"]), joint["max"], f"{robot} {joint['name']}"
                )

    def test_effort_max_lookup(self):
        """effort_max returns the joint's maximum and rejects a joint the robot does not have."""
        dex = artus_protocol_robots.ROBOT_EFFORT["dex"]["joints"]
        self.assertEqual(
            artus_protocol_robots.effort_max("dex", dex[0]["name"]), dex[0]["max"]
        )
        with self.assertRaises(KeyError):
            artus_protocol_robots.effort_max("dex", "no_such_joint")

    def test_every_robot_declares_its_speed(self):
        """Each robot gives a speed unit and, per joint, a positive maximum and a default within it."""
        self.assertEqual(
            set(artus_protocol_robots.ROBOT_SPEED), {"dex", "talos", "scorpion"}
        )
        for robot, speed in artus_protocol_robots.ROBOT_SPEED.items():
            self.assertIn(speed["unit"], {"deg/s", "mm/s"})
            effort_names = [
                j["name"] for j in artus_protocol_robots.ROBOT_EFFORT[robot]["joints"]
            ]
            self.assertEqual([j["name"] for j in speed["joints"]], effort_names, robot)
            for joint in speed["joints"]:
                self.assertGreater(joint["max"], 0, f"{robot} {joint['name']}")
                self.assertLessEqual(
                    joint["default"], joint["max"], f"{robot} {joint['name']}"
                )
        first = artus_protocol_robots.ROBOT_SPEED["dex"]["joints"][0]
        self.assertEqual(
            artus_protocol_robots.speed_max("dex", first["name"]), first["max"]
        )


if __name__ == "__main__":
    unittest.main()
