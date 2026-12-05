"""
Sarcomere Dynamics Software License Notice
------------------------------------------
This software is developed by Sarcomere Dynamics Inc. for use with the ARTUS family of robotic products,
including ARTUS Lite, ARTUS+, ARTUS Dex, and Hyperion.

Copyright (c) 2023–2026, Sarcomere Dynamics Inc. All rights reserved.

Licensed under the Sarcomere Dynamics Software License.
See the LICENSE file in the repository for full details.
"""

"""ARTUS Dex demo that cycles through the numbered hand poses.

Loads the robot configuration, connects to and wakes the configured hand,
then loops forever: grasp_open.json first, followed by every
data/hand_poses/<n>_*.json in increasing numerical order, including the
wrist poses (10-14). Every joint is commanded at TARGET_VELOCITY and
TARGET_FORCE. After each pose the joint temperatures and forces are read
back and logged so the motors can be monitored. Press Ctrl+C to put the hand to sleep and exit.
"""
# ------------------------------------------------------------------------------
# ---------------------------- Import Libraries --------------------------------
# ------------------------------------------------------------------------------
import json
import os
import re
import sys
import time

PROJECT_ROOT = os.path.dirname(
    os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
)
# first on the path: the repository's artusapi, not a pip-installed copy
sys.path.insert(0, PROJECT_ROOT)

from artusapi import ArtusAPI

# ------------------------------------------------------------------------------
# ------------------------------- Parameters -----------------------------------
# ------------------------------------------------------------------------------
HAND_POSES_PATH = os.path.join(PROJECT_ROOT, "data", "hand_poses")
TARGET_VELOCITY = 300  # deg/s
TARGET_FORCE = 8  # N
HOLD_TIME = 0.0  # seconds to hold each pose after the motion should finish
OPEN_HOLD_TIME = 3.0  # seconds to hold grasp_open.json


def get_pose_sequence(hand_poses_path: str) -> list:
    """Builds the ordered list of pose files to cycle through.

    Args:
        hand_poses_path: Directory containing the hand pose JSON files.

    Returns:
        List of pose file paths: grasp_open.json followed by every file
        starting with a number, sorted by that number.
    """
    numbered = []
    for file_name in os.listdir(hand_poses_path):
        match = re.match(r"^(\d+)_.*\.json$", file_name)
        if match:
            numbered.append((int(match.group(1)), file_name))
    numbered.sort()
    return [os.path.join(hand_poses_path, "grasp_open.json")] + [
        os.path.join(hand_poses_path, file_name) for _, file_name in numbered
    ]


def load_pose(pose_file: str) -> dict:
    """Loads a pose file and sets the demo velocity and force on every joint.

    Args:
        pose_file: Path to a hand pose JSON file.

    Returns:
        Joint dict ready for ArtusAPI.set_joint_targets.
    """
    with open(pose_file, "r") as file:
        pose_dict = json.load(file)
    for key in pose_dict:
        pose_dict[key]["target_velocity"] = TARGET_VELOCITY
        pose_dict[key]["target_force"] = TARGET_FORCE
    return pose_dict


def motion_time(pose_dict: dict, last_angles: dict) -> float:
    """Estimates how long the move to pose_dict takes at its commanded velocity.

    Args:
        pose_dict: Joint dict about to be sent.
        last_angles: Most recent known angle per joint name.

    Returns:
        Seconds for the largest joint move to complete.
    """
    return max(
        abs(value["target_angle"] - last_angles.get(name, 0)) / value["target_velocity"]
        for name, value in pose_dict.items()
    )


def log_motor_feedback(artusapi, logger):
    """Reads joint temperatures and forces and logs the peak of each.

    The API logs the full per-joint values on every read; this adds a
    one-line summary so a hot or heavily loaded joint is easy to spot.

    Args:
        artusapi: Connected, awake ArtusAPI instance.
        logger: Logger to write the summary to.
    """
    temperatures = artusapi.get_joint_temperatures()
    efforts = artusapi.get_joint_effort()
    if not temperatures or not efforts:
        logger.warning("Motor feedback unavailable")
        return
    hottest = max(temperatures, key=temperatures.get)
    strongest = max(efforts, key=lambda name: abs(efforts[name]))
    logger.info(
        f"Motor monitor: max temperature {temperatures[hottest]} C on {hottest}"
        f" | max effort {efforts[strongest]:.2f} on {strongest}"
    )


# -------------------------------------------------------------------------------
# --------------------------------- Example -------------------------------------
# -------------------------------------------------------------------------------
def main():
    """Connects to the configured hand and loops through the pose sequence."""
    # Load the configuration file (logger comes from the YAML logging section)
    artusapi = ArtusAPI()
    logger = artusapi.config.logger

    pose_sequence = get_pose_sequence(HAND_POSES_PATH)
    logger.info(f"Pose sequence: {[os.path.basename(pose) for pose in pose_sequence]}")

    artusapi.wake_up(control_type=3)
    last_angles = artusapi.get_joint_angles() or {}

    while True:
        for pose_file in pose_sequence:
            pose_dict = load_pose(pose_file)
            logger.info(f"Sending {os.path.basename(pose_file)}")
            artusapi.set_joint_targets(pose_dict)
            hold_time = (
                OPEN_HOLD_TIME
                if os.path.basename(pose_file) == "grasp_open.json"
                else HOLD_TIME
            )
            time.sleep(motion_time(pose_dict, last_angles) + hold_time)
            log_motor_feedback(artusapi, logger)
            last_angles.update(
                {name: value["target_angle"] for name, value in pose_dict.items()}
            )


# ----------------------------------------------------------------------------------
# ---------------------------------- Main ------------------------------------------
# ----------------------------------------------------------------------------------
if __name__ == "__main__":
    main()
