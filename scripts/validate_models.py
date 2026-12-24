#!/usr/bin/env python3
"""Expand and validate the three Xacro entry points without launching a simulator."""
from pathlib import Path
import sys
import xml.etree.ElementTree as ET

import xacro

URDF_DIR = Path(__file__).resolve().parents[1] / "src/my_robot_description/urdf"
MOBILE_LINKS = {"base_footprint", "base_link", "left_wheel_link", "right_wheel_link", "middle_wheel_link"}
WHEEL_JOINTS = {"base_left_wheel_joint", "base_right_wheel_joint"}
ARM_LINKS = {"arm_base_link", "forearm_link", "hand_link"}
ARM_JOINTS = {"base_forearm_joint", "forearm_hand_joint"}

MODELS = {
    "my_robot.urdf.xacro": (
        "base_footprint", MOBILE_LINKS | {"camera_link", "camera_link_optical"}, WHEEL_JOINTS
    ),
    "robotics_arm.xacro": ("world", ARM_LINKS | {"world", "base_footprint"}, ARM_JOINTS),
    "mobile_manipulator.xacro": ("base_footprint", MOBILE_LINKS | ARM_LINKS | {"camera_link", "camera_link_optical"}, WHEEL_JOINTS | ARM_JOINTS),
}


def validate(path, expected_root, expected_links, expected_moving):
    robot = ET.fromstring(xacro.process_file(str(path)).toxml())
    links = [element.attrib["name"] for element in robot.findall("link")]
    joint_elements = robot.findall("joint")
    joint_names = [element.attrib["name"] for element in joint_elements]
    assert len(links) == len(set(links)), "Duplicate link name"
    assert len(joint_names) == len(set(joint_names)), "Duplicate joint name"
    assert set(links) == expected_links, f"Unexpected link set: {set(links) ^ expected_links}"
    moving = {element.attrib["name"] for element in joint_elements if element.attrib["type"] != "fixed"}
    assert moving == expected_moving, f"Unexpected moving joints: {moving ^ expected_moving}"
    connections = [
        (element.find("parent").attrib["link"], element.find("child").attrib["link"])
        for element in joint_elements
    ]
    assert all(parent in links and child in links for parent, child in connections), "Missing parent or child link"
    children = [child for _, child in connections]
    assert len(children) == len(set(children)), "Link with multiple parents"
    assert set(links) - set(children) == {expected_root}, "Incorrect root frame"

    visited = {expected_root}
    while True:
        next_visited = visited | {child for parent, child in connections if parent in visited}
        if next_visited == visited:
            break
        visited = next_visited
    assert visited == set(links), "Disconnected links or cycle"
    plugins = robot.findall("gazebo/plugin")
    joint_publishers = [p for p in plugins if p.get("name") == "gz::sim::systems::JointStatePublisher"]
    assert len(joint_publishers) == 1, "Exactly one Gazebo joint-state publisher is required"
    feedback_joints = {j.text for j in joint_publishers[0].findall("joint_name")}
    assert feedback_joints == expected_moving, f"Incomplete joint feedback: {feedback_joints ^ expected_moving}"
    drive_plugins = [p for p in plugins if p.get("name") == "gz::sim::systems::DiffDrive"]
    assert len(drive_plugins) == int(bool(expected_moving & WHEEL_JOINTS)), "Unexpected mobile-drive plugins"
    if drive_plugins:
        assert {drive_plugins[0].findtext("left_joint"), drive_plugins[0].findtext("right_joint")} == WHEEL_JOINTS
    arm_controllers = [p for p in plugins if p.get("name") == "gz::sim::systems::JointPositionController"]
    assert len(arm_controllers) == len(expected_moving & ARM_JOINTS), "Unexpected arm controller count"
    controlled_joints = {p.findtext("joint_name") for p in arm_controllers}
    assert controlled_joints == expected_moving & ARM_JOINTS, "Arm controllers do not match the arm joints"
    cameras = robot.findall("gazebo/sensor[@type='camera']")
    assert len(cameras) == int("camera_link" in expected_links), "Unexpected camera sensor count"
    print(f"PASS {path.name}: {len(links)} links, {len(joint_names)} joints; root={expected_root}")


def main():
    failed = False
    for name, (expected_root, expected_links, expected_moving) in MODELS.items():
        try:
            validate(URDF_DIR / name, expected_root, expected_links, expected_moving)
        except Exception as exc:
            failed = True
            print(f"FAIL {name}: {exc}", file=sys.stderr)
    return int(failed)


if __name__ == "__main__":
    sys.exit(main())
