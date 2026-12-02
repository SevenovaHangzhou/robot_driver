#!/usr/bin/env python3

import unittest
import xml.etree.ElementTree as ET
from pathlib import Path


ROOT = Path(__file__).resolve().parents[2]
DESCRIPTION = ROOT / "src/description/robot_description"
MOBILE_URDF = DESCRIPTION / "urdf/robot_alfav3_mobile.urdf"


class TfContractTest(unittest.TestCase):
    def test_v3_robot_model_roots_at_base_footprint(self):
        robot = ET.parse(MOBILE_URDF).getroot()
        links = {link.attrib["name"] for link in robot.findall("link")}
        joints = {joint.attrib["name"]: joint for joint in robot.findall("joint")}

        self.assertEqual(robot.attrib["name"], "alfa_robot_v3")
        self.assertIn("chest_camera_left", links)
        self.assertEqual(joints["chest_camera_left_fixed"].find("child").get("link"), "chest_camera_left")
        self.assertIn("base_footprint", links)
        self.assertNotIn("world", links)
        base_joint = joints["base_footprint_to_base_link"]
        self.assertEqual(base_joint.attrib["type"], "fixed")
        self.assertEqual(base_joint.find("parent").attrib["link"], "base_footprint")
        self.assertEqual(base_joint.find("child").attrib["link"], "base_link")
        # Approved carriage assembly, expressed in metres in base_footprint.
        self.assertEqual(base_joint.find("origin").attrib["xyz"], "0.07478297093 0 0.37")
        self.assertEqual(base_joint.find("origin").attrib["rpy"], "0 0 0")

    def test_ten_cup_tcp_depth_and_orientation(self):
        robot = ET.parse(MOBILE_URDF).getroot()
        for side in ("left", "right"):
            joint = robot.find(f"joint[@name='{side}_tool0_fixed']")
            self.assertEqual(joint.find("parent").get("link"), f"{side}_link7")
            self.assertEqual(joint.find("child").get("link"), f"{side}_tool0")
            self.assertEqual(joint.find("origin").get("xyz"), "0 0 0.2087")
            self.assertEqual(joint.find("origin").get("rpy"), "0 0 -1.5707963267948966")

    def test_v3_control_joint_names_are_present_in_the_model_sources(self):
        robot = ET.parse(MOBILE_URDF).getroot()
        joints = {joint.attrib["name"]: joint for joint in robot.findall("joint")}
        expected = {
            "updown",
            "H1_joint",
            "H2_joint",
            *(f"right_joint{index}" for index in range(1, 8)),
            *(f"left_joint{index}" for index in range(1, 8)),
            *(f"steer{index}_joint" for index in range(1, 5)),
            *(f"wheel{index}_joint" for index in range(1, 5)),
            # Active suspension (robot_description 51b6b89): state only, rear steering below it.
            "suspension",
        }
        moving = {name for name, joint in joints.items() if joint.attrib["type"] != "fixed"}
        self.assertEqual(moving, expected)
        self.assertEqual(joints["updown"].attrib["type"], "prismatic")
        for index in range(1, 5):
            self.assertEqual(joints[f"wheel{index}_joint"].attrib["type"], "continuous")
            limit = joints[f"steer{index}_joint"].find("limit").attrib
            self.assertEqual(limit["lower"], "-2.356194490192345")
            self.assertEqual(limit["upper"], "2.356194490192345")


if __name__ == "__main__":
    unittest.main()
