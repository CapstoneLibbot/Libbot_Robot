from __future__ import annotations

import unittest
import xml.etree.ElementTree as ET
from pathlib import Path

import yaml


ROOT = Path(__file__).resolve().parents[1]
BRINGUP = ROOT / "ros2_ws" / "src" / "libot_bringup"


class Nav2ConfigurationTests(unittest.TestCase):
    def test_launch_uses_installed_trees_and_holds_navigation_lifecycle(self):
        launch = (BRINGUP / "launch" / "navigation.launch.py").read_text(encoding="utf-8")
        cmake = (BRINGUP / "CMakeLists.txt").read_text(encoding="utf-8")
        self.assertIn('"behavior_trees", "navigate_to_pose.xml"', launch)
        self.assertIn('"behavior_trees", "navigate_through_poses.xml"', launch)
        self.assertIn('LaunchConfiguration("autostart_navigation")', launch)
        self.assertIn('"autostart": ParameterValue(', launch)
        self.assertIn('"bt_navigator"', launch)
        self.assertIn("DIRECTORY launch config behavior_trees", cmake)
        config = (BRINGUP / "config" / "nav2.yaml").read_text(encoding="utf-8")
        self.assertIn("- navigate_to_pose", config)
        self.assertIn("- navigate_through_poses", config)
        self.assertIn(
            "default_nav_to_pose_bt_xml: /ros2_ws/src/libot_bringup/behavior_trees/navigate_to_pose.xml",
            config,
        )
        self.assertIn(
            "default_nav_through_poses_bt_xml: /ros2_ws/src/libot_bringup/behavior_trees/navigate_through_poses.xml",
            config,
        )

    def test_sonar_range_layer_marks_local_and_global_costmaps(self):
        config = yaml.safe_load(
            (BRINGUP / "config" / "nav2.yaml").read_text(encoding="utf-8")
        )
        global_params = config["global_costmap"]["global_costmap"]["ros__parameters"]
        self.assertEqual(global_params["update_frequency"], 4.0)
        self.assertEqual(global_params["publish_frequency"], 2.0)
        expected_topics = [
            "/range_limited/front",
            "/range_limited/left",
            "/range_limited/right",
            "/range_limited/rear",
        ]
        expected_plugins = {
            "local_costmap": ["obstacle_layer", "range_layer", "inflation_layer"],
            "global_costmap": [
                "static_layer",
                "obstacle_layer",
                "range_layer",
                "inflation_layer",
            ],
        }

        for costmap_name, plugins in expected_plugins.items():
            with self.subTest(costmap=costmap_name):
                params = config[costmap_name][costmap_name]["ros__parameters"]
                self.assertEqual(params["plugins"], plugins)
                layer = params["range_layer"]
                expected_plugin = (
                    "libot_range_layer::ExpiringRangeLayer"
                    if costmap_name == "global_costmap"
                    else "nav2_costmap_2d::RangeSensorLayer"
                )
                self.assertEqual(layer["plugin"], expected_plugin)
                if costmap_name == "global_costmap":
                    self.assertEqual(layer["observation_timeout"], 1.0)
                self.assertTrue(layer["enabled"])
                self.assertEqual(layer["topics"], expected_topics)
                self.assertEqual(layer["input_sensor_type"], "VARIABLE")
                self.assertTrue(layer["clear_on_max_reading"])
                self.assertEqual(layer["clear_threshold"], 0.2)
                self.assertEqual(layer["mark_threshold"], 0.8)
                self.assertEqual(layer["no_readings_timeout"], 0.0)

    def test_measured_footprint_and_collision_monitor_velocity_chain(self):
        nav2_config = yaml.safe_load(
            (BRINGUP / "config" / "nav2.yaml").read_text(encoding="utf-8")
        )
        expected_footprint = [
            [0.165, 0.1825],
            [0.165, -0.1825],
            [-0.165, -0.1825],
            [-0.165, 0.1825],
        ]
        for costmap_name in ("local_costmap", "global_costmap"):
            with self.subTest(costmap=costmap_name):
                params = nav2_config[costmap_name][costmap_name]["ros__parameters"]
                self.assertEqual(
                    yaml.safe_load(params["footprint"]), expected_footprint
                )
                self.assertEqual(params["footprint_padding"], 0.015)

    def test_lidar_scan_plane_is_above_the_chassis(self):
        description = ET.parse(
            ROOT
            / "ros2_ws"
            / "src"
            / "libot_description"
            / "urdf"
            / "libot_core.xacro"
        ).getroot()
        base_link = description.find(".//link[@name='base_link']")
        self.assertIsNotNone(base_link)
        chassis_box = base_link.find("./collision/geometry/box")
        chassis_origin = base_link.find("./collision/origin")
        self.assertIsNotNone(chassis_box)
        self.assertIsNotNone(chassis_origin)
        chassis_height = float(chassis_box.attrib["size"].split()[2])
        chassis_center = float(chassis_origin.attrib["xyz"].split()[2])

        base_joint = description.find(".//joint[@name='base_footprint_to_base_link']/origin")
        laser_joint = description.find(".//joint[@name='base_link_to_laser']/origin")
        self.assertIsNotNone(base_joint)
        self.assertIsNotNone(laser_joint)
        base_z = float(base_joint.attrib["xyz"].split()[2])
        laser_xyz = [float(value) for value in laser_joint.attrib["xyz"].split()]
        chassis_top = base_z + chassis_center + chassis_height / 2.0
        scan_height = base_z + laser_xyz[2]

        self.assertAlmostEqual(laser_xyz[0], -0.10)
        self.assertAlmostEqual(laser_xyz[1], 0.0)
        self.assertAlmostEqual(scan_height, 0.25)
        self.assertAlmostEqual(chassis_top, 0.22)
        self.assertLess(chassis_top, scan_height)


if __name__ == "__main__":
    unittest.main()
