#!/usr/bin/env python3
"""Generate the real DDS receiver and check its public interface/ownership.

Offline only; no DDS agent, ROS graph, uORB runtime, or device is started.
"""
import pathlib
import re
import subprocess
import sys
import tempfile
import unittest

import yaml

ROOT = pathlib.Path(__file__).resolve().parents[1]
DDS = ROOT / "src/modules/uxrce_dds_client"


class DdsRoutingTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.config = yaml.safe_load((DDS / "dds_topics.yaml").read_text())
        with tempfile.TemporaryDirectory(prefix="palletrone-dds-") as output:
            subprocess.run([sys.executable, str(DDS / "generate_dds_topics.py"),
                            "-y", str(DDS / "dds_topics.yaml"),
                            "-t", str(DDS / "dds_topics.h.em"), "-u", output], check=True)
            cls.generated = (pathlib.Path(output) / "dds_topics.h").read_text()

    def test_required_topics_present_exactly_once(self):
        for group, prefix, required in [
            ("subscriptions", "/fmu/in/", ["trajectory_setpoint", "offboard_control_mode", "vehicle_command"]),
            ("publications", "/fmu/out/", ["vehicle_status", "vehicle_control_mode", "vehicle_local_position",
                                         "vehicle_local_position_setpoint", "vehicle_command_ack"]),
        ]:
            topics = [item["topic"] for item in self.config[group]]
            self.assertEqual(len(topics), len(set(topics)), group)
            for name in required:
                self.assertEqual(topics.count(prefix + name), 1)

    def test_ros_position_cannot_publish_to_auto_trajectory(self):
        destinations = re.findall(r"uORB::Publication<trajectory_setpoint_s>.*?ORB_ID\((\w+)\)", self.generated)
        self.assertEqual(destinations, ["offboard_trajectory_setpoint"])
        readers = [line for line in self.generated.splitlines() if "create_data_reader(" in line]
        self.assertEqual(sum('"trajectory_setpoint", "px4_msgs::msg::dds_::TrajectorySetpoint_"' in line
                             for line in readers), 1)
        # The ordinary onboard trajectory remains a separate output subscription.
        self.assertIn("{ ORB_ID(trajectory_setpoint),", self.generated)
        self.assertIn("# TOPICS trajectory_setpoint offboard_trajectory_setpoint",
                      (ROOT / "msg/TrajectorySetpoint.msg").read_text())

    def test_only_offboard_ingress_preserves_invalid_timestamps(self):
        # Both heartbeat and goal must reject zero/future time rather than have
        # the generic deserializer turn it into a fresh sample on receipt.
        special = [item["topic"] for item in self.config["subscriptions"] if item.get("strict_timestamp")]
        self.assertCountEqual(special, ["/fmu/in/offboard_control_mode", "/fmu/in/trajectory_setpoint"])
        self.assertEqual(self.generated.count("palletrone::translateTimestamp(remote_timestamp, time_offset_us)"), 2)


if __name__ == "__main__":
    unittest.main(verbosity=2)
