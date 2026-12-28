"""Process-local UDP transport and bounded SHM evidence regression tests."""

import os
from pathlib import Path
import subprocess
import sys
import tempfile
import unittest
from unittest.mock import patch
import xml.etree.ElementTree as ET

SRC = Path(__file__).resolve().parents[1] / "sim" / "src"
sys.path.insert(0, str(SRC))


class SensorTransportTest(unittest.TestCase):
    def setUp(self):
        # Import inside setUp so an absent implementation is an explicit RED failure.
        import importlib.util
        self.assertIsNotNone(importlib.util.find_spec("sensor_transport"), "sensor transport configuration is missing")
        import sensor_transport
        self.transport = sensor_transport

    def test_default_sets_only_sensor_process_discovery_environment(self):
        initial = {
            "ROS_LOCALHOST_ONLY": "1",
            "ROS_AUTOMATIC_DISCOVERY_RANGE": "LOCALHOST",
            "FASTRTPS_DEFAULT_PROFILES_FILE": "/old/user.xml",
            "RMW_FASTRTPS_PUBLICATION_MODE": "ASYNCHRONOUS",
            "RMW_IMPLEMENTATION": "rmw_fastrtps_cpp",
            "ROS_DOMAIN_ID": "182",
            "KEEP_ME": "unchanged",
        }
        with patch.dict(os.environ, initial, clear=True):
            configured = self.transport.configure_sensor_transport()
            profile = Path(configured["profile_path"])
            self.assertEqual(configured["mode"], "udp_loopback")
            self.assertTrue(profile.is_absolute())
            self.assertTrue(profile.is_file())
            self.assertEqual(dict(os.environ), dict(initial, FASTRTPS_DEFAULT_PROFILES_FILE=str(profile),
                ROS_LOCALHOST_ONLY="0", ROS_AUTOMATIC_DISCOVERY_RANGE="SYSTEM_DEFAULT"))
            child = subprocess.check_output([sys.executable, "-c", "import os; print(os.environ['ROS_LOCALHOST_ONLY'])"], text=True)
            self.assertEqual(child.strip(), "0")

    def test_builtin_rollback_preserves_environment_even_with_static_peers(self):
        initial = {"STAGE12_SENSOR_TRANSPORT": "builtin", "ROS_LOCALHOST_ONLY": "1",
                   "ROS_STATIC_PEERS": "192.0.2.1", "FASTRTPS_DEFAULT_PROFILES_FILE": "/user.xml"}
        with patch.dict(os.environ, initial, clear=True):
            self.assertEqual(self.transport.configure_sensor_transport(), {"mode": "builtin", "profile_path": None})
            self.assertEqual(dict(os.environ), initial)

    def test_unknown_or_empty_mode_fails_before_environment_changes(self):
        for mode in ("udp", "UDP_LOOPBACK", "", "../udp_loopback"):
            initial = {"STAGE12_SENSOR_TRANSPORT": mode, "ROS_LOCALHOST_ONLY": "1"}
            with self.subTest(mode=mode), patch.dict(os.environ, initial, clear=True):
                with self.assertRaisesRegex(ValueError, "STAGE12_SENSOR_TRANSPORT"):
                    self.transport.configure_sensor_transport()
                self.assertEqual(dict(os.environ), initial)

    def test_missing_profile_fails_before_environment_changes(self):
        initial = {"ROS_LOCALHOST_ONLY": "1"}
        with tempfile.TemporaryDirectory() as directory:
            missing = Path(directory) / "missing.xml"
            with patch.dict(os.environ, initial, clear=True), patch.object(self.transport, "_PROFILE_PATH", missing):
                with self.assertRaisesRegex(FileNotFoundError, "sensor.*profile"):
                    self.transport.configure_sensor_transport()
                self.assertEqual(dict(os.environ), initial)

    def test_nonempty_static_peers_fail_without_network_scope_change(self):
        for peers in ("192.0.2.1", "127.0.0.1", "localhost;192.0.2.1"):
            initial = {"ROS_STATIC_PEERS": peers, "ROS_LOCALHOST_ONLY": "1"}
            with self.subTest(peers=peers), patch.dict(os.environ, initial, clear=True):
                with self.assertRaisesRegex(ValueError, "ROS_STATIC_PEERS"):
                    self.transport.configure_sensor_transport()
                self.assertEqual(dict(os.environ), initial)
        with patch.dict(os.environ, {"ROS_STATIC_PEERS": ""}, clear=True):
            self.assertEqual(self.transport.configure_sensor_transport()["mode"], "udp_loopback")

    def test_profile_disables_builtin_and_limits_all_user_transports_to_loopback_udp(self):
        with patch.dict(os.environ, {}, clear=True):
            configured = self.transport.configure_sensor_transport()
        root = ET.parse(configured["profile_path"]).getroot()
        ns = {"dds": "http://www.eprosima.com/XMLSchemas/fastRTPS_Profiles"}
        descriptors = root.findall("dds:transport_descriptors/dds:transport_descriptor", ns)
        self.assertEqual(len(descriptors), 1)
        descriptor = descriptors[0]
        self.assertEqual(descriptor.findtext("dds:type", namespaces=ns), "UDPv4")
        self.assertEqual([node.text for node in descriptor.findall("dds:interfaceWhiteList/dds:address", ns)], ["127.0.0.1"])
        participant = root.find("dds:participant", ns)
        self.assertEqual(participant.get("is_default_profile"), "true")
        self.assertEqual(participant.findtext("dds:rtps/dds:useBuiltinTransports", namespaces=ns), "false")
        self.assertEqual([node.text for node in participant.findall("dds:rtps/dds:userTransports/dds:transport_id", ns)],
                         [descriptor.findtext("dds:transport_id", namespaces=ns)])

    def test_inspection_reports_only_unique_fastrtps_shared_memory_paths(self):
        maps = (
            "1-2 rw-s 0 00:01 1 /dev/shm/fastrtps_port7420\n"
            "3-4 rw-s 0 00:01 1 /dev/shm/fastrtps_port7420\n"
            "5-6 rw-s 0 00:01 2 /dev/shm/fastrtps_abcd (deleted)\n"
            "7-8 rw-s 0 00:01 3 /dev/shm/lttng-ust-wait-8\n"
            "9-a r-xp 0 00:01 4 /lib/libfastrtps.so\n"
        )
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory) / "maps"
            path.write_text(maps)
            initial = {"STAGE12_SENSOR_TRANSPORT": "builtin", "FASTRTPS_DEFAULT_PROFILES_FILE": "/existing.xml"}
            with patch.dict(os.environ, initial, clear=True), patch.object(self.transport, "_PROC_MAPS_PATH", path):
                inspected = self.transport.inspect_sensor_transport()
                self.assertEqual(dict(os.environ), initial)
            self.assertEqual(inspected["fastrtps_shm_mappings"], ["/dev/shm/fastrtps_port7420", "/dev/shm/fastrtps_abcd (deleted)"])
            self.assertEqual(inspected["mode"], "builtin")
            self.assertEqual(inspected["profile_path"], "/existing.xml")
            self.assertFalse(inspected["maps_truncated"])
            self.assertIsNone(inspected["maps_error"])

    def test_inspection_bounds_input_and_mapping_output(self):
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory) / "maps"
            lines = [f"1-2 rw-s 0 00:01 1 /dev/shm/fastrtps_{index}\n" for index in range(10)]
            path.write_text("".join(lines))
            with patch.object(self.transport, "_PROC_MAPS_PATH", path), patch.object(self.transport, "_MAX_SHM_MAPPINGS", 2):
                inspected = self.transport.inspect_sensor_transport()
            self.assertEqual(inspected["fastrtps_shm_mappings"], ["/dev/shm/fastrtps_0", "/dev/shm/fastrtps_1"])
            self.assertTrue(inspected["maps_truncated"])
            with patch.object(self.transport, "_PROC_MAPS_PATH", path), patch.object(self.transport, "_MAX_MAPS_BYTES", len(lines[0])):
                inspected = self.transport.inspect_sensor_transport()
            self.assertEqual(inspected["fastrtps_shm_mappings"], ["/dev/shm/fastrtps_0"])
            self.assertTrue(inspected["maps_truncated"])

    def test_unavailable_maps_is_visible_without_startup_failure(self):
        with tempfile.TemporaryDirectory() as directory:
            with patch.object(self.transport, "_PROC_MAPS_PATH", Path(directory) / "missing"):
                inspected = self.transport.inspect_sensor_transport()
        self.assertEqual(inspected["fastrtps_shm_mappings"], [])
        self.assertIsInstance(inspected["maps_error"], str)
        self.assertFalse(inspected["maps_truncated"])


if __name__ == "__main__":
    unittest.main()
