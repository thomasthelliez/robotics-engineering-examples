"""Synthetic unit checks: no Jetson, ROS, Docker or GPU is required."""
import copy
import json
from pathlib import Path
import unittest
from unittest.mock import patch
import isaac_inventory as inventory


class InventoryTests(unittest.TestCase):
    def setUp(self):
        self.base = json.loads(Path(__file__).with_name("host-example.json").read_text())

    def report(self, **changes):
        data = copy.deepcopy(self.base)
        data.update(changes)
        return inventory.assess(data, "release-3.2")

    def test_exact_host_prerequisites(self):
        report = self.report()
        self.assertEqual(report["profile_result"], "host_prerequisites_match")
        self.assertEqual(report["runtime_readiness"], "not_tested")

    def test_jetpack_61(self):
        self.assertEqual(self.report(l4t_version="36.4.0")["profile_result"], "host_prerequisites_match")

    def test_unreviewed_patch_not_accepted(self):
        self.assertEqual(self.report(l4t_version="36.4.4")["profile_result"], "incomplete")

    def test_jetpack_7_not_accepted_for_old_profile(self):
        self.assertEqual(self.report(l4t_version="39.2.0")["profile_result"], "profile_mismatch")

    def test_container_is_not_a_host(self):
        self.assertEqual(self.report(scope="container")["profile_result"], "incomplete")

    def test_marker_overrides_declared_host(self):
        self.assertEqual(self.report(container_marker=True)["profile_result"], "incomplete")

    def test_unknown_scope_not_accepted(self):
        self.assertEqual(self.report(scope="unknown")["profile_result"], "incomplete")

    def test_wrong_architecture(self):
        self.assertEqual(self.report(architecture="x86_64")["profile_result"], "profile_mismatch")

    def test_wrong_ubuntu(self):
        self.assertEqual(self.report(os_version="24.04")["profile_result"], "profile_mismatch")

    def test_missing_l4t(self):
        self.assertEqual(self.report(l4t_version=None)["profile_result"], "incomplete")

    def test_unknown_model(self):
        self.assertEqual(self.report(model=None)["profile_result"], "incomplete")

    def test_other_jetson_not_assumed(self):
        self.assertEqual(self.report(model="NVIDIA Jetson AGX Thor")["profile_result"], "outside_profile")

    def test_new_target_is_not_declared_unsupported(self):
        self.assertEqual(inventory.assess(self.base, "release-5.1")["profile_result"], "outside_profile")

    def test_sourced_host_ros_is_not_runtime_proof(self):
        report = self.report(ros_distro="jazzy")
        self.assertEqual(report["runtime_readiness"], "not_tested")
        self.assertIn("require Humble", report["shell_ros_note"])

    def test_container_fixture(self):
        data = json.loads(Path(__file__).with_name("container-mismatch.json").read_text())
        self.assertEqual(inventory.assess(data, "release-3.2")["profile_result"], "incomplete")

    def test_l4t_parser(self):
        self.assertEqual(inventory.parse_l4t("# R36 (release), REVISION: 4.3, GCID: ignored"), "36.4.3")
        self.assertEqual(inventory.parse_l4t("# R36 (release), REVISION: 4.0"), "36.4.0")
        self.assertIsNone(inventory.parse_l4t("not a release"))

    def test_os_parser_does_not_execute_shell(self):
        self.assertEqual(inventory.parse_os_release('ID=ubuntu\nVERSION_ID="22.04"\nIGNORE=$(false)'),
                         {"ID": "ubuntu", "VERSION_ID": "22.04"})

    def test_bad_field_types_rejected(self):
        with self.assertRaises(ValueError):
            self.report(l4t_version=["36.4.3"])
        with self.assertRaises(ValueError):
            self.report(container_marker="false")
        with self.assertRaises(ValueError):
            self.report(unexpected="field")

    def test_missing_file_is_unknown(self):
        with patch("pathlib.Path.read_text", side_effect=PermissionError):
            self.assertIsNone(inventory.read_optional("/not-readable"))


if __name__ == "__main__":
    unittest.main()
