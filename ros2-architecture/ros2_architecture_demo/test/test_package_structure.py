"""Static package checks only: no import or emulation of ROS/launch APIs."""
import ast
import configparser
from pathlib import Path
import unittest
import xml.etree.ElementTree as ET

ROOT = Path(__file__).resolve().parents[1]


class PackageStructureChecks(unittest.TestCase):
    def test_xml_dependencies_and_build_type(self):
        tree = ET.parse(ROOT / "package.xml")
        self.assertEqual(tree.findtext("name"), "ros2_architecture_demo")
        self.assertEqual(tree.findtext("export/build_type"), "ament_python")
        self.assertEqual(tree.findtext("buildtool_depend"), "ament_python")
        deps = {d.text for d in tree.findall("exec_depend")}
        self.assertTrue({"rclpy", "geometry_msgs", "std_msgs", "launch", "launch_ros"} <= deps)

    def test_install_paths_entrypoints_and_marker(self):
        tree = ast.parse((ROOT / "setup.py").read_text())
        call = next(n for n in ast.walk(tree) if isinstance(n, ast.Call) and isinstance(n.func, ast.Name) and n.func.id == "setup")
        entries = ast.literal_eval(next(k.value for k in call.keywords if k.arg == "entry_points"))["console_scripts"]
        module = ast.parse((ROOT / "ros2_architecture_demo/nodes.py").read_text())
        functions = {n.name for n in module.body if isinstance(n, ast.FunctionDef)}
        for entry in entries:
            self.assertIn(entry.split(":")[-1], functions)
        config = configparser.ConfigParser()
        config.read(ROOT / "setup.cfg")
        self.assertEqual(config["install"]["install_scripts"], "$base/lib/ros2_architecture_demo")
        self.assertTrue((ROOT / "resource/ros2_architecture_demo").is_file())
        self.assertIn('"launch/demo.launch.py"', (ROOT / "setup.py").read_text())

    def test_launch_declares_three_separate_process_actions(self):
        tree = ast.parse((ROOT / "launch/demo.launch.py").read_text())
        nodes = [n for n in ast.walk(tree) if isinstance(n, ast.Call) and isinstance(n.func, ast.Name) and n.func.id == "Node"]
        executables = {ast.literal_eval(next(k.value for k in n.keywords if k.arg == "executable")) for n in nodes}
        self.assertEqual(executables, {"proposal_source", "proposal_guard", "decision_observer"})
        self.assertTrue(all(ast.literal_eval(next(k.value for k in n.keywords if k.arg == "namespace")) == "demo" for n in nodes))

    def test_python_syntax_and_no_hardware_topic(self):
        for path in ROOT.rglob("*.py"):
            ast.parse(path.read_text(), filename=str(path), feature_version=(3, 10))
        literals = [n.value for n in ast.walk(ast.parse((ROOT / "ros2_architecture_demo/nodes.py").read_text())) if isinstance(n, ast.Constant) and isinstance(n.value, str)]
        self.assertNotIn("cmd_vel", literals)
        self.assertNotIn("/cmd_vel", literals)


if __name__ == "__main__":
    unittest.main()
