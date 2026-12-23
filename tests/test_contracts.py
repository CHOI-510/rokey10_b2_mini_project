"""Static contract checks; ROS generation/build still required on Jazzy."""
import ast
from pathlib import Path
import unittest
import xml.etree.ElementTree as ET
from mini_common.config import load

ROOT=Path(__file__).resolve().parents[1]
PACKAGES=("mini_interfaces","mini_common","mini_control","mini_tracking","mini_vision","mini_navigation","mini_bringup","mini_fake","mini_gui")

class ContractTests(unittest.TestCase):
    def test_all_package_manifests_and_readmes(self):
        for n in PACKAGES:
            with self.subTest(package=n):
                self.assertEqual(ET.parse(ROOT/n/"package.xml").getroot().findtext("name"),n)
                self.assertTrue((ROOT/n/"README.md").is_file())
    def test_interface_cmake(self):
        root=ROOT/"mini_interfaces";cmake=(root/"CMakeLists.txt").read_text()
        for folder in ("msg","srv","action"):
            for file in (root/folder).iterdir():
                self.assertIn(f'"{folder}/{file.name}"',cmake)
        self.assertIn("geometry_msgs/Point prediction",(root/"msg/SearchState.msg").read_text())
    def test_launch_executables_declared(self):
        for file in (ROOT/"mini_bringup/launch").glob("*.launch.py"):
            tree=ast.parse(file.read_text())
            for call in ast.walk(tree):
                if not isinstance(call,ast.Call) or not isinstance(call.func,ast.Name) or call.func.id!="Node":continue
                kv={k.arg:k.value.value for k in call.keywords if isinstance(k.value,ast.Constant)}
                if kv.get("package") in PACKAGES and "executable" in kv:
                    self.assertIn(kv["executable"]+" =",(ROOT/kv["package"]/"setup.py").read_text())
    def test_config_topic_contract(self):
        t=load(ROOT/"mini_bringup/config/system.yaml")["topics"]
        for key in ("global_observation","local_observation","estimate","mission","mode","health","search_state","map","nav_cmd","follow_cmd","hardware_cmd","fake_cmd","nav_action","start","stop","set_tracking"):
            self.assertTrue(t[key].startswith("/"))
        names=[v for v in t.values() if isinstance(v,str)]
        self.assertEqual(len(set(names)),len(names))
        self.assertNotEqual(t["hardware_cmd"],t["fake_cmd"])
        self.assertNotEqual(t["hardware_cmd"],t["nav_cmd"])
    def test_real_and_fake_configs_not_mixed(self):
        base=ROOT/"mini_bringup/config"
        self.assertEqual(load(base/"search.yaml")["waypoints"],[])
        self.assertGreater(len(load(base/"fake_partition_search.yaml")["waypoints"]),0)
        self.assertTrue(load(base/"search.yaml")["scan_min_frames"]>=2)
    def test_vision_no_hardware_command_publisher(self):
        for file in (ROOT/"mini_vision/mini_vision").glob("*.py"):
            self.assertNotIn("hardware_cmd",file.read_text())
    def test_search_mode_uses_existing_nav2(self):
        msg=(ROOT/"mini_interfaces/msg/ControlState.msg").read_text()
        self.assertIn("uint8 HOLD=0",msg);self.assertIn("uint8 NAV2=1",msg);self.assertIn("uint8 FOLLOW=2",msg)
