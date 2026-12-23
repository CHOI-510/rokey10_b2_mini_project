"""Independent package / compatibility regression checks."""
import ast
from pathlib import Path
import unittest
import xml.etree.ElementTree as ET
from mini_tracking.ctrv import MotionHistory
from mini_tracking.search_strategy import make_plan, ScanPose, coverage_rank
from mini_control.ctrv import MotionHistory as LegacyHistory
from mini_control.search_manager import SearchManager, make_plan as legacy_plan, ScanPose as LegacyScanPose
from mini_common.config import load

ROOT = Path(__file__).resolve().parents[1]

class TrackingTests(unittest.TestCase):
    def setUp(self):
        self.cfg = load(ROOT / 'mini_bringup/config/fake_partition_search.yaml')

    def test_compatibility_imports(self):
        self.assertIs(MotionHistory, LegacyHistory)
        self.assertIs(make_plan, legacy_plan)
        self.assertIs(ScanPose, LegacyScanPose)

    def test_lifecycle_uses_same_plan(self):
        robot = (0., 0., 0.)
        prediction = (2.3, 1.3)
        expected = make_plan(self.cfg, robot, prediction, True)
        self.assertTrue(expected)
        manager = SearchManager(self.cfg)
        manager.begin(10., robot, prediction, True)
        self.assertEqual(manager.goals, expected)
        self.assertEqual(manager.goal(10.), expected[0].goal)

    def test_blind_priority_without_prediction(self):
        self.assertEqual(coverage_rank({'webcam_visibility':'blind'}, self.cfg, True), 0)
        self.assertEqual(coverage_rank({'webcam_visibility':'visible'}, self.cfg, True), 2)
        self.assertEqual(coverage_rank({'webcam_visibility':'visible'}, self.cfg, False), 0)

    def test_pure_tracking_imports(self):
        for file in (ROOT / 'mini_tracking/mini_tracking').glob('*.py'):
            for node in ast.walk(ast.parse(file.read_text())):
                if isinstance(node, ast.Import):
                    for name in node.names:
                        self.assertIn(name.name.split('.')[0], ('math','collections','dataclasses'))
                if isinstance(node, ast.ImportFrom):
                    self.assertIn(node.module.split('.')[0], ('math','collections','dataclasses'))

    def test_package_dependency(self):
        root = ET.parse(ROOT/'mini_control/package.xml').getroot()
        self.assertIn('mini_tracking', [e.text for e in root.findall('exec_depend')])
        self.assertTrue((ROOT/'mini_tracking/resource/mini_tracking').is_file())
        self.assertTrue((ROOT/'mini_tracking/mini_tracking/__init__.py').is_file())
