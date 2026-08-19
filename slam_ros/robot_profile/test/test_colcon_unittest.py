import unittest
from pathlib import Path
from robot_profile.capability import validate_files
from robot_profile.profile import load_profile

ROOT = Path(__file__).resolve().parents[3]

class RobotProfileColconTest(unittest.TestCase):
    def test_profile_and_mapping_provider_are_compatible(self):
        profile = ROOT / "system_bringup/config/robots/differential.yaml"
        provider = ROOT / "system_bringup/config/providers/fastlio2.yaml"
        loaded, manifest = validate_files(profile, provider, "mapping")
        self.assertEqual(loaded.robot_id, "generic_diff")
        self.assertEqual(manifest.provider_id, "fastlio2")
        self.assertEqual(load_profile(profile).sensors["lidar"]["frame"], "lidar_link")
