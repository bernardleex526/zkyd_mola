import unittest
from geometry_msgs.msg import PoseWithCovariance
from localization_provider.amcl_provider import _finite_pose

class LocalizationProviderColconTest(unittest.TestCase):
    def test_identity_pose_is_finite(self):
        pose = PoseWithCovariance()
        pose.pose.orientation.w = 1.0
        self.assertTrue(_finite_pose(pose))
