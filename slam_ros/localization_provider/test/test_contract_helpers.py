from types import SimpleNamespace
from localization_provider.amcl_provider import _finite_pose, _stamp_ns

def pose():
    return SimpleNamespace(pose=SimpleNamespace(position=SimpleNamespace(x=0.,y=0.,z=0.), orientation=SimpleNamespace(x=0.,y=0.,z=0.,w=1.)), covariance=[0.]*36)
def test_finite_pose(): assert _finite_pose(pose())
def test_stamp(): assert _stamp_ns(SimpleNamespace(sec=2,nanosec=3))==2_000_000_003
