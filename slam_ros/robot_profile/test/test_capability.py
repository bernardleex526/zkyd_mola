from pathlib import Path
import pytest
from robot_profile.capability import CapabilityError, validate_files

ROOT=Path(__file__).resolve().parents[3]

def test_diff_profile_accepts_fastlio():
    profile=ROOT/'system_bringup/config/robots/differential.yaml'
    provider=ROOT/'system_bringup/config/providers/fastlio2.yaml'
    _,m=validate_files(profile,provider,'mapping'); assert m.provider_id=='fastlio2'

def test_mode_mismatch_fails():
    with pytest.raises(CapabilityError):
        validate_files(ROOT/'system_bringup/config/robots/differential.yaml',ROOT/'system_bringup/config/providers/amcl.yaml','mapping')
