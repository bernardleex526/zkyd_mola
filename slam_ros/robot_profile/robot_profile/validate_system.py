import argparse
from .capability import validate_files

def main():
    p=argparse.ArgumentParser(description="Validate RobotProfile and Provider capability compatibility")
    p.add_argument("profile"); p.add_argument("provider_manifest"); p.add_argument("--mode")
    args=p.parse_args(); profile,manifest=validate_files(args.profile,args.provider_manifest,args.mode)
    print(f"compatible robot={profile.robot_id} provider={manifest.provider_id} mode={manifest.mode}")
