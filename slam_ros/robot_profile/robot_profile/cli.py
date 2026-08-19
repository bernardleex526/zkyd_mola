import argparse
from .profile import load_profile

def main():
    parser=argparse.ArgumentParser(); parser.add_argument("profile"); args=parser.parse_args()
    print(load_profile(args.profile).normalized_json())
