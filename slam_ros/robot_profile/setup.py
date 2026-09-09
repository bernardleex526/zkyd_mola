from setuptools import find_packages, setup
from glob import glob
import os


package_name = "robot_profile"
setup(name=package_name, version="0.1.0", packages=find_packages(exclude=["test", "test.*"]),
      data_files=[("share/ament_index/resource_index/packages", ["resource/" + package_name]),
                  ("share/" + package_name, ["package.xml"]),
                  (os.path.join("share", package_name, "schema"), glob("schema/*.yaml"))],
      tests_require=["pytest"], install_requires=["setuptools", "PyYAML"], zip_safe=True,
      maintainer="zkyd", maintainer_email="zkyd@example.com",
      description="Validated robot capability profiles for zkyd_mola", license="MIT",
      entry_points={"console_scripts": ["robot_profile_node = robot_profile.node:main", "validate_robot_profile = robot_profile.cli:main", "validate_system_profile = robot_profile.validate_system:main"]}
)

