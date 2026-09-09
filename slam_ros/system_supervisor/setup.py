from glob import glob
import os
from setuptools import find_packages, setup



package_name = "system_supervisor"
setup(
    name=package_name,
    version="0.1.0",
    packages=find_packages(exclude=["test", "test.*"]),
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/" + package_name]),
        ("share/" + package_name, ["package.xml"]),
        (os.path.join("share", package_name, "config"), glob("config/*.yaml")),
    ],
    tests_require=["pytest"], install_requires=["setuptools"],
    zip_safe=True,
    maintainer="zkyd",
    maintainer_email="zkyd@example.com",
    description="Fail-closed navigation and SLAM safety supervisor",
    license="MIT",
    entry_points={"console_scripts": ["system_supervisor = system_supervisor.node:main"]}
)

