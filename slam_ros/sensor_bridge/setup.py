from setuptools import setup
setup(name="sensor_bridge", version="0.1.0", packages=["sensor_bridge"],
      data_files=[("share/ament_index/resource_index/packages", ["resource/sensor_bridge"]),
                  ("share/sensor_bridge", ["package.xml"])],
      tests_require=["pytest"], install_requires=["setuptools", "numpy"], zip_safe=True,
      maintainer="zkyd", maintainer_email="zkyd@example.com", license="MIT",
      description="Explicit per-point LiDAR time and field normalization",
      entry_points={"console_scripts": ["pointcloud_normalizer = sensor_bridge.node:main"]})
