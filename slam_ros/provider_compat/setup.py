from setuptools import find_packages, setup


setup(name="provider_compat", version="0.1.0", packages=find_packages(exclude=["test", "test.*"]),
 data_files=[("share/ament_index/resource_index/packages",["resource/provider_compat"]),("share/provider_compat",["package.xml"])],
 tests_require=["pytest"], install_requires=["setuptools"], zip_safe=True, maintainer="zkyd", maintainer_email="zkyd@example.com",
 description="Provider V2 to V1 compatibility bridge", license="MIT",
 entry_points={"console_scripts":["provider_v2_to_v1 = provider_compat.v2_to_v1:main"]}
)

