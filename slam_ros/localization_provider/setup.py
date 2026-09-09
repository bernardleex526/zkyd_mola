from setuptools import find_packages, setup


package_name="localization_provider"
setup(name=package_name, version="0.1.0", packages=find_packages(exclude=["test", "test.*"]),
 data_files=[("share/ament_index/resource_index/packages", ["resource/"+package_name]), ("share/"+package_name,["package.xml"])],
 tests_require=["pytest"], install_requires=["setuptools"], zip_safe=True, maintainer="zkyd", maintainer_email="zkyd@example.com",
 description="Lifecycle localization providers for zkyd_mola", license="MIT",
 entry_points={"console_scripts":[
     "amcl_provider = localization_provider.amcl_provider:main",
     "localization_bootstrap = localization_provider.bootstrap:main",
 ]}
)

