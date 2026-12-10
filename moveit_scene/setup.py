from setuptools import setup

package_name = "moveit_scene"

setup(
    name=package_name,
    version="0.1.0",
    packages=[package_name],
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/" + package_name]),
        ("share/" + package_name, ["package.xml", "README.md", "README.zh-TW.md"]),
    ],
    install_requires=["setuptools"],
    zip_safe=True,
    maintainer="chentom",
    maintainer_email="chentom@example.com",
    description="Shared virtual collision geometry for MoveIt",
    license="Apache-2.0",
    entry_points={
        "console_scripts": [
            "virtual_table = moveit_scene.virtual_table:main",
        ],
    },
)
