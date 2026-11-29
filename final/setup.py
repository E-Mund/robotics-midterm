from glob import glob

from setuptools import find_packages, setup

package_name = "final"

setup(
    name=package_name,
    version="0.0.0",
    packages=find_packages(),
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/" + package_name]),
        ("share/" + package_name, ["package.xml"]),
        ("share/" + package_name + "/launch", glob("launch/*.py")),
        ("share/" + package_name + "/config", glob("config/*.yaml")),
        ("share/" + package_name + "/rviz", glob("rviz/*.rviz")),
    ],
    install_requires=["setuptools"],
    zip_safe=True,
    maintainer="ethan",
    maintainer_email="ewm58972@uga.edu",
    description="Two-robot victim search with py_trees behavior trees",
    license="Apache-2.0",
    entry_points={"console_scripts": ["btree = final.btree:main"]},
)
